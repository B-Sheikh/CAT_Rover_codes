"""AprilTag, LiDAR and encoder/gyro fused navigation for the shared dashboard."""
from collections import deque
import math
import threading
import time

from apriltag_localizer import AprilTagLocalizer
from arena_frame import rulebook_to_internal
from clock_sync import ClockOffset
from competition_navigation import CompetitionNavigator
from ekf_localization import EncoderGyroEKF
from localization_manager import LocalizationManager
from protocol import delta32
from rough_start import TagsExchanged
from static_map import LidarDriftCorrector


PARKED_S = .8


class LateData(RuntimeError):
    """A sensor is late. Standing still for a moment usually cures it."""


class CameraNavigation:
    """Camera tags anchor arena pose; static LiDAR landmarks hold it between tags."""
    course = frame = None       # set when the course is fixed on one LiDAR map
    def __init__(self, cfg, map_path=None):
        from camera_capture import NewestCamera, load_calibration
        from lidar import Lidar

        self.motion = None
        if cfg.get('lidar_odometry'):
            from lidar_wheels import LidarWheels, lidar_motion_config
            cfg = lidar_motion_config(cfg)
            self.motion = LidarWheels(cfg)
        self.cfg = cfg
        samples = cfg['assumed_samples']
        calibration_path = samples['camera_calibration_path']
        calibration=load_calibration(calibration_path,
            (samples['webcam_width_px'], samples['webcam_height_px']))
        calibration['arena_height_m']=cfg['arena_height_m']
        self.tagger = AprilTagLocalizer(
            calibration,
            samples['tag_size_m'], samples['tag_map'], samples['camera_mount'],
            samples['camera_extrinsics'], max_range_m=samples['tag_max_range_m'])
        self.navigator = CompetitionNavigator(cfg)
        # A nose-down LiDAR sweeps bare ground, which has no fixed landmarks.
        self.drift = LidarDriftCorrector(cfg) if cfg['lidar_mode'] == 'level' else None
        self.map_path = map_path if self.drift else None
        self.saved = None
        if self.map_path:
            from saved_map import SavedMapCheck
            self.saved = SavedMapCheck(self.map_path, cfg)
        self.hold_map = False       # the boom is moving in front of the LiDAR
        self.map_saved_at = time.monotonic()
        self.trusted = False        # the newest pose was good enough to save a map from
        self.lidar = Lidar(cfg, reopen=True)
        try:
            self.camera = NewestCamera(device=cfg['camera_device'],
                width=samples['webcam_width_px'], height=samples['webcam_height_px'],
                fps=samples['webcam_fps'], calibration_path=calibration_path,
                autofocus=False, exposure=samples['camera_exposure'],
                latency_s=samples['camera_latency_s'])
        except Exception:
            self.lidar.close()
            raise
        from rough_start import RoughStart
        self.rough = RoughStart() if cfg.get('rough_start') else None
        # One map: the rover's own LiDAR map, onto which the tags lay the course once.
        self.course, self.frame, self.alone = None, None, False
        if cfg.get('fixed_map') and self.motion and self.rough:
            self._new_course()
        self.tags = []
        self.tag_error = ''
        self.tag_lock = threading.Lock()
        self.map_lock = threading.Lock()
        self.done = threading.Event()
        self.tag_thread = threading.Thread(target=self._detect_tags, daemon=True)
        self.tag_thread.start()
        self._new_position()
        self.clock_offset = ClockOffset()
        self.previous_counts = None
        self.previous_esp_ms = None
        self.unwrapped_ms = None
        self.gyro_samples = []
        self.gyro_sign = samples.get('imu_yaw_sign', 1)
        self.measured_motion = (0., 0.)
        self.stationary = False
        self.powered_at = math.inf  # when the wheels last had power
        self.scan = None
        self.motion_window = deque()
        self.wheel_metres_per_count = tuple(
            sign * math.pi * diameter / counts
            for sign, diameter, counts in zip(cfg['encoder_sign'], cfg['wheel_diameter_m'], cfg['counts_per_rev'])
        )
        self.last_stamp = None
        self.queued_frame = None
        self.waiting_tags = deque(maxlen=30)
        self.last_detection = None
        self.slip_limit = samples['slip_threshold_m']
        self.started_at=time.monotonic()
        self.state = 'WAIT_TAG_LOCK'
        self.closed = False
        self.camera_detached = False
        self.seeing_at = self.started_at
        self.old_map = None        # what was known before tracking was lost
        self.keep_looking = False   # the mission itself repeats the search for the tags

    def _new_course(self):
        from course_fix import CourseFix
        self.course, self.frame = CourseFix(self.cfg), None
        self.alone = False          # one tag must do: the other was not seen in a full turn
        self.still_from = self.fixed_at = self.wall_here = None
        if self.saved is not None:
            self.saved.landmarks = None
            self.saved.message = 'The map is made afresh from the tags in every run'

    def _collect_tags(self, scan, now, ready):
        """Note still sightings of the tags, and lay the course onto the LiDAR map."""
        course, odom = self.course, self.motion.odom
        if not self.stationary:
            self.still_from = self.wall_here = None
            course.moved()
            return
        self.still_from = self.still_from or now
        if not course.frozen and len(self.rough.walls) >= 4:
            course.wall((self.rough.walls_at() + odom.pose[2]) % (math.pi / 2), self.wall_here is None)
            self.wall_here = True
        if ready is None or ready[0] < self.still_from or now - ready[0] > .5 or not ready[1]:
            return
        course.see(odom.pose, ready[1])
        if course.frozen:
            moved = course.seen_again(self.frame)
            if moved is not None:
                self._lay_course(moved)
            return
        if self.localization.locked and self.frame is None:
            return                      # found again on the old map
        if ready[1]:
            self._measure_walls()
        frame = course.both() or (course.single() if self.alone else None)
        if frame is not None:
            self._lay_course(frame)

    def _lay_course(self, frame):
        from course_fix import compose
        self.frame = frame
        pose = compose(frame, self.motion.odom.pose)
        self.ekf.initialize_from_tag(self.ekf.stamp, pose, (.03, .03, .02))
        self.localization.initialized = self.localization.locked = True
        self.localization.last_tag = self.ekf.stamp

    def _keep_to_map(self):
        """The filter only smooths; the place comes from the one LiDAR map."""
        from course_fix import compose
        if self.motion.stamp == self.fixed_at:
            return
        self.fixed_at = self.motion.stamp
        pose = compose(self.frame, self.motion.odom.pose)
        noise = ((.005**2, 0., 0.), (0., .005**2, 0.), (0., 0., .003**2))
        if not self.ekf.correct_scan(self.ekf.stamp, pose, noise, (.015**2, .01**2)):
            self.ekf.initialize_from_tag(self.ekf.stamp, pose, (.03, .03, .02))

    def tags_noted(self, now):
        """Enough still pictures of every tag in view: no need to wait here any longer."""
        visible = self.visible_tag_ids(now)
        return bool(self.course and visible and all(self.course.seen_enough(i) for i in visible))

    def one_tag_must_do(self):
        """After a full turn: True when the course can be fixed from what was seen."""
        if self.course is None or self.localization.locked:
            return False
        self.alone = True
        self._measure_walls()
        frame = self.course.both() or self.course.single()
        if frame is not None:
            self._lay_course(frame)
        return frame is not None

    def freeze_course(self):
        """The full turn is done: work out the course once more from everything seen, then keep it."""
        course = self.course
        if course is None or course.frozen:
            return
        if course.sightings:
            self._measure_walls()
            frame = course.both() or course.single()
            if frame is not None:
                self._lay_course(frame)
        course.frozen = True

    def _measure_walls(self):
        from course_fix import map_direction
        own = self.motion.odom.landmarks
        self.course.mapped = map_direction(own.xy[:own.count])

    def course_map(self):
        """The landmarks in course coordinates, for the saved map."""
        if self.course is None:
            return self.drift.map
        from static_map import StaticMap, to_world
        own, result = self.motion.odom.landmarks, StaticMap()
        n = result.count = own.count
        if self.frame is not None:
            result.xy[:n] = to_world(own.xy[:n], self.frame)
        for name in ('var', 'point_var', 'hits'):
            getattr(result, name)[:n] = getattr(own, name)[:n]
        return result

    def _new_position(self):
        cfg = self.cfg
        self.ekf = EncoderGyroEKF(wheel_diameter_m=cfg['wheel_diameter_m'][0],
            counts_per_rev=cfg['counts_per_rev'][0], track_width_m=cfg['track_width_m'],
            gyro_weight=.95, process_noise=(.002, .002, 5e-6, 1e-8))
        zone = cfg['arena_zones_rulebook']['start']
        _, ya = rulebook_to_internal(0., zone['y_min'], cfg['arena_height_m'])
        _, yb = rulebook_to_internal(0., zone['y_max'], cfg['arena_height_m'])
        # The first turn can carry the rover a little out of the start area.
        spare = .4 if cfg.get('rough_start') else 0.
        self.localization = LocalizationManager(self.ekf,
            start_zone=(zone['x_min'] - spare, zone['x_max'] + spare, min(ya, yb) - spare, max(ya, yb) + spare))

    def find_again(self, packet, now):
        """Tracking was lost on the way. True once the LiDAR has found the rover on its own map."""
        scan = self.lidar.get()
        if scan is None or not 0 <= now - scan.received <= self.cfg['lidar_max_age_s']:
            return False
        moved = self.motion.find_again(scan, now)
        if moved is None:
            return False
        self.ekf.moved_unseen(*moved)
        self.measured_motion, self.stationary = (0., 0.), False
        self.motion_window.clear()
        return True

    def _recognise_place(self, scan):
        """Lost earlier: the map from before gives the position just as the tags do."""
        if self.localization.locked:
            self.old_map = None         # a tag was faster
        elif not self.stationary:
            self.old_map.moved()
        else:
            pose = self.old_map.look(scan)
            if pose is not None and self.course is not None:
                odom = self.motion.odom
                odom.landmarks = self.old_map.landmarks
                odom.resume_at(scan, tuple(pose))
                self.motion.held, self.motion.aside = tuple(pose), 0.
                self.course, self.old_map = self.old_course, None
                self.course.moved()
                self._lay_course(self.old_frame)
            elif pose is not None and self.ekf.initialize_from_tag(self.ekf.stamp, pose, (.06, .06, .04)):
                self.localization.initialized = self.localization.locked = True
                self.drift.map, self.old_map = self.old_map.landmarks, None

    def start_over(self, now, *, anywhere=False):
        """Tracking was lost while still turning in the start area: find the position afresh."""
        if self.course is not None:
            if anywhere and self.frame is not None and self.motion.odom.landmarks.count >= 60:
                from keep_going import FindAgain
                self.old_map = FindAgain(self.motion.odom.landmarks, self.motion.odom.pose)
                self.old_course, self.old_frame = self.course, self.frame
        elif anywhere and self.drift and self.localization.locked and self.drift.map.count >= 60:
            from keep_going import FindAgain
            self.old_map = FindAgain(self.drift.map, tuple(self.ekf.state[:3]))
        self.motion.restart()
        self._new_position()
        self.localization.lock_timeout = 150.
        if anywhere:
            w, h = self.cfg['arena_width_m'], self.cfg['arena_height_m']
            self.localization.start_zone = (-.4, w + .4, -.4, h + .4)
        self.clock_offset = ClockOffset()
        self.previous_counts = self.previous_esp_ms = self.unwrapped_ms = self.last_stamp = None
        self.gyro_samples, self.measured_motion, self.stationary = [], (0., 0.), False
        self.motion_window.clear()
        self.waiting_tags.clear()
        if self.drift:
            self.drift = LidarDriftCorrector(self.cfg)
        if self.map_path and not anywhere and self.course is None:
            from saved_map import SavedMapCheck
            self.saved = SavedMapCheck(self.map_path, self.cfg)
        if self.rough:
            self.rough = type(self.rough)()
        if self.course is not None:
            self._new_course()
        self.started_at = now

    def _detect_tags(self):
        last_stamp = None
        while not self.done.is_set():
            frame = self.camera.get()
            if frame is None or frame[0] == last_stamp:
                self.done.wait(.01)
                continue
            last_stamp = frame[0]
            try:
                result = self.tagger.detect(frame[1], frame[0])
                with self.tag_lock:
                    self.last_detection = frame[0]
                    self.tags = result
                    self.tag_error = ''
            except Exception as exc:
                with self.tag_lock:
                    self.tags = []
                    self.tag_error = str(exc)

    def visible_tag_ids(self, now):
        with self.tag_lock:
            if self.last_detection is None or not 0 <= now - self.last_detection <= .75:
                return []
            return sorted(tag['id'] for tag in self.tags)

    def jpeg(self):
        return self.camera.get_jpeg()

    @property
    def map_message(self):
        if self.course is not None:
            return self.course.message or 'Looking for the tags to fix the course on the map'
        return self.saved.message if self.saved else ''

    def save_map(self, *, wait=False):
        """Write the map without holding up the motor watchdog."""
        if not self.map_path or not self.trusted or self.course_map().count < 30:
            return
        if self.saved.pending:
            return  # do not replace the earlier map before it has been checked
        from saved_map import snapshot, write
        data = snapshot(self.cfg, self.course_map(), self.navigator.mapper)
        def work():
            with self.map_lock:
                try:
                    write(self.map_path, data)
                except OSError as exc:
                    self.saved.message = f'Map could not be saved: {exc}'
        if wait:
            work()
        else:
            threading.Thread(target=work, daemon=True).start()

    def observe(self, packet, now):
        self.trusted = False
        state = self._observe(packet, now)
        self.trusted = state == 'LOCALIZED_STOPPED' and self.ekf.position_std <= .20
        if self.trusted and now - self.map_saved_at >= 10.:
            # Losing a device or the Pi's power ends the run without a trusted pose to
            # save from, so keep a recent copy on disk while driving.
            self.map_saved_at = now
            self.save_map()
        return state

    def _observe(self, packet, now):
        from lidar import scan_usable

        frame = self.camera.get()
        scan = self.lidar.get()
        if frame is None and now - self.started_at <= 5.:
            return 'WAIT_CAMERA'
        if frame is not None and 0 <= now - frame[0] <= .5:
            self.seeing_at = now
        elif not self.localization.locked or now - self.seeing_at < 2.:
            # Without a position yet the tags are needed. The camera is opened again by itself.
            raise LateData(f'Camera frame is missing or stale: {self.camera.error or "waiting for a picture"}')
        # Later the LiDAR alone holds the position: drive on without the camera.
        # Open ground returns few or no points. Require a live scanner, not landmarks:
        # position comes from tags/encoders and the LiDAR only looks for obstacles.
        scan_live = (scan is not None and 0 <= now - scan.received <= self.cfg['lidar_max_age_s']
                     if self.cfg['open_space_mode'] else scan_usable(scan, self.cfg, now))
        if not scan_live:
            if now - self.started_at <= 5. and not self.localization.locked:
                return 'WAIT_LIDAR'
            raise LateData(f'Fresh LiDAR scan required: {self.lidar.error or "scan missing or unusable"}')
        if self.saved is not None and self.saved.pending:
            self.saved.prepare()        # while still looking for the tags, so nothing waits for it
        output = packet.wheel_output_pwm if packet is not None else None
        if output is None or any(output) or self.powered_at == math.inf:
            self.powered_at = now
        if self.motion is not None:
            # Role 2 is not needed: the LiDAR measures travel and turning.
            packet = self.motion.update(packet, scan, now)
            if packet is None:
                if now - self.started_at > 30. and not self.motion.started and not self.keep_looking:
                    raise RuntimeError(f'LiDAR cannot track position here: {self.motion.problem}. '
                                       'It needs walls or large objects within its range')
                return 'WAIT_SCAN_MATCH'
        if (packet is None or not packet.imu_valid or packet.imu_yaw_rate_radps is None
                or packet.imu_age_ms is None or packet.imu_age_ms > 50):
            raise RuntimeError('Fresh role-2 MPU-6500 telemetry is required')
        if not 0 <= now - packet.received <= (self.cfg['lidar_max_age_s'] if self.motion else .20):
            raise LateData('Wheel encoder telemetry is stale')

        if self.ekf.stamp is None and now-self.started_at > 30. and not self.keep_looking:
            raise RuntimeError('Could not calibrate gyro bias while stationary')
        if self.previous_esp_ms != packet.ms:
            gyro = self.gyro_sign * packet.imu_yaw_rate_radps
            if self.previous_esp_ms is None:
                self.unwrapped_ms = packet.ms
                deltas = (0, 0, 0, 0)
                dt = 0.
            else:
                dt_ms = delta32(packet.ms, self.previous_esp_ms)
                if not 0 < dt_ms <= (1200000 if self.motion else 500):
                    raise RuntimeError('Encoder telemetry clock gap exceeds 0.5 s')
                self.unwrapped_ms += dt_ms
                dt = dt_ms / 1000.
                deltas = tuple(delta32(a, b) for a, b in zip(packet.counts, self.previous_counts))
            self.clock_offset.observe_arrival(self.unwrapped_ms, packet.received)
            stamp = min(packet.received, self.clock_offset.to_pi_time(self.unwrapped_ms))
            if self.last_stamp is not None:
                stamp = max(stamp, self.last_stamp + dt / 2)
            self.previous_esp_ms, self.previous_counts = packet.ms, packet.counts

            distances = [n * scale for n, scale in zip(deltas, self.wheel_metres_per_count)]
            left, right = sum(distances[:2]) / 2, sum(distances[2:]) / 2
            moving = max(abs(value) for value in distances) > .002
            if self.ekf.stamp is None:
                if self.motion:
                    self.gyro_samples.append(0.)    # turning seen by the LiDAR has no bias
                elif packet.mode != 0 or moving:
                    self.gyro_samples.clear()
                else:
                    self.gyro_samples.append(gyro)
                if len(self.gyro_samples) < 20:
                    return 'CALIBRATING_IMU'
                self.ekf.calibrate_gyro_bias(self.gyro_samples, still=True)
                self.gyro_samples.clear()
            if dt:
                self.measured_motion = ((left + right) / (2 * dt),
                    (right - left) / (self.cfg['track_width_m'] * dt))
            self.motion_window.append((stamp, moving or abs(gyro - self.ekf.state[3]) > .08))
            while len(self.motion_window) > 1 and self.motion_window[1][0] <= stamp - .3:
                self.motion_window.popleft()
            self.stationary = (stamp - self.motion_window[0][0] >= .25
                               and not any(motion for _, motion in self.motion_window))
            # Scan matching along a corridor jitters by centimetres. Without motor power for
            # this long the rover stands still, unless somebody is really pushing it.
            if (self.motion and now - self.powered_at > PARKED_S and abs(self.measured_motion[0]) < .25
                    and abs(self.measured_motion[1]) < .15):
                self.measured_motion, self.stationary = (0., 0.), True
            # A LiDAR search can span several revolutions; the filter takes short steps.
            start = self.ekf.stamp
            steps = 1 if start is None else max(1, math.ceil((stamp - start) / .45))
            aside = 0.
            if self.motion:
                aside, self.motion.aside = self.motion.aside, 0.
            for i in range(1, steps + 1):
                self.ekf.predict_counts(stamp if i == steps else start + (stamp - start) * i / steps,
                                        left / steps / self.ekf.wheel_m, right / steps / self.ekf.wheel_m,
                                        gyro, slip_limit_m=self.slip_limit, side_m=aside / steps)
            self.last_stamp = stamp

        if self.ekf.stamp is None:
            return 'CALIBRATING_IMU'
        if self.ekf.slip_detected and self.motion is None:
            raise RuntimeError(f'Encoder/gyro slip estimate {self.ekf.slip_m:.3f} m exceeds configured limit')

        with self.tag_lock:
            detected, observations, error = self.last_detection, list(self.tags), self.tag_error
        if error and self.motion is None:
            raise RuntimeError(f'AprilTag processing failed: {error}')
        if detected is not None and detected != self.queued_frame:
            self.queued_frame = detected
            self.waiting_tags.append((detected, observations))
        if self.rough and (not self.localization.locked or self.course is not None and not self.course.frozen):
            # Scan matching jitters at rest; only a real turn makes the walls worth measuring again.
            v, w = self.measured_motion
            self.rough.look(scan, self.stationary or abs(v) < .05 and abs(w) < .1)
        # Motion samples can trail the camera, by up to a revolution with LiDAR
        # motion. Hold each sighting until the pose history reaches it.
        ready = None
        while self.waiting_tags and self.waiting_tags[0][0] <= self.ekf.stamp:
            ready = self.waiting_tags.popleft()
        if self.course is not None:
            self._collect_tags(scan, now, ready)
        elif ready is not None:
            detected, observations = ready
            if self.rough:
                try:
                    observations = (self.rough.on_the_way if self.localization.locked else self.rough.correct)(observations)
                except TagsExchanged:
                    # Two tags put up the wrong way round are still two known places.
                    self.tagger.exchanged = not self.tagger.exchanged
                    self.rough = type(self.rough)()
                    self.waiting_tags.clear()
                    observations = []
            if 0 <= now - detected <= .5 and observations:
                # Contradictory tag poses cannot establish a lock.
                best = min(observations, key=lambda obs: obs['distance_m'])
                if self.localization.locked and 'landmark' in best:
                    # Two tags together also fix the heading; use every one seen.
                    for observation in observations:
                        self.localization.observe_tag(observation)
                elif ((self.localization.locked or self.stationary)
                        and all(math.dist(best['pose'][:2], obs['pose'][:2]) <= .20 for obs in observations)):
                    self.localization.observe_tag(best)
        if self.old_map is not None:
            self._recognise_place(scan)
        if not self.localization.locked:
            if now - self.started_at > self.localization.lock_timeout and not self.keep_looking:
                raise RuntimeError('No stable AprilTag lock in the surveyed start area')
            self.scan = scan
            return 'WAIT_TAG_LOCK'
        if self.saved is not None and self.saved.pending:
            landmarks = self.saved.examine(self.ekf, scan)
            if landmarks is not None:
                self.drift.map = landmarks
                self.navigator.mapper.restore(*(self.saved.data[k] for k in ('obstacles', 'holes', 'piles')),
                                              pose=self.ekf.state[:3])
            elif self.saved.pending:
                return 'CHECKING_SAVED_MAP'
        if self.course is not None:
            if self.frame is not None:
                self._keep_to_map()
        elif self.drift is not None and not self.hold_map:
            self.drift.update(self.ekf, scan)
        limit = self.cfg['camera_position_std_limit_m']
        if self.ekf.position_std > limit and self.motion is None:
            raise RuntimeError(f'Fused pose uncertainty exceeded {limit:g} m')
        self.scan = scan
        if not self.hold_map:
            self.navigator.mapper.update(self.ekf, scan)
        return 'LOCALIZED_STOPPED'

    def detach_camera(self):
        """Keep the open camera for the operator view when this mission closes."""
        self.camera_detached = True
        return self.camera

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.done.set()
        self.tag_thread.join(timeout=1.)
        for device in (self.lidar,) if self.camera_detached else (self.lidar, self.camera):
            try:
                device.close()
            except Exception:
                pass
