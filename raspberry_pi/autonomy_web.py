"""Browser LiDAR missions sharing the keyboard controller's sole USB owner."""
from dataclasses import replace
import math
from pathlib import Path
import secrets
import threading
import time
from types import SimpleNamespace

from keep_going import CannotGoOn
from keyboard_drive import INPUT_TIMEOUT
from lidar_navigation import TrackingGapError
from sensor_panel import SensorReadings


def scan_diagnostics(scan, cfg, now):
    result = {'lidar_port': cfg['lidar_port'], 'lidar_baud': cfg['lidar_baud'],
              'scan_points': len(scan.points) if scan else 0,
              'scan_age_s': max(0., now-scan.received) if scan else None,
              'latest_scan_received': scan.received if scan else None,
              'scan_max_gap_deg': scan.max_gap_deg if scan else None,
              'required_points': cfg['lidar_min_points'],
              'maximum_age_s': cfg['lidar_max_age_s'],
              'coverage_check_enabled': False,
              'frame_points': scan.frame_points if scan else (),
              'body_length_m': cfg['body_length_m'], 'body_width_m': cfg['body_width_m'],
              'body_mask': cfg['lidar_frame_masks'] if cfg['lidar_self_mask_enabled'] else []}
    if scan:
        result['scan_preview'] = scan.points[::max(1, math.ceil(len(scan.points)/720))]
        result['preview_range_m'] = cfg['lidar_max_m']
    return result


def planning_view(cfg, map_id, revision=0):
    """A grey coordinate canvas exists before the first usable LiDAR return."""
    n=math.ceil(cfg['map_size_m']/cfg['grid_resolution_m'])
    return {'state':'WAIT_SCAN','error':'Waiting for LiDAR positioning features; you can set a destination now',
            'ready':False,'localized':False,'revision':revision,'map_id':map_id,
            'pose':(0.,0.,0.),'goal':None,'reachable':False,'goal_reachable':False,
            'path':[],'pwm':(0,0),'complete':False,'map_version':f'{map_id}:planning',
            'body_length_m':cfg['body_length_m'],'body_width_m':cfg['body_width_m'],
            'body_mask':cfg['lidar_frame_masks'] if cfg['lidar_self_mask_enabled'] else [],
            'map':{'n':n,'origin':-n*cfg['grid_resolution_m']/2,
                   'resolution':cfg['grid_resolution_m'],'cells':[0]*(n*n),'allowed':[0]*(n*n)}}


class MappingWorker:
    """Only this worker touches the mapper; it never writes to the motor link."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.revision = 0
        self.reset_requested = False
        self.goal = None
        self.running = False
        self.spin_requested=False
        self.stationary_verified=False
        self.stationary_updated=0.
        self.map_id=secrets.token_hex(8)
        self.snapshot=planning_view(cfg,self.map_id)
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def command(self, *, goal=None, running=False, reset=False, spin=False):
        with self.lock:
            self.goal, self.running = goal, running
            self.spin_requested=spin
            self.reset_requested |= reset
            self.revision += 1
            return self.revision

    def get(self):
        with self.lock:
            return dict(self.snapshot)

    def set_stationary(self,verified):
        with self.lock:
            self.stationary_verified=bool(verified)
            self.stationary_updated=time.monotonic()

    def _run(self):
        lidar = None
        try:
            import numpy as np
            from lidar import Lidar, LidarLost, scan_usable
            from lidar_navigation import LidarMission, ScanTrackingError, TrackingGapError
            from wheel_speed import WheelSpeedPwm
            cfg = dict(self.cfg, operator_confirm_stations=False)
            lidar = Lidar(cfg)
            mission = LidarMission(cfg)
            rotation=None
            version = -1
            fault = ''
            recoverable_gap=False
            unplugged, opened_at = False, time.monotonic()
            map_id = self.map_id
            view = planning_view(cfg,map_id)
            last_attempt = None
            map_number = 0
            map_time = -math.inf
            map_view = view['map']
            while not self.done.is_set():
                began = time.monotonic()
                with self.lock:
                    revision, goal, running = self.revision, self.goal, self.running
                    spin=self.spin_requested
                    reset = self.reset_requested
                    stationary=(self.stationary_verified and 0<=began-self.stationary_updated<=.25)
                    self.reset_requested = False
                if not stationary or running or spin:
                    mission.odom.recovery_samples=[]
                    mission.odom.recovery_stamp=None
                if reset:
                    mission = LidarMission(cfg)
                    map_id = secrets.token_hex(8)
                    fault = ''
                    recoverable_gap=False
                    view = planning_view(cfg,map_id,revision)
                    last_attempt = None
                    map_view = view['map']
                    map_time = -math.inf
                if revision != version:
                    from station_rotation import PickupDeparture
                    rotation=PickupDeparture() if spin else None
                    rotation_power=WheelSpeedPwm(cfg,'LiDAR scans') if cfg['lidar_speed_control'] else None
                    new_goal=tuple(goal or (0.,0.))
                    if tuple(mission.cfg['waypoints'][0])!=new_goal:
                        mission.path=[]
                    mission.cfg = dict(cfg, waypoints=[new_goal], waypoint_names=['Destination'])
                    mission.waypoint = 0
                    mission.complete = mission.waiting = False
                    mission.started = mission.progress_time = None
                    mission.motion.reset()
                    version = revision
                    # Acknowledge receipt before scan matching or route search.
                    # This snapshot cannot authorize motion: its output is zero
                    # and ready stays false until processing has completed.
                    with self.lock:
                        if version==self.revision:
                            self.snapshot=dict(view,revision=version,state='PLANNING',
                                               ready=False,pwm=(0,0),complete=False)
                scan = None
                try:
                    if unplugged and began-opened_at > 4.:
                        # Keep the map: the rover is found on it again once scans return.
                        opened_at = began
                        lidar.close()
                        lidar = Lidar(cfg)
                    scan = lidar.get()
                    if scan is not None:
                        unplugged = False
                    if fault and recoverable_gap and stationary and not running and not spin:
                        if mission.odom.recover_stopped(scan,began):
                            fault='';recoverable_gap=False
                            mission.motion.reset()
                            last_attempt=None
                    if fault:
                        raise RuntimeError(fault)
                    if not scan_usable(scan, cfg, began):
                        mission.motion.reset()
                        feature_wait=scan is not None and 0<=began-scan.received<=cfg['lidar_max_age_s']
                        message=(f'LiDAR positioning needs external landmarks: {len(scan.points)} usable points, '
                                 f'{cfg["lidar_min_points"]} needed. {len(scan.frame_points)} more are ignored because they are '
                                 'inside the rover outline. Move nearby objects away from the LiDAR; '
                                 'destination can be saved while waiting'
                                 if feature_wait else 'Waiting for fresh LiDAR scans; destination can be saved while waiting')
                        view.update(state='WAIT_FEATURES' if feature_wait else 'WAIT_SCAN', error=message,
                                    pwm=(0, 0), reachable=False,
                                    ready=False, revision=version, map_id=map_id,
                                    **scan_diagnostics(scan, cfg, time.monotonic()))
                        with self.lock:
                            if version == self.revision:
                                self.snapshot = dict(view)
                        self.done.wait(.05)
                        continue
                    attempt = (scan.received, version)
                    if attempt == last_attempt:
                        self.done.wait(.01)
                        continue
                    last_attempt = attempt
                    pwm = mission.step(scan, began, drive=running and goal is not None)
                    if rotation is not None:
                        pwm=rotation.step(mission.odom.pose,scan,mission.grid,cfg,began,mission.odom.v,mission.odom.w)
                        mission.state=rotation.state
                        if rotation_power is not None:
                            # The fixed scale is too weak to turn a loaded rover.
                            scale=cfg['max_wheel_mps']/cfg['lidar_drive_max_pwm']
                            pwm=rotation_power.step(tuple(p*scale for p in pwm),(mission.odom.v,mission.odom.w),began)
                    now = time.monotonic()
                    if not scan_usable(scan, cfg, now):
                        raise ScanTrackingError('Scan expired during navigation processing')
                    reachable = False
                    preview = mission.path
                    goal_reachable = False
                    if goal is not None:
                        if not running:
                            preview = mission.plan_to_goal(goal)
                        goal_reachable = (math.dist(mission.odom.pose[:2], goal) <= cfg['goal_tolerance_m']
                                     or bool(preview) and math.dist(preview[-1], goal) <= cfg['goal_tolerance_m'])
                        reachable = goal_reachable or bool(preview)
                    if running and not reachable and not mission.complete:
                        pwm=(0,0)
                        mission.motion.reset()
                        if mission.speed_control:mission.speed_control.reset()
                        mission.state='WAIT_ROUTE'
                    if rotation is not None:reachable=True
                    # Publish control results per new scan. Build the large display
                    # arrays at 5 Hz; they are never used to authorize wheel motion.
                    if map_view is None or now-map_time >= .20:
                        cells = np.zeros(mission.grid.free.shape, dtype=np.uint8)
                        cells[mission.grid.free] = 1
                        cells[mission.grid.occupied] = 2
                        map_view = {'n': mission.grid.n, 'origin': mission.grid.origin,
                                    'resolution': mission.grid.res, 'cells': cells.ravel().tolist(),
                                    'allowed': mission.grid.allowed.ravel().astype(int).tolist()}
                        map_number += 1
                        map_time = now
                    route_messages={
                        'CURRENT_FOOTPRINT_NOT_CLEAR':'Current chassis footprint has occupied or unobserved cells',
                        'NO_SAFE_START_HEADING':'No observed turn or checked reverse exit fits from the current heading',
                        'SEARCH_BUDGET_NO_PROGRESS':'Planning time budget reached; retrying',
                        'NO_CONNECTED_OBSERVED_ROUTE':'No connected observed path is available yet'}
                    route_message=route_messages.get(mission.route_reason,'Waiting for connected observed space') if not reachable else ''
                    footprint_obstacles=mission.grid.footprint_obstacles(mission.odom.pose) if hasattr(mission.grid,'footprint_obstacles') else []
                    if not reachable and footprint_obstacles:
                        obstruction=footprint_obstacles[0]
                        route_message+=(f'; measured return at body x={obstruction["body_x_m"]:.3f} m, '
                                        f'y={obstruction["body_y_m"]:.3f} m; clearance '
                                        f'{obstruction["clearance_m"]*100:.1f} cm / required {cfg["margin_m"]*100:.1f} cm')
                    route_error='Waiting for an observed route: '+route_message if running and not reachable else ''
                    result = {'state': mission.state, 'error': route_error, 'ready': True,
                              'localized':True, 'route_reason':mission.route_reason, 'route_message':route_message, 'revision': version,
                              'map_id': map_id, 'pose': mission.odom.pose, 'goal': goal,
                              'reachable': reachable, 'goal_reachable':goal_reachable, 'path': preview, 'pwm': pwm,
                              'complete': mission.complete, 'computed': time.monotonic(),
                              'rotation_complete': bool(rotation and rotation.complete),
                              'rotation_degrees': math.degrees(rotation.angle) if rotation else 0.,
                              'departure_reverse_m': rotation.reverse_distance if rotation else 0.,
                              'scan_received': scan.received, 'scan_points': len(scan.points),
                              'scan_match': mission.odom.match,
                              'cruise_mps': cfg['cruise_mps'],
                              'command_velocity': {'linear_mps': mission.motion.v, 'yaw_radps': mission.motion.w},
                              'processing_s': time.monotonic()-began,
                              'footprint_obstacles': footprint_obstacles,
                              'travelled_path': [p[:2] for p in list(mission.travelled_poses)[::max(1,len(mission.travelled_poses)//500)]],
                              'map_version': f'{map_id}:{map_number}', 'map_computed': map_time,
                              'map': map_view}
                except Exception as exc:
                    mission.motion.reset()
                    previous = mission.odom.previous
                    unplugged = unplugged or isinstance(exc, LidarLost)
                    initial_wait=(isinstance(exc,ScanTrackingError) or unplugged) and previous is None
                    retry = initial_wait or (isinstance(exc, ScanTrackingError) and scan is not None and previous is not None
                             and 0 <= scan.received-previous.received <= cfg['lidar_tracking_max_gap_s'])
                    recoverable_gap = (recoverable_gap or unplugged or isinstance(exc,TrackingGapError)
                                       or isinstance(exc,ScanTrackingError) and previous is not None and scan is not None
                                       and scan.received-previous.received>cfg['lidar_tracking_max_gap_s'])
                    fault = '' if retry else str(exc)
                    # A rejected pose never drives. One noisy revolution can be
                    # retried against the last accepted scan while its gap is valid.
                    # The USB supervisor holds zero during bounded tracking recovery.
                    result = dict(view, state='RECOVER_LOCALIZATION' if fault and recoverable_gap and stationary and not running and not spin else 'WAIT_LOCALIZATION' if initial_wait else 'TRACKING_HOLD' if retry else 'FAULT',
                                  error=('Waiting for usable LiDAR positioning features: '+str(exc)) if initial_wait else str(exc),
                                  localized=previous is not None,
                                  ready=False, reachable=False, pwm=(0, 0), path=[],
                                  revision=version, map_id=map_id,
                                  map_kept=bool(fault) and recoverable_gap)
                    if unplugged:
                        result['error']=('The LiDAR USB connection was lost; rover stopped. Push its cable in firmly. '
                                         'It reconnects by itself and the map and saved points are kept')
                    elif fault and recoverable_gap and stationary and not running and not spin:
                        result['error']=('Position lost; rover stopped. Finding it again on the map. If this stays, '
                                         'the rover was moved: press New map at current position')
                result['processing_s'] = time.monotonic()-began
                result.update(scan_diagnostics(scan, cfg, time.monotonic()))
                view = result
                with self.lock:
                    # A stop/new goal/reset can overtake a slow mapping computation.
                    if version == self.revision:
                        self.snapshot = result
                self.done.wait(max(0, .05-(time.monotonic()-began)))
        except Exception as exc:
            with self.lock:
                self.snapshot = dict(self.snapshot,state='FAULT',error=str(exc),ready=False)
        finally:
            if lidar:
                lidar.close()

    def close(self):
        self.done.set()
        self.thread.join(timeout=2)


class RoverControl:
    """Serialize operator input and choose exactly one source of wheel commands."""
    def __init__(self, keyboard, config_path, worker_factory=MappingWorker):
        self.keyboard = keyboard
        self.config_path = Path(config_path)
        self.ports = {}
        self.found = None
        self.rescan = False
        self.known_ports = None
        self.ports_changed_at = None
        self.worker_factory = worker_factory
        self.worker = None
        self.cfg = None
        self.lock = threading.RLock()
        self.sequences = {}
        self.active = False
        self.owner = None
        self.last_input = 0.
        self.goal = None
        self.revision = None
        self.drive = None
        self.packet = None
        self.auto_error = ''
        self.stopped_at = None
        self.last_packet = None
        self.hold_since = None
        self.hold_reason = ''
        self.route_wait_since=None
        self.route_wait_reason=''
        self.origin_reference_valid=False
        self.map_reset_pending=False
        self.work_points = {}
        self.selected_work_point = None
        self.excavation_recipe = None
        self.excavation_cycle = None
        self.drop_recipe = None
        self.cycle_kind = None
        self.pending_revision = None
        self.worker_wait_since = None
        self.rotate_after_pickup=False
        self.post_pickup_spin=False
        self.camera_nav=None
        self.preview_camera=None
        self.closing=None
        self.preview_error=''
        self.preview_tags = (0., [])
        self.camera_active=False
        self.camera_stop_requested=False
        self.stop_sent_at=None
        self.stop_confirmed_at=None
        self.camera_mission=None
        self.camera_arm_started=None
        self.camera_drive_ready=False
        self.camera_speed=None
        self.camera_notice=''
        self.mission_log=None
        self.scan_late_since=None
        self.paused_at=self.radio_at_start=self.mission_packet=self.link=None
        self.map_notice=''
        self.arena_map=None
        self.calibration=None
        self.sensors=SensorReadings()
        self.view=None               # LiDAR opened only to show it during telerobotic driving
        self.view_cfg=None
        self.view_wanted_at=self.view_failed_at=-math.inf
        self.kept_stops=None         # calibration stops left on disk by an earlier attempt
        self.practice = False
        self.camera_setup=self._camera_setup()

    def set_ports(self, ports, found):
        with self.lock:
            self.ports, self.found = dict(ports), dict(found)
            self.known_ports = self.ports_changed_at = None

    def watch_ports(self, ports, now):
        """Rescan by itself, while disarmed, after a missing device's cable is plugged in."""
        with self.lock:
            ports = set(ports)
            if self.known_ports is None or ports < self.known_ports:
                self.known_ports, self.ports_changed_at = ports, None
            if self.found is None or len(self.found) == 3 or ports == self.known_ports:
                return
            if self.ports_changed_at is None:
                self.ports_changed_at = now
            # A digging mission can wait a moment to get its excavator board back.
            waits = (self.camera_active and callable(getattr(self.camera_mission, 'carry_on', None))
                     and 'excavator' not in self.found and self.camera_mission.cycle is None)
            busy = (self.active or self.keyboard.armed or self.camera_active and not waits or self.camera_stop_requested)
            if now-self.ports_changed_at >= 2. and not busy:  # let the board finish booting
                self.known_ports, self.ports_changed_at = ports, None
                self.rescan = True

    def take_rescan(self):
        with self.lock:
            requested, self.rescan = self.rescan, False
            return requested

    def devices(self, link, pkt):
        """Short connection summary for the dashboard: ok, warn or bad."""
        if self.found is None:
            return []
        def port(role):
            path = self.found.get(role)
            return Path(path).resolve().name if path else 'not found'
        deaf = getattr(link, 'wheels_only', False)
        live = link is not None and pkt is not None
        rows = [('Wheels ESP32', port('wheels'), *(('ok', 'Connected') if live else ('bad', 'No data'))),
                ('Excavator ESP32', port('excavator'), *(('bad', 'Not found · wheels only') if 'excavator' not in self.found else
                                                         ('warn', 'Found · waiting for the wheels board') if link is None and 'wheels' not in self.found else
                                                         ('warn', 'Sends data, ignores commands') if live and deaf else
                                                         ('warn', 'Sends data, commands checked on arming') if live and not getattr(link, 'excavator_answered', True) else
                                                         ('ok', 'Connected') if live else ('bad', 'No data'))),
                ('LiDAR', port('lidar'), *(('ok', 'Connected') if 'lidar' in self.found else ('bad', 'Not found')))]
        camera = Path('/dev/video0')
        rows.append(('Webcam', camera.name, *(('ok', 'Connected') if camera.exists() else ('bad', 'Not found'))))
        return [dict(zip(('name', 'port', 'level', 'text'), row)) for row in rows]

    def _forward(self, pwm):
        """Last guard: never ask for reverse while it is configured as unavailable."""
        allowed = not self.cfg['forward_only'] or self.camera_active and getattr(self.camera_mission, 'may_reverse', False)
        return tuple(pwm) if allowed else tuple(max(0, value) for value in pwm)

    def _fresh(self, snapshot, now):
        return (snapshot.get('ready') and 0 <= now-snapshot.get('computed', 0) <= self.cfg['lidar_max_age_s']
                and 0 <= now-snapshot.get('scan_received', 0) <= self.cfg['lidar_max_age_s'])

    @property
    def map_path(self):
        from practice_arena import map_name
        return Path(self.config_path).with_name(map_name(self.practice))

    def _camera_setup(self):
        from config import load_config,camera_navigation_blockers
        from competition_arena import reference_setup, validate_zones
        try:
            cfg = dict(load_config(self.config_path), **self.ports)
            self.practice = cfg['corridor_practice']['active']
            validate_zones(cfg)
            blockers=camera_navigation_blockers(cfg, route_only=True)
            survey = reference_setup(cfg)
            from zone_tour_mission import zone_tour_points_rulebook
            return {'max_duration_s': cfg['competition_run_limit_s'],
                    'arena_m': [cfg['arena_width_m'], cfg['arena_height_m']],
                    'zones': cfg['arena_zones_rulebook'],
                    'open_space': cfg['open_space_mode'],
                    'test_mode': cfg.get('camera_test_mode', False),
                    'route_only': True, 'body_m': [cfg['body_length_m'], cfg['body_width_m']],
                    'blockers': blockers,
                    'work_points_rulebook': zone_tour_points_rulebook(cfg),
                    'dig': cfg['dig_mission'],
                    'practice': cfg['corridor_practice'],
                    'rough': cfg.get('rough_start') is True,
                    'camera_mount': cfg['assumed_samples'].get('camera_extrinsics') if cfg['calibration_confirmed'] else None,
                    'tag_ids': [int(tag_id) for tag_id in survey['tags']],
                    'survey': survey}
        except (OSError, KeyError, TypeError, ValueError) as exc:
            return {'error': f'Cannot load the arena setup: {exc}'}

    REARM_AFTER_S = 1.

    def _operator_stop(self, pkt):
        """A person ended the mission: radio takeover or STOP, or the emergency stop."""
        packets = getattr(self.link, 'previous', None) or ((pkt,) if pkt else ())
        if any(p.mode == 1 or p.fault & 1 for p in packets):
            return True
        # Only a live radio receiver changes these values; without one they never move.
        channels = tuple(getattr(p, 'rc', None) for p in packets)
        if self.radio_at_start is None or len(channels) != len(self.radio_at_start):
            self.radio_at_start = channels
        return any(p.fault & 2 for p in packets) and channels != self.radio_at_start

    def suspend(self, reason, now):
        """Keep the mission after a fault: wheels off, then arm again and continue."""
        carry_on = getattr(self.camera_mission, 'carry_on', None)
        if not self.camera_active or carry_on is None or not carry_on(str(reason), now):
            return False
        if self.mission_log:
            self.mission_log.write(now, 'INTERRUPTED', reason=str(reason))
        print(f'Mission interrupted, continuing: {reason}', flush=True)
        self.paused_at = now
        self.camera_drive_ready = False
        self.camera_arm_started = self.fence_since = self.scan_late_since = None
        if self.camera_speed is not None:
            self.camera_speed.reset()
        return True

    def link_lost(self, reason):
        """USB trouble: a mission waits for the boards to come back, anything else ends."""
        with self.lock:
            if not self.suspend(reason, time.monotonic()):
                self.disarm(reason)

    def _wait_for_boards(self, now):
        """No ESP32 data. The rover has stopped by itself; keep the LiDAR position alive."""
        mission, last = self.camera_mission, self.mission_packet
        if now >= mission.deadline:
            self.halt('TIME_LIMIT_REACHED')
            return
        mission.state = 'WAITING_FOR_ESP32'
        if self.paused_at is None and not self.suspend('ESP32 telemetry lost', now):
            raise RuntimeError('ESP32 telemetry lost during the full mission')
        if last is not None:
            still = replace(last, received=now, mode=0, wheel_output_pwm=(0,) * len(last.wheel_output_pwm or (0,) * 4))
            try:
                if self.camera_nav.motion is not None and self.camera_nav.motion.started and mission.lost_since is None:
                    self.camera_nav.observe(still, now)
            except TrackingGapError:
                if self.camera_nav.localization.locked:
                    mission.lost_since = now
            except RuntimeError:
                pass

    def halt(self, reason):
        if self.camera_active:
            self.camera_notice=reason
            if getattr(self, 'mission_log', None):
                self.mission_log.close(time.monotonic(), reason)
                self.mission_log = None
            self.camera_active=False
            self.camera_stop_requested=True
            self.stop_sent_at=None
        self.rotate_after_pickup=False
        self.post_pickup_spin=False
        self.pending_revision = None
        self.worker_wait_since = None
        self.drop_recipe = None
        self.cycle_kind = None
        self.excavation_recipe = None
        self.excavation_cycle = None
        self.active = False
        self.owner = None
        self.drive = None
        self.auto_error = reason
        self.hold_since = None
        self.hold_reason = ''
        self.route_wait_since=None
        self.route_wait_reason=''
        if self.worker:
            self.revision = self.worker.command(goal=self.goal)

    def accept(self, data):
        with self.lock:
            if not isinstance(data, dict):
                raise ValueError('Expected an input object')
            now = time.monotonic()
            op, session, seq, stamp = (data.get(k) for k in ('op', 'session', 'seq', 'stamp'))
            timely = type(stamp) in (int, float) and now-INPUT_TIMEOUT <= stamp <= now
            if (not isinstance(session, str) or not 1 <= len(session) <= 64
                    or type(seq) is not int or not 0 <= seq <= 0xffffffff
                    or not (timely or op == 'camera_stop')):
                raise ValueError('Invalid or expired operator input')
            if seq <= self.sequences.get(session, -1):
                raise ValueError('Out-of-order operator input')
            if session not in self.sequences and len(self.sequences) >= 128:
                raise ValueError('Too many browser sessions; restart application')
            self.sequences[session] = seq
            if op in ('camera_start', 'auto_map', 'camera_calibrate') and self.view:
                self.view_wanted_at = -math.inf
                self._release_view()
            if op in ('camera_start', 'auto_map') and self.closing and self.closing.is_alive():
                raise ValueError('The LiDAR is still shutting down after its last use. Try again in a few seconds.')
            if op == 'rescan':
                if self.active or self.keyboard.armed or self.camera_active or self.camera_stop_requested:
                    raise ValueError('Stop and disarm before rescanning USB')
                if not self.worker and not self.view and not (self.closing and self.closing.is_alive()):
                    from usb_roles import forget_lidar
                    forget_lidar()
                self.rescan = True
                return
            if op == 'stop':
                self.halt('Stopped by operator')
                self.keyboard.accept(data)
                return
            if op in ('camera_stop', 'camera_teleop'):
                reason = ('Switching to keyboard control. Arm keyboard after STOP.'
                          if op == 'camera_teleop' else 'Force-stopped by operator')
                ended = '' if self.camera_active else self.camera_notice
                self.halt(reason)
                self.keyboard.disarm(reason)
                self.keyboard.startup_pending = False
                # The page asks why the mission ended; switching over must not hide that.
                if ended and 'Last mission:' not in ended and not ended.startswith(('Switching', 'Force-stopped')):
                    ended = f' Last mission: {ended}'
                elif 'Last mission:' in ended:
                    ended = ' ' + ended[ended.index('Last mission:'):]
                else:
                    ended = ''
                self.camera_notice = reason + ended
                self.camera_stop_requested = True
                self.stop_sent_at = None
                self.stop_confirmed_at = None
                return
            if op == 'camera_map_clear':
                if self.camera_active or self.camera_stop_requested or self.camera_nav:
                    raise ValueError('Stop the mission before clearing the saved map')
                self.map_path.unlink(missing_ok=True)
                self.camera_setup = self._camera_setup()
                return
            if op == 'camera_one_picture':
                self._one_picture(data)
                return
            if op == 'camera_arena':
                if (self.active or self.keyboard.armed or self.camera_active or self.camera_stop_requested or self.camera_nav
                        or self.calibration and not self.calibration.done.is_set()):
                    raise ValueError('Stop and disarm before changing the arena')
                from practice_arena import choose
                choose(self.config_path, data.get('practice') is True, data.get('length_m'), data.get('width_m'))
                self.camera_setup = self._camera_setup()
                self.arena_map = None
                return
            if op == 'camera_calibrate_stop':
                if self.calibration:
                    self.calibration.close()
                return
            if op == 'camera_calibrate_clear':
                if self.calibration and not self.calibration.done.is_set():
                    raise ValueError('Cancel the calibration before discarding its stops')
                from camera_autocal import StopLog
                StopLog(self.config_path).set_aside()
                self.calibration = None
                self.kept_stops = None
                return
            if op == 'camera_calibrate':
                self._start_calibration(data)
                return
            if op in ('camera_start', 'auto_map') and self.calibration and not self.calibration.done.is_set():
                raise ValueError('Finish or cancel the camera calibration first')
            if (op in ('camera_start', 'auto_map') and self.calibration
                    and self.calibration.lidar is not None and self.calibration.thread.is_alive()):
                raise ValueError('The LiDAR is still shutting down after the calibration. Try again in a few seconds.')
            if op == 'camera_start':
                if self.active or self.keyboard.armed or self.camera_active or self.camera_stop_requested:
                    raise ValueError('Wait for all other drive modes to stop')
                if self.packet is None or not 0 <= now-self.packet.received <= .25 or self.packet.mode != 0:
                    raise ValueError('Wait for fresh STOP telemetry from both ESP32 controllers')
                try:
                    from config import load_config, camera_navigation_ready, camera_navigation_blockers
                    from competition_arena import apply_tag_survey, reference_setup
                    from zone_tour_mission import ZoneTourMission
                    cfg = dict(load_config(self.config_path), **self.ports)
                    if 'arena_survey' in data:
                        cfg = apply_tag_survey(cfg, data['arena_survey'])
                    if not camera_navigation_ready(cfg, route_only=True):
                        reasons=camera_navigation_blockers(cfg, route_only=True)
                        detail='; '.join(reasons) if reasons else 'the measured hardware setup is incomplete'
                        raise ValueError(f'Mission blocked: {detail}')
                    kind = data.get('mission', 'tour')
                    if kind not in ('tour', 'dig', 'rehearsal'):
                        raise ValueError('Unknown mission')
                    if kind == 'tour':
                        mission = ZoneTourMission(cfg, now, duration_s=data.get('duration_s'))
                    else:
                        from dig_mission import DigMission, save_dig_settings, validate_dig_settings
                        if cfg['camera_drive'] != 'usb_pwm' or not cfg['open_space_mode']:
                            raise ValueError('Dig and drop needs camera_drive usb_pwm and open_space_mode')
                        settings = validate_dig_settings(cfg, data.get('settings', cfg['dig_mission']))
                        cfg = dict(cfg, dig_mission=settings)
                        if kind == 'dig' and not self.packet.implements_enabled:
                            raise ValueError('The excavator ESP32 is not connected or not accepting commands. '
                                             'Connect it, or run the rehearsal without digging')
                        mission = DigMission(cfg, now, duration_s=data.get('duration_s'), dig=kind == 'dig')
                        save_dig_settings(self.config_path, settings)
                    from wheel_speed import WheelSpeedPwm
                    self.camera_speed = (WheelSpeedPwm(cfg, 'LiDAR scans' if cfg['lidar_odometry'] else 'encoders')
                                         if cfg['camera_drive'] == 'usb_pwm' else None)
                    if self.worker:
                        self.worker.close()
                        self.worker = None
                    if self.preview_camera:
                        self.preview_camera.close()
                        self.preview_camera = None
                    from camera_navigation import CameraNavigation
                    self.camera_nav = CameraNavigation(cfg, self.map_path)
                except (OSError, ValueError, ImportError, RuntimeError) as exc:
                    raise ValueError(f'Cannot start: {exc}') from exc
                self.keyboard.disarm('Keyboard standby yielded to the full mission')
                self.keyboard.startup_pending = False
                self.cfg = cfg
                self.camera_mission = mission
                self.camera_setup = self._camera_setup()
                self.camera_setup['survey'] = reference_setup(cfg)
                self.camera_active = True
                self.camera_notice = ''
                from mission_log import MissionLog
                self.mission_log = MissionLog(Path(self.config_path).with_name('mission_logs'))
                self.scan_late_since = None
                self.paused_at = self.radio_at_start = self.mission_packet = None
                self.stop_confirmed_at = None
                self.camera_arm_started = None
                self.camera_drive_ready = False
                self.fence_since = None
                return
            if self.camera_active or self.camera_stop_requested:
                raise ValueError('Stop the full mission before changing another control mode')
            if not isinstance(op, str) or not op.startswith('auto_'):
                if self.active:
                    raise ValueError('Stop autonomous navigation before arming keyboard')
                self.keyboard.accept(data)
                return
            if op not in ('auto_map', 'auto_goal', 'auto_start', 'auto_heartbeat', 'auto_reset',
                          'auto_save_point', 'auto_select_point'):
                raise ValueError('Unknown autonomous action')
            if self.active and self.owner != session:
                raise ValueError('Another browser owns autonomous navigation')
            if op == 'auto_heartbeat':
                if self.active:
                    self.last_input = now
                return
            if self.keyboard.owner=='__startup__':
                self.keyboard.disarm('Keyboard standby yielded to autonomous controls')
                self.keyboard.startup_pending=False
            if self.active or self.keyboard.armed:
                raise ValueError('Stop all motion before changing map or destination')
            if op == 'auto_map':
                shown=self.worker.get() if self.worker is not None else {}
                if shown.get('map_kept'):
                    self.auto_error='The map is kept and the rover is found on it again by itself. To start over, press New map at current position'
                    return
                reconnect=shown.get('state')=='FAULT'
                if reconnect:
                    if (self.packet is None or self.packet.mode!=0 or not 0<=now-self.packet.received<=.25
                            or self.stopped_at is None or now-self.stopped_at<1.):
                        raise ValueError('Keep the rover stopped for one second before reconnecting LiDAR')
                    self.worker.close()
                    self.worker=None
                    self.goal=None
                    self.work_points.clear()
                    self.selected_work_point = None
                    self.map_reset_pending=False
                    self.auto_error='LiDAR reconnected at the stopped origin; select a destination'
                if self.worker is None:
                    try:
                        from config import load_config
                        self.cfg = dict(load_config(self.config_path), **self.ports)
                        self.worker = self.worker_factory(self.cfg)
                        self.revision = 0
                        self.origin_reference_valid=bool(self.packet and self.packet.mode==0
                                                        and 0<=now-self.packet.received<=.25)
                    except (OSError, ValueError, ImportError) as exc:
                        raise ValueError(f'Cannot start mapping: {exc}') from exc
                return
            if self.worker is None:
                raise ValueError('Connect LiDAR first')
            if self.packet is None or not 0 <= now-self.packet.received <= .25 or self.packet.mode != 0:
                raise ValueError('Wait for fresh ESP32 STOP telemetry')
            if op == 'auto_reset':
                if self.stopped_at is None or now-self.stopped_at < 1.:
                    raise ValueError('Keep the rover stopped for one second before resetting the map')
                self.goal = None
                self.work_points.clear()
                self.selected_work_point = None
                self.revision = self.worker.command(reset=True)
                self.origin_reference_valid=True
                self.map_reset_pending=True
                self.auto_error = ''
                return
            snapshot = self.worker.get()
            now = max(now, time.monotonic())
            if self.map_reset_pending:
                if snapshot.get('revision')!=self.revision:
                    raise ValueError('Wait for the map reset to finish')
                self.map_reset_pending=False
            if data.get('map_id') != snapshot.get('map_id'):
                raise ValueError('Map changed; select destination again')
            if op in ('auto_save_point', 'auto_select_point'):
                kind = data.get('kind')
                if kind not in ('pickup', 'drop'):
                    raise ValueError('Choose excavation or drop point')
                if op == 'auto_save_point':
                    if self.goal is None:
                        raise ValueError('Select a destination on the map first')
                    self.work_points[kind] = tuple(self.goal)
                    self.selected_work_point = kind
                    self.auto_error = 'Excavation point saved' if kind == 'pickup' else 'Drop point saved'
                    return
                if kind not in self.work_points:
                    raise ValueError('Save this work point first')
                self.goal = self.work_points[kind]
                grid = snapshot['map']
                cx = math.floor((self.goal[0]-grid['origin'])/grid['resolution'])
                cy = math.floor((self.goal[1]-grid['origin'])/grid['resolution'])
                if (not 0 <= cx < grid['n'] or not 0 <= cy < grid['n']
                        or grid['cells'][cy*grid['n']+cx] == 2):
                    self.goal = None
                    raise ValueError('Work point is blocked or outside the map')
                self.selected_work_point = kind
                self.revision = self.worker.command(goal=self.goal)
                self.auto_error = ''
                return
            if op == 'auto_goal':
                x, y = data.get('x'), data.get('y')
                if any(type(v) not in (int, float) or not math.isfinite(v) for v in (x, y)):
                    raise ValueError('Destination needs finite coordinates in metres')
                if data.get('frame') == 'relative':
                    if self._fresh(snapshot,now) and self.origin_reference_valid:
                        px,py,yaw=snapshot['pose']
                    elif not snapshot.get('localized',snapshot.get('ready',False)) and self.origin_reference_valid:
                        px,py,yaw=0.,0.,0.
                    else:
                        raise ValueError('Current position is unverified; reset the map while stopped or select a map-coordinate destination')
                    x, y = px+math.cos(yaw)*x-math.sin(yaw)*y, py+math.sin(yaw)*x+math.cos(yaw)*y
                elif data.get('frame') != 'map':
                    raise ValueError('Invalid destination coordinate frame')
                grid = snapshot['map']
                cx = math.floor((x-grid['origin'])/grid['resolution'])
                cy = math.floor((y-grid['origin'])/grid['resolution'])
                if not (0 <= cx < grid['n'] and 0 <= cy < grid['n']):
                    raise ValueError('Destination is outside the displayed map bounds')
                if grid['cells'][cy*grid['n']+cx]==2:
                    raise ValueError('Destination is inside a mapped obstacle')
                self.goal = (x, y)
                self.selected_work_point = None
                self.revision = self.worker.command(goal=self.goal)
                self.auto_error = ''
                return
            if not self.origin_reference_valid:
                raise ValueError('Map origin is unverified; reset the map while stopped before starting')
            if not self._fresh(snapshot,now):
                raise ValueError(snapshot.get('error') or 'Destination saved; waiting for reliable LiDAR localization')
            if not self.cfg['hardware_confirmed']:
                raise ValueError('Verify physical settings and set hardware_confirmed in the Pi configuration')
            if self.goal is None or snapshot.get('revision') != self.revision:
                raise ValueError('Select a destination and wait for planning to acknowledge it')
            if self.packet.fault & ~2:
                raise ValueError('ESP32 fault prevents navigation')
            from lidar_navigation import UsbDrive
            recipe=data.get('excavation_recipe')
            # Departure from pickup is planned against the selected drop point.
            # Never force a fixed reverse distance or a full-circle turn here;
            # the normal LiDAR planner chooses forward, reverse, or a pivot.
            self.rotate_after_pickup=False
            drop_recipe=None
            if recipe is not None:
                rotate=recipe.get('rotate_after_pickup',False)
                if type(rotate) is not bool:raise ValueError('Adaptive departure setting must be enabled or disabled')
                from excavation_cycle import validate_recipe,validate_drop_recipe
                validate_recipe(recipe)
                drop_recipe=validate_drop_recipe(recipe)
                recipe=validate_recipe(recipe)
                if self.selected_work_point!='pickup' or 'drop' not in self.work_points:
                    raise ValueError('Save excavation and drop points, then select excavation before starting this mission')
                if not self.packet.implements_enabled:
                    raise ValueError('Excavator controller unavailable')
            self.excavation_recipe=recipe
            self.drop_recipe=drop_recipe
            self.cycle_kind=None
            self.excavation_cycle=None
            self.drive = UsbDrive()
            self.active, self.owner, self.last_input = True, session, now
            self.revision = self.worker.command(goal=self.goal, running=True)
            self.auto_error = ''
            self.hold_since = None
            self.hold_reason = ''
            self.route_wait_since=None
            self.route_wait_reason=''

    def want_lidar_view(self):
        """The page asks again with every camera picture while telerobotic control is shown."""
        self.view_wanted_at = time.monotonic()

    def _update_view(self, now):
        if self.view is not None:
            if now-self.view_wanted_at > 3. or self.view.error:
                self.view_failed_at = now if self.view.error else -math.inf
                self._release_view()
            return
        calibrating = self.calibration and (not self.calibration.done.is_set()
                                            or self.calibration.thread and self.calibration.thread.is_alive())
        if (now-self.view_wanted_at > 1. or now-self.view_failed_at < 4. or self.worker or self.camera_nav
                or self.camera_active or calibrating or self.rescan or self.closing and self.closing.is_alive()):
            return
        from config import load_config
        from lidar import Lidar
        self.view_failed_at = now   # wait before the next try if opening raises
        self.view_cfg = dict(load_config(self.config_path), **self.ports)
        self.view = Lidar(self.view_cfg)

    def _release_view(self):
        view, self.view = self.view, None
        def close():
            view.close()
            view.thread.join(timeout=5.)
        self.closing = threading.Thread(target=close, daemon=True)
        self.closing.start()

    def _sensor_status(self, pkt, now):
        """Never raises: a display problem must not stop or endanger the rover."""
        try:
            self._update_view(now)
            cfg, scan, source = self.cfg, None, None
            nav, calibration = self.camera_nav, self.calibration
            try:
                if nav:
                    source, scan = 'mission', nav.lidar.get()
                elif self.worker:
                    shown = self.worker.get()
                    source = 'map'
                    if shown.get('latest_scan_received') is not None:
                        scan = SimpleNamespace(received=shown['latest_scan_received'], points=shown.get('scan_preview', ()))
                elif calibration and not calibration.done.is_set() and calibration.lidar:
                    source, cfg, scan = 'calibration', calibration.cfg, calibration.lidar.get()
                elif self.view:
                    source, cfg, scan = 'view', self.view_cfg, self.view.get()
                elif now-self.view_wanted_at < 3. and now-self.view_failed_at < 6.:
                    source = 'lost'
            except RuntimeError:
                source = 'lost'
            sign = (cfg or {}).get('assumed_samples', {}).get('imu_yaw_sign', 1)
            result = self.sensors.read(pkt, max(now, time.monotonic()), cfg=cfg, source=source, yaw_sign=sign,
                                       scan_stamp=scan.received if scan else None, points=scan.points if scan else None)
            result['lidar_busy'] = bool(self.view or self.closing and self.closing.is_alive())
            return result
        except Exception as exc:
            return {'error': str(exc)}

    def tick(self, link, pkt, now):
        with self.lock:
            status = self._tick(link, pkt, now)
            status['sensors'] = self._sensor_status(pkt, now)
            return status

    def _tick(self, link, pkt, now):
        with self.lock:
            from protocol import delta32
            self.packet = pkt
            if pkt and pkt.mode == 0 and (self.last_packet is None or self.last_packet.mode == 0):
                if self.stopped_at is None:
                    self.stopped_at = now
            else:
                self.stopped_at = None
            restarted = pkt and self.last_packet and delta32(pkt.ms, self.last_packet.ms) < 0
            self.last_packet = pkt
            snapshot = self.worker.get() if self.worker else {}
            if restarted and (snapshot.get('localized') or snapshot.get('map_kept')):
                # The LiDAR measures position without the ESP32, so its map is still right.
                self.halt('ESP32 restarted; rover stopped. The map and saved points are kept')
                restarted = False
            if restarted and self.worker:
                self.halt('ESP32 restarted; reset the map from a stationary position')
                self.revision = self.worker.command(reset=True)
                self.goal = None
                snapshot = self.worker.get()
            if snapshot.get('ready') and not self.active and self.auto_error.startswith('LiDAR tracking gap'):
                self.auto_error='LiDAR positioning recovered. Mission stopped; start again explicitly.'
            if self.worker and callable(getattr(self.worker,'set_stationary',None)):
                verified=(pkt is not None and pkt.mode==0 and 0<=now-pkt.received<=.25
                          and self.stopped_at is not None and now-self.stopped_at>=1.
                          and not self.active and not self.keyboard.armed)
                self.worker.set_stationary(verified)
            if self.worker and pkt and pkt.mode!=0 and not snapshot.get('localized',snapshot.get('ready',False)):
                self.origin_reference_valid=False
            if restarted:
                self.origin_reference_valid=bool(pkt and pkt.mode==0)
                self.map_reset_pending=True
            # The worker may publish after the caller sampled the loop start time.
            now = max(now, time.monotonic())
            if self.camera_active:
                try:
                    forgiving = callable(getattr(self.camera_mission, 'carry_on', None))
                    if pkt is None or not 0 <= now-pkt.received <= .5:
                        if not forgiving:
                            raise RuntimeError('ESP32 telemetry lost during the full mission')
                        self._wait_for_boards(now)
                        if self.camera_active:
                            return self._mission_status(snapshot, now, None, False)
                        raise RuntimeError('TIME_LIMIT_REACHED')
                    self.link, self.mission_packet = link, pkt
                    if self._operator_stop(pkt):
                        raise CannotGoOn('Stopped by the radio or the emergency stop')
                    if self.paused_at is not None:
                        # Both boards must first report STOP; then the mission arms them again.
                        if now-self.paused_at < self.REARM_AFTER_S or pkt.mode != 0:
                            link.request_mode(pkt, 0)
                            if now >= self.camera_mission.deadline:
                                self.halt('TIME_LIMIT_REACHED')
                                raise RuntimeError('TIME_LIMIT_REACHED')
                            return self._mission_status(snapshot, now, pkt, False)
                        self.paused_at = None
                    if pkt.fault & 4:
                        raise RuntimeError('ESP32 setup/calibration fault. Confirm the commissioned firmware.')
                    if (not callable(getattr(link, 'request_competition_mode', None)) or not getattr(link, 'previous', None)) \
                            and not self.cfg['lidar_odometry']:
                        raise RuntimeError('Both ESP32 roles are required for the full mission')
                    # With LiDAR motion the wheel board is enough on its own.
                    wheels, implements = getattr(link, 'previous', None) or (pkt, pkt)
                    if wheels.mode == 1 or implements.mode == 1:
                        raise RuntimeError('Radio MANUAL took control')
                    usb_drive = self.camera_speed is not None
                    if (wheels.fault | implements.fault) & 24 and (self.camera_drive_ready or not forgiving):
                        raise RuntimeError('ESP32 command timeout or encoder fault')
                    if wheels.wheel_output_pwm is None or not (usb_drive or implements.implements_enabled):
                        raise RuntimeError('Wheel PWM readback and role-2 implement control are required')
                    drive_ready = pkt.mode == 3 if usb_drive else wheels.mode == 2 and implements.mode == 3
                    if self.camera_drive_ready and (not drive_ready or pkt.fault):
                        raise RuntimeError('A controller left its authorized mode. Start again explicitly.')
                    mission = self.camera_mission
                    command = mission.tick(self.camera_nav, pkt, now,
                                           drive_ready=drive_ready and self.camera_drive_ready)
                    if self.mission_log:
                        self.mission_log.record(now, mission.state, self.camera_nav, pkt, command)
                    if mission.finished:
                        self.halt(mission.state)
                    elif time.monotonic() >= mission.deadline:
                        self.halt('TIME_LIMIT_REACHED')
                    elif mission.state == 'ARMING':
                        if drive_ready:
                            # Establish both firmware zero handshakes before any nonzero command.
                            if usb_drive:
                                link.send_keyboard(pkt)
                            else:
                                link.send_competition(pkt, 0., 0.)
                            self.camera_drive_ready = True
                        else:
                            if self.camera_arm_started is None:
                                self.camera_arm_started = now
                            if now-self.camera_arm_started > 1.5:
                                raise RuntimeError(f'{"USB" if usb_drive else "AUTO"} mode acknowledgement timed out. '
                                                   'Check radio permission and firmware.')
                            if usb_drive:
                                link.request_mode(pkt, 3)
                            else:
                                link.request_competition_mode(pkt)
                    elif self.camera_drive_ready:
                        if (any(command.wheels) or not self.cfg['lidar_odometry']) and (
                                time.monotonic() - self.camera_nav.scan.received > self.cfg['lidar_max_age_s'] + .25):
                            # Brake for a late scan; only a lasting loss ends the mission.
                            self.scan_late_since = self.scan_late_since or now
                            if now - self.scan_late_since > 2.5:
                                raise RuntimeError('LiDAR scan expired while computing the mission command')
                            command = replace(command, wheels=(0., 0.))
                        else:
                            self.scan_late_since = None
                        if self.cfg['open_space_mode'] and self.camera_nav.localization.locked:
                            from virtual_boundary import check_boundary
                            fence = (tuple(self.camera_nav.ekf.state[:3]), self.cfg, self.camera_nav.ekf.position_std)
                            try:
                                check_boundary(fence[0], *command.wheels, self.camera_nav.measured_motion, *fence[1:])
                                self.fence_since = None
                            except RuntimeError:
                                if not self.cfg['forward_only']:
                                    raise
                                # Without reverse the rover must arrive close to the edge and
                                # turn there. Brake now; give up only if already outside, or
                                # if braking for two seconds has not cleared the prediction.
                                if not forgiving:
                                    check_boundary(fence[0], 0., 0., (0., 0.), *fence[1:])
                                if self.fence_since is None:
                                    self.fence_since = now
                                if now - self.fence_since > 2.:
                                    if not forgiving:
                                        raise
                                    self.fence_since = None
                                    mission._make_room('too close to the course edge')
                                command = replace(command, wheels=(0., 0.))
                        if usb_drive:
                            # K frames use the operator-verified forward/steering polarity
                            # and need neither a radio nor calibrated firmware AUTO.
                            from wheel_speed import WheelsStuck
                            try:
                                power = self.camera_speed.step(command.wheels, self.camera_nav.measured_motion, now)
                            except WheelsStuck:
                                retry = getattr(mission, 'wheels_stuck', None)
                                if retry is None or not (retry(now, self.camera_nav) if forgiving else retry(now)):
                                    raise CannotGoOn('The wheels do not turn even at full power. '
                                                       'Check the motor battery, drivers and wheels')
                                self.camera_speed.reset()
                                power = 0, 0
                            link.send_keyboard(pkt, *self._forward(power),
                                command.boom, command.bucket, command.implements)
                        else:
                            link.send_competition(pkt, *command.wheels, boom=command.boom,
                                                  bucket=command.bucket, implements=command.implements)
                    else:
                        link.request_mode(pkt, 0)
                    if self.camera_active:
                        return self._mission_status(snapshot, now, pkt, drive_ready)
                except Exception as exc:
                    if (self.camera_active and not isinstance(exc, CannotGoOn) and not self._operator_stop(pkt)
                            and self.suspend(exc, now)):
                        try:
                            if link is not None and pkt is not None:
                                link.request_mode(pkt, 0)
                        except (OSError, RuntimeError):
                            pass        # the board stops by itself; the main loop opens the port again
                        return self._mission_status(snapshot, now, pkt, False)
                    self.halt(str(exc))
            if self.camera_stop_requested:
                # Wait for telemetry newer than the STOP command from each board.
                stopped = False
                if link is not None and pkt is not None and self.stop_sent_at is not None:
                    packets = getattr(link, 'previous', None) or (pkt,)
                    stopped = all(0 <= now-p.received <= .25 and p.received > self.stop_sent_at
                                  and p.mode == 0 and not p.implements_armed
                                  and not any(p.wheel_output_pwm or ())
                                  and not (p.boom_output_pwm or p.bucket_output_pwm) for p in packets)
                if stopped:
                    self.camera_stop_requested = False
                    self.stop_confirmed_at = now
                    self.keyboard.startup_pending = False
                else:
                    if link is not None:
                        if self.stop_sent_at is None:
                            self.stop_sent_at = now
                        try:
                            if callable(getattr(link, 'stop_all', None)):
                                link.stop_all()
                            elif pkt is not None:
                                link.request_mode(pkt, 0)
                        except (OSError, RuntimeError):
                            pass  # Firmware watchdogs remain the fallback.
                    self._release_mission()
                    return {'state': 'STOPPING', 'armed': False, 'ready': False,
                            'mode_name': ('STOP', 'MANUAL', 'AUTO', 'KEYBOARD')[pkt.mode] if pkt else 'UNKNOWN',
                            'telemetry_fresh': pkt is not None and 0 <= now-pkt.received <= .25,
                            'autonomy': dict(snapshot, active=False, notice=self.auto_error),
                            'camera_navigation': self._camera_status(now)}
            if self.active:
                try:
                    aux=None
                    if now-self.last_input > .75:
                        raise RuntimeError('Browser heartbeat lost; restart navigation explicitly')
                    if snapshot.get('state') == 'FAULT':
                        raise RuntimeError(snapshot.get('error', 'LiDAR tracking failed'))
                    # Await the worker acknowledging this start, with no nonzero output.
                    pwm = (0, 0)
                    planning=(snapshot.get('revision')!=self.revision or snapshot.get('state')=='PLANNING')
                    if planning:
                        if self.pending_revision!=self.revision:
                            self.pending_revision=self.revision
                            self.worker_wait_since=now
                        self.hold_reason='Waiting for navigation worker to finish this request'
                        if now-self.worker_wait_since>2.:
                            raise RuntimeError(f'Navigation worker did not acknowledge request {self.revision} within 2 seconds')
                    else:
                        if self.pending_revision is not None:
                            self.hold_reason=''
                        self.pending_revision=None
                        self.worker_wait_since=None
                    if not planning:
                        if not self._fresh(snapshot, now):
                            self.hold_reason = (snapshot.get('error') if snapshot.get('state')!='WAIT_ROUTE' else '') or 'Waiting for a fresh LiDAR pose'
                            if self.hold_since is None:
                                self.hold_since = now
                            if now-self.hold_since > self.cfg['navigation_hold_timeout_s']:
                                age = now-snapshot.get('scan_received', now)
                                raise RuntimeError(f'{self.hold_reason}; stopped after recovery timeout '
                                                   f'(last trusted scan {age:.2f}s old)')
                            # Never reuse an expired nonzero command. Keep validating
                            # mode/epoch/USB via UsbDrive while holding zero output.
                            pwm = (0, 0)
                        elif self.post_pickup_spin:
                            if snapshot.get('rotation_complete'):
                                self.post_pickup_spin=False
                                self.goal=self.work_points['drop']
                                self.selected_work_point='drop'
                                self.revision=self.worker.command(goal=self.goal,running=True)
                                self.auto_error='Full rotation completed; navigating to drop point'
                            else:pwm=snapshot['pwm']
                        elif self.excavation_cycle is not None:
                            aux,done=self.excavation_cycle.tick(pkt,now)
                            if done:
                                if self.cycle_kind=='drop':
                                    self.halt('Mission complete: bucket opened at drop point; rover stopped and disarmed')
                                else:
                                    self.excavation_cycle=None
                                    self.cycle_kind=None
                                    self.excavation_recipe=None
                                    # Start route planning immediately from the
                                    # measured pickup pose. The planner adapts
                                    # steering and direction to the drop point;
                                    # it can continue forward when the drop is
                                    # ahead and reverse/pivot only when useful
                                    # and LiDAR clearance permits.
                                    self.goal=self.work_points['drop']
                                    self.selected_work_point='drop'
                                    self.revision=self.worker.command(goal=self.goal,running=True)
                                    self.auto_error='Excavation finished; adaptively planning route to drop point'
                                aux=None
                        elif snapshot.get('complete') and self.selected_work_point=='drop' and self.drop_recipe is not None:
                            from excavation_cycle import ExcavationCycle
                            self.excavation_cycle=ExcavationCycle(self.drop_recipe)
                            self.cycle_kind='drop'
                            self.revision=self.worker.command(goal=self.goal,running=False)
                            aux=(0,0)
                        elif snapshot.get('complete') and self.excavation_recipe is not None:
                            from excavation_cycle import ExcavationCycle
                            self.excavation_cycle=ExcavationCycle(self.excavation_recipe)
                            self.cycle_kind='pickup'
                            self.revision=self.worker.command(goal=self.goal,running=False)
                            aux=(0,0)
                        elif snapshot.get('complete'):
                            self.halt('Destination reached')
                            if self.selected_work_point:
                                label = 'Excavation' if self.selected_work_point == 'pickup' else 'Drop'
                                self.auto_error = f'{label} point reached. Rover stopped. Use Keyboard controls for boom and bucket.'
                        elif snapshot.get('state')=='WAIT_ROUTE':
                            self.hold_since=None
                            self.hold_reason=''
                            self.route_wait_reason=snapshot.get('error') or 'Waiting for an observed route'
                            if self.route_wait_since is None:self.route_wait_since=now
                            if now-self.route_wait_since>self.cfg['navigation_route_wait_timeout_s']:
                                reason=snapshot.get('route_reason','NO_OBSERVED_ROUTE')
                                raise RuntimeError(f'No observed route after {self.cfg["navigation_route_wait_timeout_s"]:g}s '
                                                   f'({reason}). Destination retained; select a clear route or reset the map.')
                            pwm=(0,0)
                        else:
                            self.hold_since = None
                            self.hold_reason = ''
                            self.route_wait_since=None
                            self.route_wait_reason=''
                            pwm = snapshot['pwm']
                    if self.active:
                        pwm = self._forward(pwm)
                        if aux is None:self.drive.tick(link, pkt, now, pwm)
                        else:self.drive.tick(link, pkt, now, pwm, aux=aux)
                except (RuntimeError, ValueError) as exc:
                    self.halt(str(exc))
            if self.active:
                # Keyboard tick would send a STOP. Only navigation writes in this branch.
                self.keyboard.packet = pkt
                status = {'state': 'WAIT_PLANNER' if self.pending_revision is not None else 'NAVIGATION_HOLD' if self.hold_since is not None else 'WAIT_ROUTE' if self.route_wait_since is not None else 'AUTONOMOUS',
                          'armed': False, 'ready': False,
                          'mode_name': ('STOP', 'MANUAL', 'AUTO', 'KEYBOARD')[pkt.mode],
                          'telemetry_fresh': True, 'error': '', 'wheel_pwm': list(pwm) if self.drive.ready_at is not None and now >= self.drive.ready_at else [0, 0]}
            else:
                calibration = self.calibration
                self.keyboard.pilot = (calibration.drive if calibration and not calibration.done.is_set() else None)
                status = self.keyboard.tick(link, pkt, now)
                if self.calibration and pkt is not None and status.get('telemetry_fresh'):
                    self.calibration.telemetry(pkt, status['wheel_pwm'], now)
            status['autonomy'] = dict(snapshot, active=self.active, selected_goal=self.goal,
                                      notice=self.auto_error, navigation_hold=self.hold_since is not None or self.route_wait_since is not None,
                                      hold_reason=self.hold_reason or self.route_wait_reason,
                                      waiting_for_route=self.route_wait_since is not None and self.hold_since is None,
                                      route_wait_s=now-self.route_wait_since if self.route_wait_since is not None else 0.,
                                      origin_reference_valid=self.origin_reference_valid,
                                      can_set_relative=self.origin_reference_valid and (self._fresh(snapshot,now)
                                          or not snapshot.get('localized',snapshot.get('ready',False))) if self.cfg else False,
                                      maximum_age_s=self.cfg['lidar_max_age_s'] if self.cfg else None,
                                      selection_pending=snapshot.get('revision') != self.revision,
                                      configured=self.config_path.exists(),
                                      hardware_confirmed=bool(self.cfg and self.cfg['hardware_confirmed']))
            status['autonomy']['work_points'] = dict(self.work_points)
            status['autonomy']['selected_work_point'] = self.selected_work_point
            status['autonomy']['excavation_phase'] = self.excavation_cycle.state if self.excavation_cycle else None
            status['autonomy']['actuator_station'] = self.cycle_kind
            status['autonomy']['planning_wait'] = self.pending_revision is not None
            status['autonomy']['post_pickup_spin'] = self.post_pickup_spin
            if snapshot.get('latest_scan_received') is not None:
                status['autonomy']['scan_age_s'] = max(0., now-snapshot['latest_scan_received'])
            if snapshot.get('scan_received') is not None:
                status['autonomy']['trusted_scan_age_s'] = max(0., now-snapshot['scan_received'])
            if snapshot.get('computed') is not None:
                status['autonomy']['result_age_s'] = max(0., now-snapshot['computed'])
            if self.goal is None:
                goal_status='NONE'
            elif not self.origin_reference_valid:
                goal_status='WAIT_ORIGIN'
            elif not self._fresh(snapshot,now):
                goal_status='WAIT_LOCALIZATION'
            elif snapshot.get('revision')!=self.revision:
                goal_status='PLANNING'
            else:
                goal_status='READY' if snapshot.get('reachable') else 'WAIT_ROUTE'
            status['autonomy']['goal_status']=goal_status
            status['camera_navigation'] = self._camera_status(now)
            return status

    def _start_calibration(self, data):
        if self.active or self.keyboard.armed or self.camera_active or self.camera_stop_requested:
            raise ValueError('Disarm and stop the current mission before calibrating the camera')
        if self.calibration and not self.calibration.done.is_set():
            raise ValueError('Calibration is already running')
        old = self.calibration.thread if self.calibration else None
        if (old and old.is_alive()) or (self.closing and self.closing.is_alive()):
            raise ValueError('The LiDAR is still shutting down. Try again in a few seconds.')
        from config import load_config
        if data.get('drive') is True and not (load_config(self.config_path)['lidar_odometry'] and (
                self.keyboard.keyboard_reverse or not self.keyboard.forward_only)):
            raise ValueError('Driving by itself needs LiDAR position tracking and working reverse')
        from camera_autocal import AutoCalibration
        from competition_arena import apply_tag_survey
        cfg = apply_tag_survey(dict(load_config(self.config_path), **self.ports), data.get('arena_survey'))
        camera = self._open_preview()
        if camera is None:
            raise ValueError(f'The webcam did not open: {self.preview_error or "camera is not set to USB"}')
        if self.worker:
            # The LiDAR map has no stop button, and both need the same LiDAR.
            self.worker.close()
            self.worker = None
            self.goal = None
        lidar = None
        if cfg['lidar_odometry']:
            from lidar import Lidar
            lidar = Lidar(cfg)
        self.calibration = AutoCalibration(cfg, self.config_path, camera, lidar=lidar)
        self.kept_stops = None
        if data.get('drive') is True:
            from tag_search import CalibrationDrive
            self.calibration.drive = CalibrationDrive(self.calibration, cfg)
            motion = self.calibration.motion
            motion.pushed, motion.anchored = False, True    # it moves only when the motors have power
            motion.restart()

    def _one_picture(self, data):
        """Camera setup from a still view of a tag and tape measurements. Nothing moves."""
        if self.active or self.keyboard.armed or self.camera_active or self.camera_stop_requested or self.camera_nav:
            raise ValueError('Stop and disarm first')
        from apriltag_localizer import AprilTagDecoder
        from camera_autocal import save_result
        from competition_arena import apply_tag_survey
        from config import load_config
        from one_picture import FRAMES, solve
        cfg = apply_tag_survey(dict(load_config(self.config_path), **self.ports), data.get('arena_survey'))
        if not cfg['lidar_odometry']:
            raise ValueError('The one-picture setup needs LiDAR position tracking')
        camera = self._open_preview()
        if camera is None:
            raise ValueError(f'The webcam did not open: {self.preview_error or "camera is not set to USB"}')
        tags = {tag['id']: tag for tag in cfg['assumed_samples']['tag_map']}
        decoder, seen, last, end = AprilTagDecoder(tags), [], None, time.monotonic() + 3.
        while len(seen) < FRAMES and time.monotonic() < end:
            frame = camera.get()
            if frame is None or frame[0] == last:
                time.sleep(.01)
                continue
            last = frame[0]
            found = decoder.detect(frame[1])
            if len(found) > 1:
                raise ValueError('Both tags are in the picture. Leave only the one straight ahead of the camera')
            seen += found.items()
        if len(seen) < FRAMES or len({tag_id for tag_id, _ in seen}) != 1:
            raise ValueError('No steady view of a tag. Put one straight in front of the camera, 1 to 1.5 m away')
        result = solve([corner for _, corner in seen], cfg['assumed_samples']['tag_size_m'],
                       data.get('tag_height_m') if type(data.get('tag_height_m')) in (int, float) else tags[seen[0][0]]['z_m'],
                       self._from_turning_centre(data.get('measured') or {}, cfg))
        if self.calibration and not self.calibration.done.is_set():
            self.calibration.close()
        self.calibration = None
        save_result(self.config_path, cfg, result)
        self.camera_setup = self._camera_setup()

    @staticmethod
    def _from_turning_centre(measured, cfg):
        """The tape starts at the LiDAR; the rover is steered by its turning centre."""
        x = measured.get('x_m')
        return dict(measured, x_m=x + cfg['lidar_x_m']) if type(x) in (int, float) else measured

    def _calibration_status(self, now):
        if self.calibration is None or self.calibration.done.is_set() and not self.calibration.result:
            if self.kept_stops is None:
                from camera_autocal import StopLog
                self.kept_stops = StopLog(self.config_path).count()
        if self.calibration is None:
            return {'active': False, 'kept': self.kept_stops} if self.kept_stops else None
        result = dict(self.calibration.status(now), kept=self.kept_stops or 0)
        if result['result'] and not self.calibration.applied:
            self.calibration.applied = True
            self.camera_setup = self._camera_setup()
        return result

    def _release_mission(self):
        """Shut mission devices down off the control loop; keep the video running.

        Stopping the LiDAR takes over a second, longer than the ESP32 watchdog.
        """
        nav, self.camera_nav = self.camera_nav, None
        if nav is None:
            return
        if hasattr(nav, 'save_map'):
            nav.save_map()
            self.map_notice = nav.map_message
            self.arena_map = self._arena_map(nav)
        if self.preview_camera is None and hasattr(nav, 'detach_camera'):
            self.preview_camera = nav.detach_camera()
            self.preview_tags = (0., [])
        def close():
            nav.close()
            thread = getattr(getattr(nav, 'lidar', None), 'thread', None)
            if thread:
                thread.join(timeout=5.)
        self.closing = threading.Thread(target=close, daemon=True)
        self.closing.start()

    def _pose_rulebook(self, nav):
        if not (nav and nav.localization.locked):
            return None
        x, y, yaw = (float(v) for v in nav.ekf.state[:3])
        return [x, self.cfg['arena_height_m'] - y, -yaw]

    @staticmethod
    def _arena_map(nav):
        """What the LiDAR has seen, in the drawing's X right, Y down metres."""
        import numpy as np
        mapper, height = nav.navigator.mapper, nav.cfg['arena_height_m']
        if mapper.arena_cells is None:
            return None
        seen = mapper.grid.occupied & mapper.arena_cells
        if mapper.keepout is not None:
            seen &= ~mapper.keepout[1]
        flip = lambda points: [[round(float(x), 2), round(height - float(y), 2)] for x, y in points]
        return {'obstacles': flip(mapper.grid.world((x, y)) for y, x in np.argwhere(seen)[:600]),
                'holes': flip(mapper.holes), 'piles': flip(mapper.piles), 'path': flip(nav.navigator.path)}

    def _mission_status(self, snapshot, now, pkt, drive_ready):
        usb_drive = self.camera_speed is not None
        return {'state': self.camera_mission.state, 'armed': False, 'ready': True, 'error': '',
                'mode_name': ('KEYBOARD' if usb_drive else 'AUTO') if drive_ready else 'STOP',
                'telemetry_fresh': pkt is not None,
                'autonomy': dict(snapshot, active=False, notice=''),
                'camera_navigation': self._camera_status(now)}

    def _camera_status(self, now):
        calibration = self._calibration_status(now)
        nav, mission = self.camera_nav, self.camera_mission
        camera = nav.camera if nav else self.preview_camera
        preview_stamp, preview_ids = self.preview_tags
        visible_ids = (nav.visible_tag_ids(now) if nav else
                       preview_ids if camera and 0 <= now-preview_stamp <= .75 else [])
        return {'active': self.camera_active,
                'state': mission.state if self.camera_active else self.camera_notice or 'STOPPED',
                'rounds': mission.rounds if mission else 0,
                'trouble': getattr(mission, 'trouble', '') if self.camera_active else '',
                'round_limit': mission.round_limit if mission else None,
                'route_progress': mission.route_progress if mission and hasattr(mission, 'route_progress') else None,
                'stop_pending': self.camera_stop_requested,
                'stop_confirmed_at': self.stop_confirmed_at,
                'remaining_s': max(0., mission.deadline-now) if self.camera_active else None,
                'goal': mission.goal if mission else None,
                'pose': tuple(nav.ekf.state[:3]) if nav and nav.localization.locked else None,
                'pose_std_m': nav.ekf.position_std if nav and nav.localization.locked else None,
                'map_saved': self.map_path.exists(),
                'map_notice': nav.map_message if nav and hasattr(nav, 'map_message') else self.map_notice,
                'arena_map': self._arena_map(nav) if nav and hasattr(nav, 'map_message') else self.arena_map,
                'pose_rulebook': self._pose_rulebook(nav),
                'tag_locked': bool(nav and nav.localization.locked),
                'visible_tag_ids': visible_ids,
                'preview_error': camera.error if camera else self.preview_error,
                'calibration': calibration,
                'setup': self.camera_setup}

    def disarm(self, reason):
        with self.lock:
            self.halt(reason)
            self.keyboard.disarm(reason)

    def _open_preview(self):
        if self.preview_camera is None:
            try:
                from config import load_config
                cfg=dict(load_config(self.config_path), **self.ports)
                if cfg.get('camera')!='usb':return None
                from camera_capture import NewestCamera
                self.preview_camera=NewestCamera(device=cfg['camera_device'],width=640,height=480,
                                                 fps=15,autofocus=True,require_calibration=False)
                self.preview_error=''
            except Exception as exc:
                self.preview_error=str(exc)
                return None
            self.preview_tags = (0., [])
        return self.preview_camera

    def camera_image(self):
        with self.lock:
            if self.camera_nav:
                return self.camera_nav.jpeg()
            if self._open_preview() is None:
                return None
            preview = self.preview_camera
            image = preview.get_jpeg()
            frame = preview.get()
            tag_ids = self.camera_setup.get('tag_ids', ())
            prior_stamp = self.preview_tags[0]
        if frame is not None and 0 <= time.monotonic()-frame[0] <= 1.0 and tag_ids:
            # Preview identification has no access to steering or pose state.
            # Run OpenCV outside the control loop lock.
            from apriltag_localizer import AprilTagDecoder
            import cv2
            try:
                detections = AprilTagDecoder(tag_ids).detect(frame[1])
                ids = sorted(detections)
                annotated=frame[1].copy()
                if detections:
                    for tag_id,corner in detections.items():
                        points=corner.reshape(4,2).astype('int32')
                        centre=tuple(int(v) for v in points.mean(axis=0))
                        cv2.polylines(annotated,[points],True,(60,255,80),3,cv2.LINE_AA)
                        cv2.putText(annotated,f'AprilTag {tag_id}',(centre[0]+6,centre[1]-8),
                                    cv2.FONT_HERSHEY_SIMPLEX,.65,(15,20,15),4,cv2.LINE_AA)
                        cv2.putText(annotated,f'AprilTag {tag_id}',(centre[0]+6,centre[1]-8),
                                    cv2.FONT_HERSHEY_SIMPLEX,.65,(60,255,80),2,cv2.LINE_AA)
                # Encode the same frame that was decoded. get_jpeg() may point
                # at the preceding capture, which made detections appear in the
                # status text while their boxes were missing from the video.
                ok,encoded=cv2.imencode('.jpg',annotated,[int(cv2.IMWRITE_JPEG_QUALITY),82])
                if ok:image=encoded.tobytes()
            except cv2.error:
                ids = []
            with self.lock:
                # Keep a recent positive detection through an occasional soft
                # frame miss. _camera_status expires it after 0.75 seconds.
                if self.preview_camera is preview and frame[0] > self.preview_tags[0] and ids:
                    self.preview_tags = frame[0], ids
        return image

    def close(self):
        if self.calibration:
            self.calibration.close()
        if self.view:
            self._release_view()
        if self.closing:
            self.closing.join(timeout=3.)
        if self.camera_nav:
            self.camera_nav.close()
            self.camera_nav=None
        if self.preview_camera:
            self.preview_camera.close()
            self.preview_camera=None
        if self.worker:
            self.worker.close()
