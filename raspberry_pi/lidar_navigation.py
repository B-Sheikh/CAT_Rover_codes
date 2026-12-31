"""LiDAR-only localization, waypoint planning and bounded USB PWM control.

Uses the commissioned keyboard wheel directions; encoder counts are ignored.
Scan registration tracks motion; a map of static landmarks, each kept where it was
first seen, removes the error that registration alone would accumulate.
"""
import math
from collections import deque
from dataclasses import replace

import numpy as np

from checkpoint_mapping import match_scan
from lidar import scan_usable
from navigation import Grid, collision_free, wrap
from wheel_speed import WheelSpeedPwm
from motion_control import SmoothFollower, forward_wheels, remaining_path, observed_path_clear, soften_path
from protocol import delta32
from static_map import StaticMap, to_world


# Coasting it may have done since: metres ahead, radians turned.
SEARCH = [(.08, 0.), (.16, 0.), (.08, .12), (.08, -.12), (0., .12), (0., -.12), (.16, .2), (.16, -.2), (.02, .3), (.02, -.3)]
# Share of a revolution that must lie on known landmarks: below STRONG other headings are
# tried as well, below WEAK the map is not used for this revolution.
STRONG, WEAK = .85, .5
# How far (m, rad) a revolution may lie from the prediction. Between parallel walls little
# fixes the position along them: a parked rover must not creep there scan by scan.
MOVING, PARKED = (.05, .05), (.012, .02)
# With the gyro the heading of one revolution to the next is known this well (rad); it follows
# the landmarks only slowly, so new surfaces are not placed with the error of a single match.
GYRO_RAD, GYRO_OFF_RAD = .004, .06
# Places to look after losing track: metres it rolled ahead, radians it turned.
ROLLED_ON = [(ahead, turn) for ahead in (.1, .2, .3, 0., -.1) for turn in (0., .15, -.15, .3, -.3)]


def smooth(earlier, newest):
    """Scan noise flips the measured direction; real motion keeps it."""
    return (earlier + newest) / 2 if earlier * newest < 0 else newest


class ScanTrackingError(RuntimeError):
    """A scan cannot establish a trusted pose; retain the last accepted reference."""


class TrackingGapError(RuntimeError):
    """Lost continuity; motion stays forbidden until stopped relocalization."""


# The real LiDAR gives 40 to 110 returns in a room (31 Dec 2026). Whether that is enough is
# decided by how well they fix the pose, not by their number.
THIN_SCAN = 24
# Position uncertainty (m) that still counts as fixed: with thin scans more, as long as nearly
# all returns agree. An open direction, as in a bare corridor, is far above both.
FIXED_M, FIXED_THIN_M = .02, .035
# A turn on the spot goes on this many revolutions without a match, longer with the gyro;
# driving, where an error would add up, only the last number.
BRIDGE, BRIDGE_GYRO, BRIDGE_DRIVE = 3, 15, 2


def register_scan(*args, least=60):
    try:
        return match_scan(*args, least)
    except RuntimeError as exc:
        raise ScanTrackingError(str(exc)) from exc


class LidarOdometry:
    def __init__(self, cfg):
        self.cfg = cfg
        self.pose = (0., 0., 0.)
        self.v = self.w = 0.
        self.anchored = False       # calibration only: hold the position harder while parked
        self.moving = True          # the motors had power within the last half second
        self.motions = ()           # measured by the last two revolutions
        self.previous = None
        self.reference_scan = None
        self.reference_pose = self.pose
        self.match = None
        self.recovery_samples=[]
        self.recovery_tries=0
        self.unfixed = 0.           # metres since the landmarks last fixed the position in every direction
        self.tries=0                # revolutions missed in a row
        self.recovery_stamp=None
        self.landmarks = StaticMap()
        self.gyro = None            # GyroHeading, when the excavator board has one
        self.gyro_turn = None       # what it measured since the last accepted scan
        self.blind = 0              # revolutions moved since the last real match
        self.on_the_spot = False    # the motors were only told to turn on the spot, or nothing
        self.still = deque(maxlen=8)    # returns of the last revolutions, parked
        self.resumed = False        # found again on its map: that map stays as it is

    def deskew(self, scan):
        """Refer every return to the revolution start, using the last measured motion."""
        if len(scan.return_times) != len(scan.points) or not (abs(self.v) > .02 or abs(self.w) > .02):
            return scan
        points = np.asarray(scan.points, float)
        dt = np.asarray(scan.return_times, float) - scan.received
        turn, travel = self.w * dt, self.v * dt
        co, si = np.cos(turn), np.sin(turn)
        x = travel * np.cos(turn / 2) + co * points[:, 0] - si * points[:, 1]
        y = travel * np.sin(turn / 2) + si * points[:, 0] + co * points[:, 1]
        return replace(scan, points=tuple(zip(x.tolist(), y.tolist())), return_times=())

    @property
    def at_rest(self):
        return not self.moving or self.on_the_spot

    def track_landmarks(self, scan, prediction, freedom=MOVING, strict=False):
        """Pose against where each static landmark was first seen, or None if unsure.

        Turning faster or slower than predicted can settle on a slightly turned pose that
        only part of the scan supports, and get worse every revolution. So when support is
        weak, start from a few other headings too and keep what most returns agree on."""
        best = self._landmark_fix(scan, prediction, freedom, strict)
        if freedom[1] <= GYRO_RAD:
            return best if best and best[1]['overlap'] >= WEAK else None
        if best is None or best[1]['overlap'] < STRONG:
            x, y, yaw = prediction
            for turn in (.07, -.07, .14, -.14):
                other = self._landmark_fix(scan, (x, y, wrap(yaw + turn)), freedom, strict)
                if other and (best is None or other[1]['overlap'] > best[1]['overlap'] + .05):
                    best = other
        return best if best and best[1]['overlap'] >= WEAK else None

    def _landmark_fix(self, scan, prediction, freedom, strict=False):
        spread = np.diag((freedom[0]**2, freedom[0]**2, freedom[1]**2))
        match = self.landmarks.match(scan.points, prediction, spread)
        if match is None:
            return None
        noise = match['noise']
        # A corridor or a lone object leaves a direction open: use scan registration.
        unsure = np.linalg.eigvalsh(noise[:2, :2])[-1]
        weak = unsure > FIXED_M**2 or noise[2, 2] > .015**2 and freedom[1] > GYRO_RAD
        # Standing or turning on the spot the rover cannot slip away along that direction: when
        # nearly every return agrees with the map, `step` below simply keeps the prediction there.
        # The motor commands decide that; a measured speed of zero may be the very error.
        if weak and (strict or match['inliers'] < 10 or match['inliers'] < .8 * match['known']
                     or not self.at_rest and (unsure > FIXED_THIN_M**2 or noise[2, 2] > .025**2)):
            return None
        offset = np.subtract(match['pose'], prediction)
        offset[2] = wrap(offset[2])
        step = spread @ np.linalg.inv(spread + noise) @ offset
        if math.hypot(*step[:2]) > .12 or abs(step[2]) > math.radians(8):
            return None
        return (tuple(float(a+b) for a, b in zip(prediction[:2], step)) + (wrap(float(prediction[2]+step[2])),),
                {'weak': bool(weak), 'rmse_m': match['rms_m'], 'overlap': match['inliers'] / len(self.landmarks._thin(scan.points)),
                 'translation_correction_m': float(math.hypot(*step[:2])), 'yaw_correction_rad': float(abs(step[2]))})

    def gather(self, scan):
        """Parked before the first motion: thin scans together show what one alone does not."""
        if self.previous is None and scan is not None and scan.points:
            self.landmarks.add(scan.points, self.pose, stamp=scan.received)

    def remember(self, scan, pose, tracked):
        # Never let a pose that disagrees with known landmarks redraw them.
        if tracked or not self.landmarks.overlaps(scan.points, pose):
            self.landmarks.add(scan.points, pose, stamp=scan.received)

    def _relocate(self, scan):
        """Find the stopped pose on the landmark map, near where tracking was lost.

        The map outlives any single scan, so somebody standing next to the rover does
        not matter. It may also have rolled on: a few more places are tried per scan."""
        if self.recovery_samples:
            guesses = [self.recovery_samples[-1][1]]
        else:
            x, y, yaw = self.pose
            co, si = math.cos(yaw), math.sin(yaw)
            places = [ROLLED_ON[(self.recovery_tries + i) % len(ROLLED_ON)] for i in range(3)]
            self.recovery_tries += 3
            guesses = [self.pose] + [(x + ahead*co, y + ahead*si, wrap(yaw + turn)) for ahead, turn in places]
        best = None
        for guess in guesses:
            found = self.track_landmarks(scan, guess, strict=True)
            if found and found[1]['overlap'] >= .7 and (best is None or found[1]['overlap'] > best[1]['overlap']):
                best = found
        if best is None:
            try:    # a map that is still too thin: compare with the last trusted scan
                pose, match = register_scan(self.previous, scan, self.pose, self.pose)
                if (match['rmse_m'] <= .025 and match['overlap'] >= .8 and math.dist(pose[:2], self.pose[:2]) <= .02
                        and abs(wrap(pose[2]-self.pose[2])) <= math.radians(1)):
                    best = pose, match
            except ScanTrackingError:
                pass
        return best

    def recover_stopped(self,scan,now):
        """Require three fresh, stable matches to the retained trusted reference.

        Caller must independently verify fresh STOP telemetry and no active
        command for one second. This never authorizes resuming an old mission.
        """
        if not scan_usable(scan,self.cfg,now) or self.previous is None:
            self.recovery_samples=[]
            return False
        if scan.received==self.recovery_stamp:return False
        self.recovery_stamp=scan.received
        found=self._relocate(scan)
        if found is None:
            self.recovery_samples=[]
            return False
        pose,match=found
        if self.recovery_samples:
            stamp,previous=self.recovery_samples[-1]
            if (not 0<scan.received-stamp<=self.cfg['lidar_tracking_max_gap_s']
                    or math.dist(pose[:2],previous[:2])>.03
                    or abs(wrap(pose[2]-previous[2]))>math.radians(1.5)):
                self.recovery_samples=[]
        self.recovery_samples.append((scan.received,pose))
        if len(self.recovery_samples)<3:return False
        self.resume_at(scan,pose,match)
        return True

    def resume_at(self,scan,pose,match=None):
        """Track on from here: the rover was found again, standing still."""
        self.pose=pose;self.match=match or self.match
        self.previous=self.reference_scan=scan
        self.reference_pose=pose
        self.v=self.w=self.speed=0.
        self.motions=()
        self.resumed=True
        self.tries=self.blind=0
        self.still.clear()
        self.recovery_samples=[]

    def track(self, scan, now, powered_at, *, forward_only=False, steady=False):
        """Match one revolution, also trying slower motion than last measured.

        `powered_at`: when the motors last had power. The rover can brake to a stop
        within a revolution. Assuming it still moves would put the starting guess too
        far away, and further off every time. `steady`: always use the mean speed of two
        revolutions; steadier, but too late for a caller that controls the wheels with it."""
        measured, self.gyro_turn = (self.v, self.w), None
        self.moving = now - powered_at <= .5
        if self.moving:
            self.still.clear()
        if not self.moving:
            # Braked for longer than it can coast. A wrong speed would distort this
            # scan, which gives the next wrong speed, and so on while parked.
            self.v = self.w = 0.
            if scan is not None:
                self.still.append(scan.points)
        # Straightening a scan with a wrong speed makes the next measured speed wrong the
        # other way, scan after scan, even at rest. Where the last two disagree about the
        # direction, use their mean. The wheel control still gets the newest value.
        elif len(self.motions) == 2 and self.motions[-1] == measured:
            self.v, self.w = ((a + b) / 2 if steady else smooth(a, b)
                              for a, b in zip(self.motions[0], measured))
        if forward_only:
            # The motors are never driven backwards: do not feed such a speed on either.
            self.v = max(0., self.v)
        motion = self.v, self.w
        failure = None
        guesses = [tuple(share * value for value in motion) for share in ((1., .4, 0.) if any(motion) else (1.,))]
        gap = scan.received - self.previous.received if scan is not None and self.previous is not None else 0.
        if self.tries and 0. < gap:
            # Two more places per revolution, to keep the control loop fed.
            guesses = [(0., 0.)] + [(ahead / gap, turn / gap) for ahead, turn in
                                    (SEARCH[(2 * self.tries + i) % len(SEARCH)] for i in (-2, -1))]
        # The gyro knows the turn; only after several misses doubt it and look at other headings.
        known = (self.gyro.turn(self.previous.received, scan.received)
                 if self.gyro is not None and 0. < gap and self.tries < 4 else None)
        self.gyro_turn = known
        if known is not None:
            motion = self.v, self.w = self.v, known / gap
            guesses = [(v, self.w) for v, _ in guesses]
        # Undo rover motion with the last measurement, whatever place is tried.
        # After the first miss the rover is braked, so there is nothing to undo.
        still = scan
        if scan is not None:
            still = replace(scan if self.tries else self.deskew(scan), return_times=())
        for self.v, self.w in guesses:
            try:
                result = self.update(still, now)
                self.tries = self.blind = 0
                return result
            except ScanTrackingError as exc:
                failure = failure or exc
                self.v, self.w = motion
        self.tries += 1
        if self.tries >= 3 and (not self.motions or self.landmarks.count < 60) and not self.resumed and now - powered_at > .5 and scan_usable(scan, self.cfg, now):
            # Still parked and nothing has matched it yet: one poor first scan must not be the reference.
            # Thin scans rarely match each other, but it stands still: put them all into one map,
            # and start that map again only if it does not fit after a long time (it was moved).
            kept = self.previous, self.reference_scan, self.landmarks
            self.previous = self.reference_scan = None
            if self.tries % 40 == 0:
                self.landmarks = StaticMap()
            self.landmarks.add(scan.points, self.pose, stamp=scan.received)
            self.v = self.w = 0.
            try:
                return self.update(scan, now)
            except ScanTrackingError:
                self.previous, self.reference_scan = kept[:2]
        if self._match_together(scan) or self.bridge(scan):
            return True
        raise failure

    def _match_together(self, scan):
        """Parked: the last revolutions together show what one thin scan does not."""
        if self.moving or self.previous is None or len(self.still) < 3:
            return False
        if not 0 < scan.received - self.previous.received <= self.cfg.get('lidar_tracking_max_gap_s', self.cfg['lidar_max_age_s']):
            return False
        together = replace(scan, points=tuple(p for points in self.still for p in points), return_times=())
        # After blind motion only a fix in every direction counts, or it could creep on for good.
        found = self.track_landmarks(together, self.pose, strict=self.blind > 0)
        if found is None:
            return False
        self.unfixed += math.dist(found[0][:2], self.pose[:2]) if found[1]['weak'] else -self.unfixed
        self.pose, self.match = found
        self.v = self.w = self.speed = 0.
        self.motions, self.previous = (), scan
        self.tries = self.blind = 0
        return True

    def bridge(self, scan):
        """Too little to match in this revolution: go on when the pose is known anyway.

        Standing still it does not change, unless the returns show another place. A turn on
        the spot continues as measured last, or as the gyro says, for a short while."""
        if self.previous is None or scan is None:
            return False
        dt = scan.received - self.previous.received
        if not 0 < dt <= self.cfg.get('lidar_tracking_max_gap_s', self.cfg['lidar_max_age_s']):
            return False
        x, y, yaw = self.pose
        if not self.moving:
            if self.blind or self.tries < 3 or not self._same_place(scan.points):
                return False
            self.v = self.w = self.speed = 0.
        else:
            known = self.gyro.turn(self.previous.received, scan.received) if self.gyro is not None and dt < 1. else None
            most = BRIDGE_DRIVE if not self.on_the_spot else BRIDGE if known is None else BRIDGE_GYRO
            if self.blind >= most or dt > .4:
                return False
            if known is not None:
                self.w = known / dt
            elif abs(self.w) < .05 and abs(self.v) < .05:
                return False
            middle = yaw + self.w * dt / 2
            self.pose = x + self.v*math.cos(middle)*dt, y + self.v*math.sin(middle)*dt, wrap(yaw + self.w*dt)
            self.unfixed += abs(self.v) * dt
            self.tries = 0
            self.blind += 1
        self.previous = scan
        return True

    def _same_place(self, points):
        known = self.landmarks.xy[:self.landmarks.count]
        if len(points) < 6:
            return False
        if len(known) < 12:
            return True             # nothing that could show otherwise
        world = to_world(np.asarray(points, float), self.pose)
        nearest = ((world[:, None] - known[None])**2).sum(axis=2).min(axis=1)
        return bool((nearest < .15**2).mean() >= .6)

    def update(self, scan, now):
        if not scan_usable(scan, self.cfg, now):
            raise RuntimeError('LiDAR stale or insufficient tracking returns')
        refreshed_reference=False
        if self.previous is not None:
            dt = scan.received - self.previous.received
            if dt == 0:
                return False
            if not 0 < dt <= self.cfg.get('lidar_tracking_max_gap_s', self.cfg['lidar_max_age_s']):
                raise TrackingGapError(f'LiDAR tracking gap ({dt:.2f}s since last accepted scan); stop for relocalization or reset at a known origin')
            old = self.pose
            # Seed only from measured scan motion, never wheel counts or commanded PWM.
            prediction = (old[0] + self.v * math.cos(old[2]) * dt,
                          old[1] + self.v * math.sin(old[2]) * dt,
                          wrap(old[2] + self.w * dt))
            # Keep a fixed scan reference while near the same location. Chaining
            # every noisy revolution into the next makes stationary error drift.
            freedom = PARKED if self.anchored and not self.moving else MOVING
            gyro = self.gyro_turn if dt < 1. else None
            if gyro is not None:
                freedom = freedom[0], GYRO_RAD if self.moving else GYRO_RAD / 4
            tracked = self.track_landmarks(scan, prediction, freedom)
            if tracked is not None:
                pose, match = tracked
            else:
                least = THIN_SCAN if self.at_rest else 60
                try:
                    pose, match = register_scan(self.reference_scan, scan, self.reference_pose, prediction, least=least)
                except ScanTrackingError:
                    if self.reference_scan is self.previous:raise
                    # A moved implement or changing view can invalidate an older
                    # keyframe while successive trusted scans still overlap. The
                    # same ICP acceptance and motion bounds apply to this fallback.
                    pose,match=register_scan(self.previous,scan,old,prediction,least=least)
                    refreshed_reference=True
            if gyro is not None and tracked is None:
                off = wrap(pose[2] - prediction[2])
                if abs(off) > GYRO_OFF_RAD:
                    raise ScanTrackingError('LiDAR and gyro disagree about the turn')
                pose = (*pose[:2], wrap(prediction[2] + .1 * off))
            distance = math.dist(pose[:2], old[:2])
            yaw = wrap(pose[2] - old[2])
            # Speed control overshoots a little; braking checks use the measured speed.
            if (distance > 1.2 * self.cfg['max_wheel_mps'] * dt + .015
                    or abs(yaw) > 1.2 * self.cfg['max_yaw_radps'] * dt + .025):
                # Wheels are held at zero while the next revolutions are tried; it
                # becomes a fault if none is accepted within the tracking gap.
                raise ScanTrackingError('LiDAR motion exceeds configured speed bounds')
            # Signed forward speed and full translation magnitude for braking checks.
            self.v = ((pose[0]-old[0])*math.cos(old[2])
                      + (pose[1]-old[1])*math.sin(old[2])) / dt
            self.speed = distance / dt
            self.w = yaw / dt
            self.motions = (*self.motions[-1:], (self.v, self.w)) if dt < .25 else ((self.v, self.w),)
            if self.gyro is not None:
                if gyro is None:
                    self.gyro.compare(self.previous.received, scan.received, yaw)
                    real = self.gyro.turn(self.previous.received, scan.received)
                    if real is not None and abs(wrap(real - yaw)) > .12:
                        self.gyro.disagrees()
                elif self.moving:
                    self.gyro.wrong = 0
            self.pose, self.match = pose, match
            self.unfixed = 0. if tracked is not None and not match['weak'] else self.unfixed + distance
            self.remember(scan, pose, tracked is not None)
        else:
            # Test observability before allowing the first nonzero command.
            try:
                _, self.match = register_scan(scan, scan, self.pose, self.pose, least=THIN_SCAN)
            except ScanTrackingError:
                known = self.track_landmarks(scan, self.pose, PARKED)     # from `gather`
                if known is not None:
                    self.match = known[1]
                elif self.moving or self.tries < 8 or self.landmarks.count < 12:
                    raise
                else:       # parked: this place is the origin, whatever a thin scan can prove
                    self.match = {'rmse_m': 0., 'overlap': 1., 'translation_correction_m': 0., 'yaw_correction_rad': 0.}
            self.speed = 0.
            self.remember(scan, self.pose, False)
        self.previous = scan
        if (self.reference_scan is None or refreshed_reference
                or math.dist(self.pose[:2], self.reference_pose[:2]) >= .10
                or abs(wrap(self.pose[2]-self.reference_pose[2])) >= math.radians(10)):
            self.reference_scan = scan
            self.reference_pose = self.pose
        return True


def wheel_pwm(left, right, cfg):
    """Feed-forward effort; safety speed must be an upper bound measured on rover."""
    return tuple(round(max(-1., min(1., v / cfg['max_wheel_mps']))
                       * cfg['lidar_drive_max_pwm']) for v in (left, right))


def minimum_pivot(left, right, cfg):
    """Apply the pivot effort floor before checking the actual swept request."""
    if abs(left+right)>1e-9 or abs(right-left)<1e-9:return left,right
    floor=cfg.get('navigation_min_pivot_pwm',0)*cfg['max_wheel_mps']/cfg['lidar_drive_max_pwm']
    magnitude=max(abs(left),abs(right),floor)
    return math.copysign(magnitude,left),math.copysign(magnitude,right)


class LidarMission:
    def __init__(self, cfg):
        self.cfg = cfg
        self.odom = LidarOdometry(cfg)
        # Rectangular profiles check stopping travel in the live rollout.
        # The legacy circular planner reserves maximum-speed clearance.
        if cfg.get('lidar_rectangular_footprint', False):
            from footprint_navigation import FootprintGrid
            self.grid = FootprintGrid(cfg)
        else:
            self.grid = Grid(dict(cfg, cruise_mps=cfg['max_wheel_mps']))
        self.path = []
        self.motion = SmoothFollower()
        self.path_goal=None
        self.route_history=deque(maxlen=4)
        self.route_reason='NOT_PLANNED'
        self.waypoint = 0
        self.complete = False
        self.waiting = False
        self.progress_pose = (0., 0.)
        self.progress_time = self.started = None
        self.state = 'WAIT_SCAN'
        self.avoid_turn = 0
        self.reverse_recovery_origin = None
        self.travelled_poses = deque(maxlen=6000)
        self.powered_at = -math.inf
        self.speed_control = WheelSpeedPwm(cfg, 'LiDAR scans') if cfg.get('lidar_speed_control') else None

    def motor_pwm(self, left, right, now):
        """Wheel power for a checked speed, raised until the LiDAR measures that speed."""
        if self.speed_control is None:
            return wheel_pwm(left, right, self.cfg)
        self.powered = True
        return self.speed_control.step((left, right), (self.odom.v, self.odom.w), now)

    def plan_to_goal(self, goal):
        goal=tuple(goal)
        if (self.path_goal==goal and self.route_reason=='REVERSE_CLEARANCE_PREFIX'
                and self.path and math.dist(self.odom.pose[:2],self.path[-1])>.07):
            retreat=remaining_path(self.odom.pose,self.path,self.grid.res)
            if observed_path_clear(self.odom.pose,retreat,self.grid):
                self.path=retreat
                return retreat
        if self.path_goal!=goal:
            self.route_history.clear()
            self.reverse_recovery_origin=None
        if self.path_goal==goal and self.path and (not self.route_history or self.path!=self.route_history[0]):
            self.route_history.appendleft(list(self.path))
        # Try the measured return corridor before the time-bounded lattice
        # search, so a known return does not repeatedly consume the scan budget.
        known=None
        if self.cfg.get('navigation_allow_reverse',False) and len(self.travelled_poses)>2:
            trail=list(self.travelled_poses)
            index=min(range(len(trail)),key=lambda i:math.dist(trail[i][:2],goal))
            if math.dist(trail[index][:2],goal)<=self.cfg['goal_tolerance_m'] and index<len(trail)-2:
                retrace=[tuple(self.odom.pose[:2])]
                # Jump to the earliest visit of each place. Following the trail
                # literally would repeat every back-and-forth move, and retracing
                # adds more of them, so the rover could shuttle in place forever.
                last=len(trail)-1
                places=np.array([p[:2] for p in trail])
                while last>index:
                    near=((places[index:last+1]-places[last])**2).sum(axis=1)<.12**2
                    last=index+int(near.argmax())
                    if math.dist(retrace[-1],trail[last][:2])>=.10:retrace.append(tuple(trail[last][:2]))
                    last-=1
                if math.dist(retrace[-1],goal)>1e-6:retrace.append(goal)
                if observed_path_clear(self.odom.pose,retrace,self.grid):
                    known=retrace
        def length(path):return sum(math.dist(a,b) for a,b in zip(path,path[1:]))
        def use_known():
            self.path=known
            self.path_goal=goal
            self.route_reason='VALIDATED_TRAVELLED_ROUTE'
            return known
        # A known return that is nearly direct needs no search. A roundabout one
        # is only a fallback for when no shorter route is found.
        if known and length(known)<=1.3*math.dist(self.odom.pose[:2],goal)+.10:return use_known()
        roomy=getattr(self.grid,'plan_roomy',None)
        candidate=(roomy(self.odom.pose,goal) if roomy else None) or self.grid.plan(self.odom.pose,goal)
        if known and (not candidate or math.dist(candidate[-1],goal)>self.cfg['goal_tolerance_m']
                      or length(candidate)>length(known)):return use_known()
        self.route_reason=getattr(self.grid,'plan_reason','ROUTE_READY' if candidate else 'NO_OBSERVED_ROUTE')
        for previous in self.route_history:
            trimmed=remaining_path(self.odom.pose,previous,self.grid.res)
            # Keep a stable route through small replanning changes. Prefer a new
            # route when it extends observed progress or substantially shortens it.
            if candidate and (not trimmed or math.dist(trimmed[-1],goal)>math.dist(candidate[-1],goal)+.10
                              or length(trimmed)>1.2*length(candidate)+.15):continue
            if observed_path_clear(self.odom.pose,trimmed,self.grid):
                candidate=trimmed
                self.route_reason='VALIDATED_PREVIOUS_ROUTE'
                break
        if candidate:
            candidate=soften_path(self.odom.pose,candidate,self.grid,self.cfg['navigation_lookahead_m'])
            if not self.route_history or candidate!=self.route_history[0]:
                self.route_history.appendleft(list(candidate))
        self.path=candidate
        self.path_goal=goal
        return self.path

    def confirm(self):
        if self.waiting:
            self.waiting = False
            self.waypoint += 1
            self.complete = self.waypoint == len(self.cfg['waypoints'])
            self.path = []
            self.started = self.progress_time = None
            self.state = 'COMPLETE' if self.complete else 'WAYPOINT_REACHED'

    def step(self, scan, now, drive=False):
        self.powered = False
        pwm = self._step(scan, now, drive)
        if any(pwm):
            self.powered_at = now
        if self.speed_control and not self.powered:
            # Any stop forgets the boost, so the next start is gentle again.
            self.speed_control.reset()
        return pwm

    def _step(self, scan, now, drive=False):
        if self.odom.previous is not None and scan.received == self.odom.previous.received:
            scan = self.odom.previous
            changed = self.odom.update(scan, now)
        else:
            changed = self.odom.track(scan, now, self.powered_at, forward_only=self.cfg.get('forward_only', False))
            scan = self.odom.previous or scan
        if changed:
            self.grid.update(self.odom.pose, scan)
            if (not self.travelled_poses or math.dist(self.travelled_poses[-1][:2],self.odom.pose[:2])>=.025
                    or abs(wrap(self.travelled_poses[-1][2]-self.odom.pose[2]))>=math.radians(5)):
                self.travelled_poses.append(self.odom.pose)
        if self.complete:
            self.motion.reset(now)
            self.state = 'COMPLETE'
            return 0, 0
        if not drive:
            self.motion.reset(now)
            self.state = 'MONITOR'
            return 0, 0
        if self.started is None:
            self.started = self.progress_time = now
            self.progress_pose = self.odom.pose[:2]
        if self.waiting:
            self.motion.reset(now)
            self.state = 'STATION_WAIT'
            self.started = self.progress_time = now
            return 0, 0
        goal = self.cfg['waypoints'][self.waypoint]
        distance = math.dist(self.odom.pose[:2], goal)
        if distance <= self.cfg['goal_tolerance_m']:
            self.motion.reset(now)
            self.waiting = True
            self.state = 'STATION_WAIT'
            if not self.cfg['operator_confirm_stations']:
                self.confirm()
                self.state = 'COMPLETE' if self.complete else 'WAYPOINT_REACHED'
            return 0, 0
        if now-self.started > self.cfg['mission_timeout_s']:
            raise RuntimeError('Mission timeout')
        if math.dist(self.odom.pose[:2], self.progress_pose) > .10:
            self.progress_pose = self.odom.pose[:2]
            self.progress_time = now
        if now-self.progress_time > self.cfg['no_progress_timeout_s']:
            raise RuntimeError('No progress; inspect course and restart')
        # Replan for each registered scan; never map the same scan at multiple poses.
        if changed or not self.path:
            self.plan_to_goal(goal)
        previous_motion_time=self.motion.last
        steering_dt=.05 if previous_motion_time is None else max(0.,min(.2,now-previous_motion_time))
        left, right = self.motion.command(self.odom.pose, self.path, self.cfg, now, distance)
        left,right=minimum_pivot(left,right,self.cfg)
        # Check the shaped request and continued measured motion before sending
        # PWM; shaping never bypasses the live collision veto.
        rectangular = self.cfg.get('lidar_rectangular_footprint', False)
        measured = self.odom.v if rectangular else self.cfg['max_wheel_mps']
        safe = collision_free(self.odom.pose, left, right, scan, self.grid, self.cfg, measured, self.odom.w)
        if not safe and rectangular and (left+right)/2>0:
            # A faster arc may lack stopping clearance while a slower arc fits.
            # Preserve curvature and measured-motion braking checks when slowing.
            for scale in (.75,.5,.25):
                l,r=left*scale,right*scale
                if collision_free(self.odom.pose,l,r,scan,self.grid,self.cfg,measured,self.odom.w):
                    left,right,safe=l,r,True
                    break
        if not safe and rectangular and (left+right)/2 > 0:
            # Grid centres can ask for a needless small steering correction in a
            # narrow straight passage. Try gentler curvature, each with a full
            # swept-footprint check; the next scan replans from the measured pose.
            v, w = (left+right)/2, (right-left)/self.cfg['track_width_m']
            for fraction in (.5, .25, 0.):
                l = v-fraction*w*self.cfg['track_width_m']/2
                r = v+fraction*w*self.cfg['track_width_m']/2
                if collision_free(self.odom.pose, l, r, scan, self.grid, self.cfg, measured, self.odom.w):
                    left, right, safe = l, r, True
                    break
        avoiding=False
        if not safe and rectangular and self.path and (left+right)/2>0:
            # Try forward arcs on either side of a newly observed obstruction.
            # Every candidate checks current scan hits, unknown map cells,
            # full chassis sweep, stopping distance and continued measured motion.
            ratio=self.cfg.get('navigation_min_inner_ratio',.3)
            bearing=math.atan2(goal[1]-self.odom.pose[1],goal[0]-self.odom.pose[0])
            choices=[]
            for scale in (1.,.75,.5):
                v=(left+right)/2*scale
                cap=min(self.cfg['max_yaw_radps'],2*v*(1-ratio)/((1+ratio)*self.cfg['track_width_m']))
                for direction in (1,-1):
                    w=max(self.motion.w-self.cfg['navigation_yaw_accel_radps2']*steering_dt,
                          min(self.motion.w+self.cfg['navigation_yaw_accel_radps2']*steering_dt,direction*cap))
                    if abs(w)>cap+1e-9 or w*direction<=0:continue
                    l,r=v-w*self.cfg['track_width_m']/2,v+w*self.cfg['track_width_m']/2
                    if min(l,r)<ratio*max(l,r)-1e-9:continue
                    heading_error=abs(wrap(bearing-self.odom.pose[2]-w*.5))
                    if heading_error>math.pi/2:continue
                    if collision_free(self.odom.pose,l,r,scan,self.grid,self.cfg,measured,self.odom.w):
                        score=heading_error+.2*(1-scale)+(.15 if self.avoid_turn and direction!=self.avoid_turn else 0.)
                        choices.append((score,l,r,direction))
            if choices:
                _,left,right,self.avoid_turn=min(choices)
                safe=avoiding=True
        if not safe and rectangular and abs(right-left)>1e-6:
            # A lattice corner can require rotation before forward motion. Keep
            # the ramped yaw command and try a checked pivot instead of repeatedly
            # stopping and restarting a forward arc that cannot fit yet.
            w=(right-left)/self.cfg['track_width_m']
            l,r=-w*self.cfg['track_width_m']/2,w*self.cfg['track_width_m']/2
            l,r=forward_wheels(*minimum_pivot(l,r,self.cfg),self.cfg)
            if collision_free(self.odom.pose,l,r,scan,self.grid,self.cfg,measured,self.odom.w):
                left,right,safe=l,r,True
        recovering=False
        if (not safe and rectangular and self.cfg.get('navigation_allow_reverse',False)
                and self.odom.v<=.02
                and abs(wrap(math.atan2(goal[1]-self.odom.pose[1],goal[0]-self.odom.pose[0])-self.odom.pose[2]))>math.radians(45)):
            # A lattice path can require a turn before the physical controller
            # has reached a roomy pose. Retreat a bounded distance if its entire
            # rear stopping sweep is observed clear, then replan each scan.
            origin=self.reverse_recovery_origin or self.odom.pose[:2]
            if math.dist(origin,self.odom.pose[:2])<.5:
                speed=min(.10,self.cfg['cruise_mps']*.5,
                          max(0.,-self.motion.v)+self.cfg['navigation_accel_mps2']*steering_dt)
                l=r=-speed
                if speed>0 and collision_free(self.odom.pose,l,r,scan,self.grid,self.cfg,measured,self.odom.w):
                    left,right,safe=l,r,True
                    recovering=True
                    self.reverse_recovery_origin=origin
        if not safe:
            self.motion.reset(now)
            self.state = 'BLOCKED'
            return 0, 0
        self.motion.commit(left, right, self.cfg)
        self.state = ('TURN_IN_PLACE' if abs(left+right)<1e-9 and abs(right-left)>1e-6 else
                      'REVERSE_CLEARANCE' if recovering else 'AVOID_OBSTACLE' if avoiding else 'FOLLOW' if self.path else 'NO_PATH')
        return self.motor_pwm(left, right, now)


class UsbDrive:
    """Single arm attempt. Receiver stop, mode change, reset and faults latch out."""
    def __init__(self):
        self.started = None
        self.epoch = None
        self.ready_at = None
        self.previous = None

    def tick(self, link, pkt, now, pwm, aux=None):
        if pkt is None or not 0 <= now-pkt.received <= .25:
            raise RuntimeError('USB telemetry missing/stale')
        if self.previous and delta32(pkt.ms, self.previous.ms) < 0:
            raise RuntimeError('ESP32 restarted')
        self.previous = pkt
        if self.started is None:
            if pkt.mode != 0 or pkt.fault & ~2:
                raise RuntimeError('Start navigation with controller in STOP')
            self.started = now
        if self.epoch is None:
            if now-self.started > .8:
                raise RuntimeError('USB arm rejected; check radio permission')
            if pkt.mode == 0:
                link.request_mode(pkt, 3)
                return
            if pkt.mode != 3 or pkt.fault:
                raise RuntimeError('Controller rejected USB navigation')
            self.epoch = pkt.epoch
            self.ready_at = now + .2
        if pkt.mode != 3 or pkt.epoch != self.epoch or pkt.fault:
            raise RuntimeError('Controller stopped or changed mode; explicit restart required')
        if aux is not None:
            if not pkt.implements_enabled:
                raise RuntimeError('Excavator firmware unavailable')
            # All wheel commands remain neutral throughout actuator operation.
            boom,bucket=aux if pkt.implements_armed and now >= self.ready_at else (0,0)
            link.send_keyboard(pkt,0,0,boom,bucket,True)
        else:
            link.send_keyboard(pkt, *(pwm if now >= self.ready_at else (0, 0)))
