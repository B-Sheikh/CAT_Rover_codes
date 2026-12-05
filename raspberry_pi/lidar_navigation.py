"""LiDAR-only localization, waypoint planning and bounded USB PWM control.

Uses the commissioned keyboard wheel directions; encoder counts are ignored.
Local scan registration has no loop closure or recovery after lost tracking.
"""
import math
from collections import deque

from checkpoint_mapping import match_scan
from lidar import scan_usable
from navigation import Grid, collision_free, wrap
from motion_control import SmoothFollower, remaining_path, observed_path_clear, soften_path
from protocol import delta32


class ScanTrackingError(RuntimeError):
    """A scan cannot establish a trusted pose; retain the last accepted reference."""


def register_scan(*args):
    try:
        return match_scan(*args)
    except RuntimeError as exc:
        raise ScanTrackingError(str(exc)) from exc


class LidarOdometry:
    def __init__(self, cfg):
        self.cfg = cfg
        self.pose = (0., 0., 0.)
        self.v = self.w = 0.
        self.previous = None
        self.reference_scan = None
        self.reference_pose = self.pose
        self.match = None

    def update(self, scan, now):
        if not scan_usable(scan, self.cfg, now):
            raise RuntimeError('LiDAR stale or insufficient tracking returns')
        if self.previous is not None:
            dt = scan.received - self.previous.received
            if dt == 0:
                return False
            if not 0 < dt <= self.cfg.get('lidar_tracking_max_gap_s', self.cfg['lidar_max_age_s']):
                raise RuntimeError('LiDAR tracking gap; restart from a known origin')
            old = self.pose
            # Seed only from measured scan motion, never wheel counts or commanded PWM.
            prediction = (old[0] + self.v * math.cos(old[2]) * dt,
                          old[1] + self.v * math.sin(old[2]) * dt,
                          wrap(old[2] + self.w * dt))
            # Keep a fixed scan reference while near the same location. Chaining
            # every noisy revolution into the next makes stationary error drift.
            pose, match = register_scan(self.reference_scan, scan, self.reference_pose, prediction)
            distance = math.dist(pose[:2], old[:2])
            yaw = wrap(pose[2] - old[2])
            if (distance > self.cfg['max_wheel_mps'] * dt + .015
                    or abs(yaw) > self.cfg['max_yaw_radps'] * dt + .025):
                raise RuntimeError('LiDAR motion exceeds configured speed bounds')
            # Signed forward speed and full translation magnitude for braking checks.
            self.v = ((pose[0]-old[0])*math.cos(old[2])
                      + (pose[1]-old[1])*math.sin(old[2])) / dt
            self.speed = distance / dt
            self.w = yaw / dt
            self.pose, self.match = pose, match
        else:
            # Test observability before allowing the first nonzero command.
            _, self.match = register_scan(scan, scan, self.pose, self.pose)
            self.speed = 0.
        self.previous = scan
        if (self.reference_scan is None
                or math.dist(self.pose[:2], self.reference_pose[:2]) >= .10
                or abs(wrap(self.pose[2]-self.reference_pose[2])) >= math.radians(10)):
            self.reference_scan = scan
            self.reference_pose = self.pose
        return True


def wheel_pwm(left, right, cfg):
    """Feed-forward effort; safety speed must be an upper bound measured on rover."""
    return tuple(round(max(-1., min(1., v / cfg['max_wheel_mps']))
                       * cfg['lidar_drive_max_pwm']) for v in (left, right))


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

    def plan_to_goal(self, goal):
        goal=tuple(goal)
        if self.path_goal!=goal:self.route_history.clear()
        if self.path_goal==goal and self.path and (not self.route_history or self.path!=self.route_history[0]):
            self.route_history.appendleft(list(self.path))
        candidate=self.grid.plan(self.odom.pose,goal)
        self.route_reason=getattr(self.grid,'plan_reason','ROUTE_READY' if candidate else 'NO_OBSERVED_ROUTE')
        def length(path):return sum(math.dist(a,b) for a,b in zip(path,path[1:]))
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
        changed = self.odom.update(scan, now)
        if changed:
            self.grid.update(self.odom.pose, scan)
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
        left, right = self.motion.command(self.odom.pose, self.path, self.cfg, now, distance)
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
        if not safe and rectangular and abs(right-left)>1e-6:
            # A lattice corner can require rotation before forward motion. Keep
            # the ramped yaw command and try a checked pivot instead of repeatedly
            # stopping and restarting a forward arc that cannot fit yet.
            w=(right-left)/self.cfg['track_width_m']
            l,r=-w*self.cfg['track_width_m']/2,w*self.cfg['track_width_m']/2
            if collision_free(self.odom.pose,l,r,scan,self.grid,self.cfg,measured,self.odom.w):
                left,right,safe=l,r,True
        if not safe:
            self.motion.reset(now)
            self.state = 'BLOCKED'
            return 0, 0
        self.motion.commit(left, right, self.cfg)
        self.state = 'FOLLOW' if self.path else 'NO_PATH'
        return wheel_pwm(left, right, self.cfg)


class UsbDrive:
    """Single arm attempt. Receiver stop, mode change, reset and faults latch out."""
    def __init__(self):
        self.started = None
        self.epoch = None
        self.ready_at = None
        self.previous = None

    def tick(self, link, pkt, now, pwm):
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
        link.send_keyboard(pkt, *(pwm if now >= self.ready_at else (0, 0)))
