"""Motion measured by LiDAR scan matching, in the form of role-2 telemetry.

Role 2 normally supplies wheel counts and gyro rate. When that board is absent,
the LiDAR sees the same motion against fixed surroundings. Reporting it as counts
and yaw rate lets the AprilTag filter and the camera calibration stay unchanged.
It needs surroundings with shape (walls, furniture, boxes) inside LiDAR range.
"""
from dataclasses import replace
import math

from gyro_heading import GyroHeading
from navigation import wrap

COUNT_M = .0002
# Scan matching jitters by a few millimetres at rest; report that as no motion.
# Nothing is lost: the held-back part is included in the next reported motion.
DRIVING_STILL = .012, math.radians(1.)
PRECISE_STILL = .006, math.radians(.5)  # calibration legs need the finer step
# Without a trusted pose the caller sends zero power, so the rover stands still.
# Keep searching around the last pose this long before ending the mission.
SEARCH_S = 4.
# On open ground a scan has few returns, and the real LiDAR loses many of those (40 to 110 in
# practice, 31 Dec 2026). Whether they fix the motion is decided by the match, not their number.
OPEN_MIN_POINTS = 8
# With scans this thin, stay parked at the start until the map holds enough landmarks to be
# matched (or this long): the turn would otherwise begin with nothing to compare against.
RICH_SCAN, START_MARKS, START_S = 150, 60, 3.


def lidar_motion_config(cfg):
    """Settings whose wheel scale and signs match the counts produced here."""
    return dict(cfg, encoder_sign=[1] * 4,
                counts_per_rev=[math.pi * d / COUNT_M for d in cfg['wheel_diameter_m']],
                assumed_samples=dict(cfg['assumed_samples'], imu_yaw_sign=1, imu_confirmed=True))


class LidarWheels:
    def __init__(self, cfg, still=DRIVING_STILL, *, pushed=False):
        self.still_m, self.still_rad = still
        self.anchored = False
        self.pushed = pushed  # moved by hand, so motor power says nothing
        self.least = min(cfg['lidar_min_points'], OPEN_MIN_POINTS) if cfg['open_space_mode'] else cfg['lidar_min_points']
        self.cfg = dict(cfg, lidar_tracking_max_gap_s=SEARCH_S, lidar_min_points=self.least)
        self.gyro = GyroHeading()
        self.restart()

    def restart(self):
        from lidar_navigation import LidarOdometry
        self.odom = LidarOdometry(self.cfg)
        self.odom.anchored = self.anchored
        self.odom.gyro = self.gyro
        self.held = self.odom.pose
        self.travel = [0., 0.]
        self.aside = 0.             # sideways motion not reported yet; wheel counts cannot carry it
        self.sample = None
        self.stamp = None
        self.problem = ''
        self.finder = None
        self.powered_at = -math.inf
        self.driven_at = -math.inf  # last told to go anywhere but round on the spot
        self.collecting_since = self.gathered = None

    def find_again(self, scan, now):
        """After losing track, standing still: how far it moved (forward, left, turn) or None."""
        from keep_going import FindAgain
        if self.finder is None:
            self.finder = FindAgain(self.odom.landmarks, self.odom.pose)
        pose = self.finder.look(scan)
        if pose is None:
            return None
        x, y, yaw = self.held
        dx, dy = pose[0] - x, pose[1] - y
        moved = (dx*math.cos(yaw) + dy*math.sin(yaw), -dx*math.sin(yaw) + dy*math.cos(yaw), wrap(pose[2] - yaw))
        self.odom.resume_at(scan, tuple(pose))
        self.aside = 0.
        self.held, self.stamp, self.finder, self.problem = tuple(pose), scan.received, None, ''
        self.sample = self.sample and (self.sample[0], 0.)
        return moved

    def _collecting(self, scan, now):
        """Still gathering the first landmarks, parked before the first move."""
        if (self.odom.previous is not None or self.pushed or now - self.powered_at <= .5
                or not self.cfg['open_space_mode'] or scan is None or len(scan.points) >= RICH_SCAN):
            return False
        if self.collecting_since is None:
            self.collecting_since = now
        self.odom.gather(scan)
        return self.odom.landmarks.count < START_MARKS and now - self.collecting_since < START_S

    @property
    def started(self):
        return self.sample is not None

    def update(self, packet, scan, now):
        """`packet` with LiDAR motion, or None while the newest scan is not trusted.

        Raises TrackingGapError when continuity is lost for longer than allowed."""
        from lidar_navigation import TrackingGapError
        if self.pushed or packet.wheel_output_pwm is None or any(packet.wheel_output_pwm):
            self.powered_at = now
            pwm = packet.wheel_output_pwm
            if self.pushed or pwm is None or sum(pwm[:2]) * sum(pwm[2:]) >= 0:
                self.driven_at = now
        self.odom.on_the_spot = now - self.driven_at > .4
        self.gyro.feed(packet, now, self.powered_at)
        if scan is None or scan.received != self.stamp:
            if scan is not None and scan.received == self.gathered:
                return None
            if self._collecting(scan, now):
                self.gathered, self.problem = scan.received, 'collecting the first landmarks'
                return None
            try:
                if scan is None or len(scan.points) < self.least:
                    self.odom.moving = now - self.powered_at <= .5
                    self.odom.tries += 1
                    if self.odom.bridge(scan):
                        self.problem = ''
                        self._advance(scan.received)
                        return self._packet(packet)
                    raise RuntimeError(f'only {len(scan.points) if scan else 0} LiDAR returns')
                self.odom.track(scan, now, self.powered_at, steady=True)
            except TrackingGapError:
                raise
            except RuntimeError as exc:
                self.problem = str(exc)
                previous = self.odom.previous
                if previous is None and now - self.powered_at > .5 and not self.pushed:
                    self.odom.gather(scan)
                if previous is not None and now - previous.received > SEARCH_S:
                    raise TrackingGapError(f'LiDAR position tracking lost: {exc}') from exc
                return None
            self.problem = ''
            self._advance(scan.received)
        return self._packet(packet)

    def _packet(self, packet):
        if self.sample is None:
            return None
        counts, rate = self.sample
        return replace(packet, ms=int(self.stamp * 1000) & 0xffffffff, received=self.stamp, counts=counts,
                       imu_valid=True, imu_yaw_rate_radps=rate, imu_age_ms=1)

    def _advance(self, stamp):
        x, y, yaw = self.odom.pose
        dx, dy, turn = x - self.held[0], y - self.held[1], wrap(yaw - self.held[2])
        rate = 0.
        if math.hypot(dx, dy) > self.still_m or abs(turn) > self.still_rad:
            middle = self.held[2] + turn / 2
            ahead = dx * math.cos(middle) + dy * math.sin(middle)
            half = turn * self.cfg['track_width_m'] / 2
            self.travel = [self.travel[0] + ahead - half, self.travel[1] + ahead + half]
            self.aside += dy * math.cos(middle) - dx * math.sin(middle)
            self.held = self.odom.pose
            if self.stamp is not None:
                rate = turn / (stamp - self.stamp)
        left, right = (round(d / COUNT_M) & 0xffffffff for d in self.travel)
        self.sample = (left, left, right, right), rate
        self.stamp = stamp
