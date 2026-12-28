"""Motion measured by LiDAR scan matching, in the form of role-2 telemetry.

Role 2 normally supplies wheel counts and gyro rate. When that board is absent,
the LiDAR sees the same motion against fixed surroundings. Reporting it as counts
and yaw rate lets the AprilTag filter and the camera calibration stay unchanged.
It needs surroundings with shape (walls, furniture, boxes) inside LiDAR range.
"""
from dataclasses import replace
import math

from navigation import wrap

COUNT_M = .0002
# Scan matching jitters by a few millimetres at rest; report that as no motion.
# Nothing is lost: the held-back part is included in the next reported motion.
DRIVING_STILL = .012, math.radians(1.)
PRECISE_STILL = .006, math.radians(.5)  # calibration legs need the finer step
# Without a trusted pose the caller sends zero power, so the rover stands still.
# Keep searching around the last pose this long before ending the mission.
SEARCH_S = 4.
# Coasting it may have done since: metres ahead, radians turned.
SEARCH = [(.08, 0.), (.16, 0.), (.08, .12), (.08, -.12), (0., .12), (0., -.12), (.16, .2), (.16, -.2), (.02, .3), (.02, -.3)]


def lidar_motion_config(cfg):
    """Settings whose wheel scale and signs match the counts produced here."""
    return dict(cfg, encoder_sign=[1] * 4,
                counts_per_rev=[math.pi * d / COUNT_M for d in cfg['wheel_diameter_m']],
                assumed_samples=dict(cfg['assumed_samples'], imu_yaw_sign=1, imu_confirmed=True))


class LidarWheels:
    def __init__(self, cfg, still=DRIVING_STILL, *, pushed=False):
        self.still_m, self.still_rad = still
        self.pushed = pushed  # moved by hand, so motor power says nothing
        self.cfg = dict(cfg, lidar_tracking_max_gap_s=SEARCH_S)
        self.restart()

    def restart(self):
        from lidar_navigation import LidarOdometry
        self.odom = LidarOdometry(self.cfg)
        self.held = self.odom.pose
        self.travel = [0., 0.]
        self.sample = None
        self.stamp = None
        self.problem = ''
        self.tries = 0
        self.powered_at = -math.inf

    @property
    def started(self):
        return self.sample is not None

    def update(self, packet, scan, now):
        """`packet` with LiDAR motion, or None while the newest scan is not trusted.

        Raises TrackingGapError when continuity is lost for longer than allowed."""
        from lidar_navigation import TrackingGapError
        if self.pushed or packet.wheel_output_pwm is None or any(packet.wheel_output_pwm):
            self.powered_at = now
        if scan is None or scan.received != self.stamp:
            try:
                if scan is None or len(scan.points) < self.cfg['lidar_min_points']:
                    raise RuntimeError(f'only {len(scan.points) if scan else 0} LiDAR returns')
                self._track(scan, now)
            except TrackingGapError:
                raise
            except RuntimeError as exc:
                self.problem = str(exc)
                previous = self.odom.previous
                if previous is not None and now - previous.received > SEARCH_S:
                    raise TrackingGapError(f'LiDAR position tracking lost: {exc}') from exc
                return None
            self.problem = ''
            self._advance(scan.received)
        if self.sample is None:
            return None
        counts, rate = self.sample
        return replace(packet, ms=int(self.stamp * 1000) & 0xffffffff, received=self.stamp, counts=counts,
                       imu_valid=True, imu_yaw_rate_radps=rate, imu_age_ms=1)

    def _track(self, scan, now):
        """Match one revolution, also trying slower motion than last measured.

        The rover can brake to a stop within a revolution. Assuming it still moves
        would put the starting guess too far away, and further off every time."""
        from lidar_navigation import ScanTrackingError
        odom = self.odom
        if now - self.powered_at > .5:
            # Braked for longer than it can coast. A wrong speed would distort this
            # scan, which gives the next wrong speed, and so on while parked.
            odom.v = odom.w = 0.
        motion = odom.v, odom.w
        failure = None
        guesses = [tuple(share * value for value in motion) for share in ((1., .4, 0.) if any(motion) else (1.,))]
        gap = scan.received - odom.previous.received if scan is not None and odom.previous is not None else 0.
        if self.tries and 0. < gap:
            # Two more places per revolution, to keep the control loop fed.
            guesses = [(0., 0.)] + [(ahead / gap, turn / gap) for ahead, turn in
                                    (SEARCH[(2 * self.tries + i) % len(SEARCH)] for i in (-2, -1))]
        # Undo rover motion with the last measurement, whatever place is tried.
        # After the first miss the rover is braked, so there is nothing to undo.
        still = scan
        if scan is not None:
            still = replace(scan if self.tries else odom.deskew(scan), return_times=())
        for odom.v, odom.w in guesses:
            try:
                result = odom.update(still, now)
                self.tries = 0
                return result
            except ScanTrackingError as exc:
                failure = failure or exc
                odom.v, odom.w = motion
        self.tries += 1
        raise failure

    def _advance(self, stamp):
        x, y, yaw = self.odom.pose
        dx, dy, turn = x - self.held[0], y - self.held[1], wrap(yaw - self.held[2])
        rate = 0.
        if math.hypot(dx, dy) > self.still_m or abs(turn) > self.still_rad:
            middle = self.held[2] + turn / 2
            ahead = dx * math.cos(middle) + dy * math.sin(middle)
            half = turn * self.cfg['track_width_m'] / 2
            self.travel = [self.travel[0] + ahead - half, self.travel[1] + ahead + half]
            self.held = self.odom.pose
            if self.stamp is not None:
                rate = turn / (stamp - self.stamp)
        left, right = (round(d / COUNT_M) & 0xffffffff for d in self.travel)
        self.sample = (left, left, right, right), rate
        self.stamp = stamp
