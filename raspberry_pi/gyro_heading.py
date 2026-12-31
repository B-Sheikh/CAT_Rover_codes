"""Heading from the excavator board's gyro, set up by comparing it with the LiDAR.

Scan matching alone turned the map by up to 17 degrees over a 9 m drive (logs of 31 Dec 2026):
every new surface was placed with the heading error of that moment. The gyro does not depend
on the surroundings. Its direction and scale are learned while the rover turns at the start,
its offset whenever the rover stands still, so nobody has to enter or measure anything.
"""
from collections import deque
import math

LEARN_RAD = 1.0             # turned this far in total before the gyro is trusted
STILL_S = .8                # without motor power this long the rover stands still
QUIET_RADPS = .05           # and turns no faster than this, or somebody is moving it
SCALE = .75, 1.3            # a gyro mounted flat reads close to the real turn


class GyroHeading:
    def __init__(self):
        self.angle, self.stamp, self.offset, self.rested = 0., None, None, 0
        self.history = deque(maxlen=200)
        self.scale = None           # real turn per measured turn, with its sign
        self.pair = [0., 0.]        # turning since the last comparison: LiDAR, gyro
        self.sums = [0., 0., 0.]    # LiDAR*gyro, gyro squared, LiDAR squared
        self.turned = 0.
        self.wrong = 0

    def feed(self, packet, now, powered_at):
        """Every control cycle, with the newest telemetry."""
        rate = getattr(packet, 'imu_yaw_rate_radps', None)
        age = getattr(packet, 'imu_age_ms', None)
        if not getattr(packet, 'imu_valid', False) or rate is None or not math.isfinite(rate) or age is None or age > 60:
            return
        stamp = packet.received
        if self.stamp is not None and stamp <= self.stamp:
            return
        if now - powered_at > STILL_S and abs(rate - (self.offset or 0.)) < QUIET_RADPS:
            self.rested += 1
            share = max(1 / self.rested, .02)
            self.offset = rate if self.offset is None else self.offset + share * (rate - self.offset)
            rate = self.offset      # standing still: no turning, whatever the noise says
        gap = 0. if self.stamp is None else stamp - self.stamp
        if gap > .4:
            self.history.clear()    # turning in between was not measured
        elif self.offset is not None:
            self.angle += (rate - self.offset) * gap
        self.stamp = stamp
        self.history.append((stamp, self.angle))

    def _at(self, stamp):
        if len(self.history) < 2 or not self.history[0][0] - .02 <= stamp <= self.history[-1][0] + .25:
            return None
        last = self.history[0]
        for item in self.history:
            if item[0] >= stamp:
                share = (stamp - last[0]) / (item[0] - last[0]) if item[0] > last[0] else 1.
                return last[1] + max(0., min(1., share)) * (item[1] - last[1])
            last = item
        # Slightly newer than the telemetry: go on turning at the last rate.
        (a, x), (b, y) = self.history[-2], self.history[-1]
        return y + (y - x) / (b - a) * (stamp - b)

    def raw(self, begin, end):
        a, b = self._at(begin), self._at(end)
        return None if a is None or b is None or self.offset is None else b - a

    def turn(self, begin, end):
        """Real turn between two times, or None while the gyro is missing or not yet known."""
        raw = self.raw(begin, end)
        return None if self.scale is None or raw is None else self.scale * raw

    def compare(self, begin, end, lidar_turn):
        """Learn direction and scale from turns that the LiDAR measured without help."""
        raw = self.raw(begin, end)
        if raw is None or self.scale is not None:
            return
        self.pair[0] += lidar_turn
        self.pair[1] += raw
        if abs(self.pair[0]) < .15:     # over short turns the two clocks differ too much
            return
        a, b = self.pair
        self.pair = [0., 0.]
        self.turned += abs(a)
        for i, value in enumerate((a*b, b*b, a*a)):
            self.sums[i] += value
        if self.turned >= LEARN_RAD and self.sums[1] > 0:
            scale = self.sums[0] / self.sums[1]
            unexplained = self.sums[2] - scale * self.sums[0]
            if SCALE[0] <= abs(scale) <= SCALE[1] and unexplained < .03 * self.sums[2]:
                self.scale = scale
            elif self.turned > 4 * LEARN_RAD:
                self.sums, self.turned = [0., 0., 0.], 0.       # a bad start: begin again

    def disagrees(self):
        """The LiDAR clearly shows another heading. After several of these stop using the gyro."""
        self.wrong += 1
        if self.wrong >= 6:
            self.scale, self.sums, self.turned, self.wrong = None, [0., 0., 0.], 0., 0
