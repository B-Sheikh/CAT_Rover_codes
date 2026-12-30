"""Live sensor values for the panel next to the camera. Display only: it drives nothing."""
from collections import deque
import math

import numpy as np

from protocol import delta32

RATE_WINDOW_MS = 500
STILL_SPREAD_RADPS = .012  # a moving rover shakes more than this within a second
MAX_OFFSET_RADPS = math.radians(6.)  # the MPU-6500 stays within 5 deg/s


class SensorReadings:
    def __init__(self):
        self.last = None
        self.turned = 0.
        self.bias = None            # the gyro's reading at rest, once it has been still
        self.rates = deque(maxlen=20)
        self.history = deque()
        self.scan_stamp = self.lidar = None

    def read(self, packet, now, *, cfg=None, scan_stamp=None, points=None, source=None, yaw_sign=1):
        fresh = packet is not None and 0 <= now - packet.received <= .5
        if fresh:
            self._advance(packet)
        bias = self.bias or 0.
        imu = bool(fresh and packet.imu_valid and packet.imu_yaw_rate_radps is not None)
        return {'fresh': fresh, 'age_ms': round(1000 * (now - packet.received)) if fresh else None,
                'imu': {'ok': imu,
                        'yaw_rate_dps': round(math.degrees(yaw_sign * (packet.imu_yaw_rate_radps - bias)), 1) if imu else None,
                        'turned_deg': round(math.degrees(yaw_sign * self.turned), 1) if imu else None,
                        'offset_dps': round(math.degrees(bias), 2) if imu else None,
                        'age_ms': packet.imu_age_ms if imu else None},
                # Counts are unsigned on the wire; -1 arrives as 4294967295.
                'encoders': [delta32(c, 0) for c in packet.counts] if fresh else None,
                'encoder_rate': self._rates() if fresh else None,
                'wheel_pwm': list(packet.wheel_output_pwm) if fresh and packet.wheel_output_pwm else None,
                'boom_pwm': packet.boom_output_pwm if fresh else None,
                'bucket_pwm': packet.bucket_output_pwm if fresh else None,
                'limits': packet.implement_limits if fresh else 0,
                'lidar': self._lidar(cfg, now, scan_stamp, points, source)}

    def _advance(self, packet):
        old, self.last = self.last, packet
        dt = delta32(packet.ms, old.ms) if old else 0
        if old and dt == 0:
            return
        if not old or not 0 < dt <= 500:
            self.history.clear()
        self.history.append((packet.ms, packet.counts))
        while len(self.history) > 2 and delta32(packet.ms, self.history[1][0]) >= RATE_WINDOW_MS:
            self.history.popleft()
        if not (old and 0 < dt <= 500 and packet.imu_valid and packet.imu_yaw_rate_radps is not None):
            return
        rate = packet.imu_yaw_rate_radps
        self.rates.append(rate)
        if any(packet.wheel_output_pwm or ()):
            self.rates.clear()
        if (len(self.rates) == self.rates.maxlen and max(self.rates) - min(self.rates) < STILL_SPREAD_RADPS
                and abs(sum(self.rates)) / len(self.rates) < MAX_OFFSET_RADPS):
            # Standing still: learn the sensor's offset instead of adding it up as a turn.
            self.bias = sum(self.rates) / len(self.rates)
        elif self.bias is not None:
            self.turned += (rate - self.bias) * dt / 1000.

    def _rates(self):
        if len(self.history) < 2:
            return [0, 0, 0, 0]
        (t0, a), (t1, b) = self.history[0], self.history[-1]
        return [round(1000 * delta32(new, old) / delta32(t1, t0)) for new, old in zip(b, a)]

    def _lidar(self, cfg, now, stamp, points, source):
        if stamp is None or cfg is None:
            return {'ok': False, 'source': source}
        if stamp != self.scan_stamp:
            self.scan_stamp, self.lidar = stamp, clearances(points, cfg)
        return dict(self.lidar, ok=0 <= now - stamp <= 1., source=source, age_ms=round(1000 * max(0., now - stamp)))


def clearances(points, cfg):
    """Free distance in metres from the rover's edges, straight ahead, behind and to each side."""
    p = np.asarray(points, float).reshape(-1, 2)
    x, y = p.T
    half_l, half_w = cfg['body_length_m'] / 2, cfg['body_width_m'] / 2
    along, across = np.abs(y) <= half_w, np.abs(x) <= half_l

    def nearest(values):
        return round(float(max(0., values.min())), 2) if len(values) else None
    gap = np.hypot(np.maximum(0., np.abs(x) - half_l), np.maximum(0., np.abs(y) - half_w))
    return {'points': len(p), 'nearest': nearest(gap),
            'front': nearest(x[along & (x > half_l)] - half_l), 'back': nearest(-x[along & (x < -half_l)] - half_l),
            'left': nearest(y[across & (y > half_w)] - half_w), 'right': nearest(-y[across & (y < -half_w)] - half_w)}
