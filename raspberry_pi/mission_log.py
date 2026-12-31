"""What a mission did and why it ended, on disk, so a stop can be explained afterwards."""
import json
import math
import time
from pathlib import Path

KEEP = 12


class MissionLog:
    """One line per change of state, plus a reading twice a second. Never stops a mission."""
    def __init__(self, folder):
        self.file, self.state, self.written = None, None, -math.inf
        try:
            folder = Path(folder)
            folder.mkdir(exist_ok=True)
            for old in sorted(folder.glob('mission_*.jsonl'))[:-(KEEP - 1)]:
                old.unlink()
            self.file = open(folder / time.strftime('mission_%Y%m%d_%H%M%S.jsonl'), 'a', buffering=1)
        except OSError:
            pass

    def write(self, now, state, **values):
        if self.file is None or state == self.state and now - self.written < .5:
            return
        self.state, self.written = state, now
        try:
            self.file.write(json.dumps({'t': round(now, 2), 'state': state, **values}, default=str) + '\n')
        except (OSError, ValueError):
            pass

    def record(self, now, state, nav, packet, command):
        try:
            values = reading(nav, packet, command, now)
        except Exception as exc:    # a note is never worth ending a mission for
            values = {'unreadable': repr(exc)}
        self.write(now, state, **values)

    def close(self, now, reason):
        self.state = None
        self.write(now, 'ENDED', reason=reason)
        if self.file:
            self.file.close()
            self.file = None


def reading(nav, packet, command, now):
    """The values that explain most stops."""
    scan, odom = nav.scan, nav.motion.odom if nav.motion else None
    rounded = lambda values: [round(float(v), 3) for v in values]
    return {'pose': rounded(nav.ekf.state[:3]), 'std': round(float(nav.ekf.position_std), 3), 'locked': nav.localization.locked,
            'tags': [(t['id'], round(t['distance_m'], 2), rounded(t['pose'])) for t in list(nav.tags)],
            'points': len(scan.points) if scan else None, 'scan_age': round(now - scan.received, 2) if scan else None,
            'track': odom and {'pose': rounded(odom.pose), 'v': round(odom.v, 3), 'w': round(odom.w, 3), 'unfixed': round(odom.unfixed, 2)},
            'problem': nav.motion.problem if nav.motion else '', 'asked': rounded(command.wheels),
            'pwm': packet.wheel_output_pwm if packet else None, 'counts': packet.counts if packet else None,
            'took_ms': round(1000 * (time.monotonic() - now)), 'goal': nav.navigator.path[-1] if nav.navigator.path else None, 'still': nav.stationary,
            'turns_about': {k: rounded(v) for k, v in nav.navigator.pivot_centre.items()}, **surroundings(nav, packet)}


def surroundings(nav, packet):
    """Whole scans and the gyro, so that a real run can be played back later."""
    # The newest scan, also while it cannot be matched: those are the ones worth looking at.
    scan, gyro, course = nav.lidar.get() or nav.scan, nav.motion.gyro if nav.motion else None, getattr(nav, 'course', None)
    return {'scan_at': scan and round(scan.received, 3),
            'scan': scan and [[round(100 * x), round(100 * y)] for x, y in scan.points],
            'gyro': gyro and {'rate': packet and packet.imu_yaw_rate_radps, 'turned': round(gyro.angle, 4),
                              'scale': gyro.scale and round(gyro.scale, 4), 'offset': gyro.offset and round(gyro.offset, 5)},
            'course': course and {'frame': nav.frame and [round(v, 4) for v in nav.frame], 'frozen': course.frozen,
                                  'swapped': course.exchanged, 'note': course.message,
                                  'tags': {k: [round(float(v), 3) for v in p[:2]] for k in course.sightings
                                           for p in [course._place(k)] if p is not None},
                                  'walls': [round(w, 4) for w in course.walls]}}
