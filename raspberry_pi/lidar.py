"""Standard-scan RPLIDAR A1/A2 adapter. Model/baud must be confirmed."""
import math
import threading
import time
from dataclasses import dataclass


@dataclass(frozen=True)
class Scan:
    points: tuple  # (robot-frame x,y), metres
    received: float
    max_gap_deg: float


def convert_scan(raw, cfg, now):
    points, angles = [], []
    for quality, degrees, mm in raw:
        if quality <= 0 or not all(math.isfinite(v) for v in (degrees, mm)) or mm <= 0:
            continue
        # Out-of-range rays do not establish free space. Close valid hits remain obstacles.
        r = mm / 1000
        if r > cfg['lidar_max_m']:
            continue
        a = math.radians(cfg['lidar_angle_sign']*degrees + cfg['lidar_yaw_deg'])
        points.append((cfg['lidar_x_m']+r*math.cos(a), cfg['lidar_y_m']+r*math.sin(a)))
        angles.append(math.degrees(a) % 360)
    angles.sort()
    gap = max((b-a for a,b in zip(angles, angles[1:] + [angles[0]+360])), default=360) if angles else 360
    return Scan(tuple(points), now, gap)


def scan_usable(scan, cfg, now):
    return (scan is not None and 0 <= now-scan.received <= cfg['lidar_max_age_s']
            and len(scan.points) >= cfg['lidar_min_points']
            and scan.max_gap_deg <= cfg['lidar_max_gap_deg'])


class Lidar:
    def __init__(self, cfg):
        self.cfg = cfg
        self.latest = None
        self.error = None
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        device = None
        try:
            from rplidar import RPLidar
            device = RPLidar(self.cfg['lidar_port'], baudrate=self.cfg['lidar_baud'], timeout=0.2)
            health = device.get_health()
            if health[0] != 'Good':
                raise RuntimeError(f'LiDAR health: {health}')
            # Timestamp at start of assembly conservatively includes a revolution's acquisition time.
            start = time.monotonic()
            # Do not let the driver silently discard an overrun and label delayed data fresh.
            # Private buffer access is tied to the pinned rplidar==0.9.2 adapter.
            for raw in device.iter_scans(max_buf_meas=0, min_len=5):
                if self.done.is_set():
                    break
                if device._serial_port.in_waiting > 1000:
                    raise RuntimeError('LiDAR serial backlog; processing cannot keep up')
                now = time.monotonic()
                scan = convert_scan(raw, self.cfg, start)
                start = now
                with self.lock:
                    self.latest = scan
        except Exception as exc:
            self.error = exc
        finally:
            if device:
                for name in ('stop', 'stop_motor', 'disconnect'):
                    try:
                        getattr(device, name)()
                    except Exception:
                        pass

    def get(self):
        if self.error:
            raise RuntimeError(f'LiDAR failed: {self.error}')
        with self.lock:
            return self.latest

    def close(self):
        self.done.set()
        self.thread.join(timeout=1.0)
