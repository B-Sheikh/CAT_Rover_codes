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
    frame_points: tuple = ()  # returns inside the configured chassis, excluded from navigation


def convert_scan(raw, cfg, now):
    points, angles, frame_points = [], [], []
    for quality, degrees, mm in raw:
        if quality <= 0 or not all(math.isfinite(v) for v in (degrees, mm)) or mm <= 0:
            continue
        # Out-of-range rays do not establish free space. Close valid hits remain obstacles.
        r = mm / 1000
        if r > cfg['lidar_max_m']:
            continue
        a = math.radians(cfg['lidar_angle_sign']*degrees + cfg['lidar_yaw_deg'])
        point = (cfg['lidar_x_m']+r*math.cos(a), cfg['lidar_y_m']+r*math.sin(a))
        inside_body=(abs(point[0]) <= cfg['body_length_m']/2
                     and abs(point[1]) <= cfg['body_width_m']/2)
        confirmed_frame=any(x0 <= point[0] <= x1 and y0 <= point[1] <= y1
                            for x0,y0,x1,y1 in cfg.get('lidar_frame_masks', []))
        if cfg.get('lidar_self_mask_enabled', False) and (inside_body or confirmed_frame):
            frame_points.append(point)
            continue
        points.append(point)
        angles.append(math.degrees(a) % 360)
    angles.sort()
    gap = max((b-a for a,b in zip(angles, angles[1:] + [angles[0]+360])), default=360) if angles else 360
    return Scan(tuple(points), now, gap, tuple(frame_points))


def scan_usable(scan, cfg, now):
    return (scan is not None and 0 <= now-scan.received <= cfg['lidar_max_age_s']
            and len(scan.points) >= cfg['lidar_min_points'])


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
            device = RPLidar(self.cfg['lidar_port'], baudrate=self.cfg['lidar_baud'], timeout=1.0)
            # A prior process or USB open may leave a scan stream in the input.
            # Stop and drain it before asking for framed health responses.
            device.stop()
            device._serial_port.reset_input_buffer()
            health = device.get_health()
            if health[0] != 'Good':
                raise RuntimeError(f'LiDAR health: {health}')
            # The driver's iter_scans filters empty revolutions. Assemble from
            # measurements so open ground still produces a fresh empty Scan.
            raw=[]
            started=None
            # This spelling is the actual API in the pinned rplidar==0.9.2.
            for new_scan,quality,degrees,mm in device.iter_measurments(max_buf_meas=0):
                if self.done.is_set():
                    break
                if new_scan:
                    queued=device._serial_port.in_waiting
                    if queued>1000:
                        raise RuntimeError('LiDAR serial backlog; processing cannot keep up')
                    now=time.monotonic()
                    if started is not None:
                        scan=convert_scan(raw,self.cfg,started)
                        with self.lock:
                            self.latest=scan
                    # Include queued serial time in the acquisition-age estimate.
                    started=now-queued/(self.cfg['lidar_baud']/10)
                    raw=[]
                if started is not None:
                    raw.append((quality,degrees,mm))
                    if len(raw)>4000:
                        raise RuntimeError('LiDAR revolution boundary missing')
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
