"""Single Pi configuration, validated before any hardware is opened."""
import json
import math
from pathlib import Path


def load_config(path):
    defaults = json.loads(Path(__file__).with_name('config.example.json').read_text())
    supplied = json.loads(Path(path).read_text())
    if set(supplied) - set(defaults):
        raise ValueError(f'Unknown settings: {set(supplied) - set(defaults)}')
    defaults.update(supplied)
    validate(defaults)
    return defaults


def validate(c):
    for key, value in c.items():
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            if not math.isfinite(value):
                raise ValueError(f'{key}: must be finite')
    positive = ('track_width_m', 'body_length_m', 'body_width_m', 'margin_m',
                'cruise_mps', 'max_wheel_mps', 'max_yaw_radps', 'braking_mps2',
                'reaction_s', 'grid_resolution_m', 'map_size_m', 'goal_tolerance_m',
                'mission_timeout_s', 'no_progress_timeout_s', 'telemetry_max_age_s',
                'lidar_min_m', 'lidar_max_m', 'lidar_max_age_s', 'lidar_max_gap_deg',
                'camera_fx_px')
    for key in positive:
        if c[key] <= 0:
            raise ValueError(f'{key}: must be positive')
    for key in ('wheel_diameter_m', 'counts_per_rev'):
        if len(c[key]) != 4 or any(not math.isfinite(v) or v <= 0 for v in c[key]):
            raise ValueError(f'{key}: need four positive values in FL, RL, FR, RR order')
    if not c['waypoints'] or any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in c['waypoints']):
        raise ValueError('waypoints: need a nonempty list of finite [x,y] pairs')
    if len(c['waypoint_names']) != len(c['waypoints']) or any(not isinstance(n,str) or not n.strip() for n in c['waypoint_names']):
        raise ValueError('Provide one nonempty waypoint_names entry per waypoint')
    if not isinstance(c['operator_confirm_stations'],bool):
        raise ValueError('operator_confirm_stations must be boolean')
    if c['lidar_angle_sign'] not in (-1, 1) or c['lidar_min_m'] >= c['lidar_max_m']:
        raise ValueError('Invalid LiDAR angle sign/range')
    if not isinstance(c['lidar_min_points'], int) or c['lidar_min_points'] < 30:
        raise ValueError('lidar_min_points must be an integer >= 30')
    if c['lidar_max_gap_deg'] > 20 or c['lidar_max_age_s'] > 0.5:
        raise ValueError('LiDAR coverage/age settings exceed supported bounds')
    if not 0 < c['cruise_mps'] <= c['max_wheel_mps'] <= 0.30:
        raise ValueError('Require cruise <= max wheel <= firmware limit 0.30 m/s')
    if c['telemetry_max_age_s'] > 0.30 or c['reaction_s'] < 0.65:
        raise ValueError('Keep telemetry age <= 0.30 s and reaction budget >= 0.65 s')
    cells = c['map_size_m'] / c['grid_resolution_m']
    if not 20 <= cells <= 240:
        raise ValueError('Map must have 20..240 cells per side')
    if c['camera'] not in ('none', 'usb', 'picamera'):
        raise ValueError('camera must be none, usb or picamera')
    if c['require_red_at_goal'] and c['camera'] == 'none':
        raise ValueError('Red goal confirmation requires a camera')
    if not isinstance(c['hardware_confirmed'], bool):
        raise ValueError('hardware_confirmed must be boolean')


def body_radius(c):
    return math.hypot(c['body_length_m'], c['body_width_m']) / 2 + c['margin_m']
