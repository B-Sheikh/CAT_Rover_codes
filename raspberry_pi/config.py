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
    if c['controller_layout'] not in ('single', 'dual'):
        raise ValueError('controller_layout must be single or dual')
    if not isinstance(c['excavator_port'], str):
        raise ValueError('excavator_port must be a USB device path')
    if c['controller_layout'] == 'dual':
        import os
        if not c['excavator_port'] or os.path.realpath(c['controller_port']) == os.path.realpath(c['excavator_port']):
            raise ValueError('Dual layout requires distinct wheel and excavator ports')
    positive = ('track_width_m', 'body_length_m', 'body_width_m', 'margin_m',
                'cruise_mps', 'max_wheel_mps', 'max_yaw_radps', 'braking_mps2',
                'reaction_s', 'grid_resolution_m', 'map_size_m', 'goal_tolerance_m',
                'mission_timeout_s', 'no_progress_timeout_s', 'telemetry_max_age_s',
                'lidar_min_m', 'lidar_max_m', 'lidar_max_age_s',
                'camera_fx_px', 'navigation_accel_mps2', 'navigation_yaw_accel_radps2',
                'navigation_turn_smoothing_s', 'navigation_lookahead_m')
    for key in positive:
        if c[key] <= 0:
            raise ValueError(f'{key}: must be positive')
    if type(c['lidar_drive_max_pwm']) is not int or not 1 <= c['lidar_drive_max_pwm'] <= 255:
        raise ValueError('lidar_drive_max_pwm must be an integer in 1..255')
    if type(c['navigation_min_pivot_pwm']) is not int or not 0<=c['navigation_min_pivot_pwm']<=c['lidar_drive_max_pwm']:
        raise ValueError('Minimum pivot PWM must be 0..maximum drive PWM')
    if not .10<=c['post_pickup_reverse_m']<=.15:
        raise ValueError('Post-pickup reverse distance must be 0.10..0.15 m')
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
    # Legacy coverage setting is accepted for old configuration files but is unused.
    if c['lidar_max_age_s'] > 0.5:
        raise ValueError('LiDAR age setting exceeds supported bounds')
    if not c['lidar_max_age_s'] <= c['lidar_tracking_max_gap_s'] <= .75:
        raise ValueError('Tracking gap must be between scan maximum age and 0.75 s')
    if not 1. <= c['navigation_route_wait_timeout_s'] <= 60.:
        raise ValueError('Route wait timeout must be 1..60 s')
    if not .2 <= c['navigation_hold_timeout_s'] <= 1.:
        raise ValueError('Navigation hold timeout must be 0.2..1.0 s')
    if not isinstance(c['lidar_rectangular_footprint'], bool):
        raise ValueError('lidar_rectangular_footprint must be boolean')
    if not isinstance(c['lidar_self_mask_enabled'], bool):
        raise ValueError('lidar_self_mask_enabled must be boolean')
    if not isinstance(c['navigation_allow_reverse'],bool):
        raise ValueError('navigation_allow_reverse must be boolean')
    masks=c['lidar_frame_masks']
    if not isinstance(masks,list) or len(masks)>8:
        raise ValueError('lidar_frame_masks: expected up to eight confirmed frame rectangles')
    for rectangle in masks:
        if (not isinstance(rectangle,list) or len(rectangle)!=4
                or any(type(v) not in (int,float) or not math.isfinite(v) for v in rectangle)):
            raise ValueError('Frame masks need finite [x0,y0,x1,y1] coordinates')
        x0,y0,x1,y1=rectangle
        if not (x0<x1 and y0<y1 and max(abs(x0),abs(x1))<=c['body_length_m']/2+.02
                and max(abs(y0),abs(y1))<=c['body_width_m']/2+.02):
            raise ValueError('Frame masks must stay within 2 cm of the configured chassis')
    if not 0 < c['cruise_mps'] <= c['max_wheel_mps'] <= 0.30:
        raise ValueError('Require cruise <= max wheel <= firmware limit 0.30 m/s')
    if not 0 <= c['navigation_min_inner_ratio'] <= .8:
        raise ValueError('Inside wheel ratio must be 0..0.8')
    if not 1. <= c['navigation_speed_reserve'] <= 2.:
        raise ValueError('Navigation speed reserve must be between 1.0 and 2.0')
    if c['navigation_accel_mps2'] > c['braking_mps2']:
        raise ValueError('Navigation acceleration must not exceed the configured braking bound')
    if c['telemetry_max_age_s'] > 0.30 or c['reaction_s'] < 0.65:
        raise ValueError('Keep telemetry age <= 0.30 s and reaction budget >= 0.65 s')
    if c['reaction_s'] < c['lidar_max_age_s']+.30:
        raise ValueError('Reaction budget must cover scan maximum age plus the 0.30 s firmware watchdog')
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
