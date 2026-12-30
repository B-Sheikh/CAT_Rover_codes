"""Single Pi configuration, validated before any hardware is opened."""
import json
import math
from pathlib import Path


def _camera_numbers(c):
    names=('camera_latency_s','camera_exposure','tag_size_m','tag_max_range_m','slip_threshold_m')
    # Outdoors the camera may use automatic exposure (null).
    if c.get('open_space_mode') is True and c['assumed_samples'].get('camera_exposure') is None:
        return tuple(name for name in names if name!='camera_exposure')
    return names


def camera_navigation_ready(c, *, route_only=False):
    """Require measured camera, tag, IMU, LiDAR and arena data before arming."""
    s=c.get('assumed_samples')
    if (not isinstance(s,dict) or c.get('hardware_confirmed') is not True
            or c.get('calibration_confirmed') is not True
            or c.get('measurement_status')!='CONFIRMED'
            or c.get('competition_mode') is not True or c.get('controller_layout')!='dual'
            or c.get('lidar_odometry') is not True and s.get('imu_confirmed') is not True
            or s.get('camera_mount') not in ('fixed_rear','pan_servo')):
        return False
    if s.get('pan_servo_enabled', False) and s.get('camera_mount') != 'pan_servo':
        return False
    open_space=c.get('open_space_mode') is True
    if c.get('camera')!='usb' or not open_space and c.get('lidar_mode')!='pitched':
        return False
    try:
        from competition_arena import validate_zones, validate_marker_positions, berm_bounds, numbers
        validate_zones(c)
        if not route_only:
            berm_bounds(c)
            if not numbers(c['competition_dump_offset_m'], 2):
                return False
        width,height=s['webcam_width_px'],s['webcam_height_px']
        if type(width) is not int or type(height) is not int or width<=0 or height<=0:return False
        from camera_capture import load_calibration
        load_calibration(s['camera_calibration_path'],(width,height))
        numeric=_camera_numbers(c)
        if any(type(s.get(k)) not in (int,float) or not math.isfinite(s[k]) for k in numeric):return False
        if not 0<=s['camera_latency_s']<.5 or s['tag_size_m']<=0 or not 0<s['tag_max_range_m']<=c['lidar_max_m']:
            return False
        if not .005<=s['slip_threshold_m']<=.20 or not 5<=s['webcam_fps']<=60:return False
        if s.get('camera_mount') == 'pan_servo':
            from pan_servo import validate_pan_servo_config, resolve_pan_extrinsics
            validate_pan_servo_config(s)
            resolve_pan_extrinsics(s)
        else:
            extr=s.get('camera_extrinsics')
            keys=('x_m','y_m','z_m','roll_rad','pitch_rad','yaw_rad')
            if not isinstance(extr,dict) or any(type(extr.get(k)) not in (int,float) or not math.isfinite(extr[k]) for k in keys):return False
        validate_marker_positions(c, s['tag_map'], s['tag_size_m'])
        if type(s.get('imu_yaw_sign', 1)) is not int or s.get('imu_yaw_sign', 1) not in (-1, 1): return False
        if not open_space and (type(s.get('lidar_mount_height_m')) not in (int,float)
                or type(s.get('lidar_pitch_deg')) not in (int,float)
                or s['lidar_mount_height_m']<=0 or not 0<s['lidar_pitch_deg']<60):return False
        return True
    except (OSError,ValueError,TypeError,KeyError):
        return False


def camera_navigation_blockers(c, *, route_only=False):
    """Return actionable reasons why a measured camera mission cannot start."""
    s=c.get('assumed_samples')
    if not isinstance(s,dict):
        return ['assumed_samples must contain measured hardware data']
    blockers=[]
    for key,label in (('hardware_confirmed','hardware commissioning'),
                      ('calibration_confirmed','Pi calibration')):
        if c.get(key) is not True:blockers.append(f'{label} is not confirmed')
    if c.get('measurement_status')!='CONFIRMED':
        blockers.append(f'measurement_status is {c.get("measurement_status", "missing")!r}, expected CONFIRMED')
    if c.get('competition_mode') is not True:blockers.append('competition_mode is disabled')
    if c.get('controller_layout')!='dual':
        blockers.append(f'controller_layout is {c.get("controller_layout", "missing")!r}; AprilTag navigation requires role 1 wheel drive plus role 2 encoder/IMU telemetry, even with excavator outputs unused')
    if c.get('lidar_odometry') is not True and s.get('imu_confirmed') is not True:blockers.append('IMU calibration is not confirmed')
    if s.get('camera_mount') not in ('fixed_rear','pan_servo'):blockers.append('camera_mount must be fixed_rear or pan_servo')
    if s.get('pan_servo_enabled', False) and s.get('camera_mount') != 'pan_servo':
        blockers.append('pan_servo_enabled requires camera_mount to be pan_servo')
    if c.get('camera')!='usb':blockers.append('camera must be configured as USB')
    open_space=c.get('open_space_mode') is True
    if not open_space and c.get('lidar_mode')!='pitched':blockers.append('LiDAR must be configured with its measured pitched mount')

    from competition_arena import validate_zones,validate_marker_positions,berm_bounds,numbers
    try:validate_zones(c)
    except (ValueError,TypeError,KeyError) as exc:blockers.append(f'arena zones: {exc}')
    if not route_only:
        try:berm_bounds(c)
        except (ValueError,TypeError,KeyError) as exc:blockers.append(f'arena survey: {exc}')
        if not numbers(c.get('competition_dump_offset_m'),2):
            blockers.append('measured competition_dump_offset_m is missing')

    width,height=s.get('webcam_width_px'),s.get('webcam_height_px')
    if type(width) is not int or type(height) is not int or width<=0 or height<=0:
        blockers.append('measured webcam_width_px and webcam_height_px are missing')
    calibration_path=s.get('camera_calibration_path')
    if not isinstance(calibration_path,str) or calibration_path in ('','MEASURE'):
        blockers.append('camera_calibration_path does not name a measured calibration file')
    elif type(width) is int and type(height) is int and width>0 and height>0:
        try:
            from camera_capture import load_calibration
            load_calibration(calibration_path,(width,height))
        except (OSError,ValueError,TypeError) as exc:
            blockers.append(f'camera calibration: {exc}')
    numeric=_camera_numbers(c)
    missing=[name for name in numeric if type(s.get(name)) not in (int,float)
             or not math.isfinite(s.get(name))]
    if missing:blockers.append('measured camera/tag values are missing: '+', '.join(missing))
    if s.get('camera_mount') == 'pan_servo':
        try:
            from pan_servo import validate_pan_servo_config, resolve_pan_extrinsics
            validate_pan_servo_config(s)
            resolve_pan_extrinsics(s)
        except (ValueError,TypeError,KeyError) as exc:
            blockers.append(f'pan servo: {exc}')
    else:
        extr=s.get('camera_extrinsics')
        extr_keys=('x_m','y_m','z_m','roll_rad','pitch_rad','yaw_rad')
        if not isinstance(extr,dict) or any(type(extr.get(k)) not in (int,float)
                                            or not math.isfinite(extr[k]) for k in extr_keys):
            blockers.append('measured camera_extrinsics are incomplete')
    try:validate_marker_positions(c,s.get('tag_map',[]),s.get('tag_size_m'))
    except (ValueError,TypeError,KeyError) as exc:blockers.append(f'AprilTag survey: {exc}')

    height_m,pitch=s.get('lidar_mount_height_m'),s.get('lidar_pitch_deg')
    if not open_space and (type(height_m) not in (int,float) or type(pitch) not in (int,float)
            or height_m<=0 or not 0<pitch<60):
        blockers.append('measured LiDAR mount height and pitch are missing')
    if not route_only:
        recipe=c.get('competition_recipe')
        try:
            from excavation_cycle import validate_recipe,validate_drop_recipe
            validate_recipe(recipe)
            validate_drop_recipe(recipe)
        except (ValueError,TypeError,KeyError) as exc:
            blockers.append(f'verified excavation/drop recipe: {exc}')
    return blockers


def load_config(path):
    defaults = json.loads(Path(__file__).with_name('config.example.json').read_text())
    supplied = json.loads(Path(path).read_text())
    if set(supplied) - set(defaults):
        raise ValueError(f'Unknown settings: {set(supplied) - set(defaults)}')
    zones = defaults['arena_zones_rulebook']
    if isinstance(supplied.get('arena_zones_rulebook'), dict):
        supplied['arena_zones_rulebook'] = dict(zones, **supplied['arena_zones_rulebook'])
    if isinstance(supplied.get('assumed_samples'), dict):
        supplied['assumed_samples'] = dict(defaults['assumed_samples'], **supplied['assumed_samples'])
    defaults.update(supplied)
    if defaults['forward_only'] is True:
        defaults['navigation_allow_reverse'] = False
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
    run_limit = c['competition_run_limit_s']
    if type(run_limit) not in (int, float) or run_limit <= 0:
        raise ValueError('competition_run_limit_s must be a positive number')
    if not isinstance(c['competition_tag_offsets'], dict) or not isinstance(c['competition_recipe'], dict):
        raise ValueError('Competition offsets and implement recipe must be objects')
    if not isinstance(c.get('camera_test_mode', False), bool):
        raise ValueError('camera_test_mode must be boolean')
    if not isinstance(c['open_space_mode'], bool):
        raise ValueError('open_space_mode must be boolean')
    for key in ('forward_only', 'keyboard_reverse', 'lidar_odometry'):
        if not isinstance(c[key], bool):
            raise ValueError(f'{key} must be boolean')
        if c[key] and c['competition_mode'] and c['camera_drive'] != 'usb_pwm':
            raise ValueError(f'{key} requires camera_drive usb_pwm')
    if c['camera_drive'] not in ('firmware_auto', 'usb_pwm'):
        raise ValueError('camera_drive must be firmware_auto or usb_pwm')
    low, high = c['camera_drive_min_pwm'], c['camera_drive_max_pwm']
    if type(low) is not int or type(high) is not int or not 0 <= low < high <= 255:
        raise ValueError('Require 0 <= camera_drive_min_pwm < camera_drive_max_pwm <= 255')
    if len(c['encoder_sign']) != 4 or any(type(v) is not int or v not in (-1, 1) for v in c['encoder_sign']):
        raise ValueError('encoder_sign needs four values of 1 or -1 in FL, RL, FR, RR order')
    for key in ('camera_position_std_limit_m', 'zone_tour_position_std_limit_m'):
        if not 0 < c[key] <= .5:
            raise ValueError(f'{key} must be above 0 and at most 0.5 m')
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
    if not isinstance(c['navigation_smooth_turns'],bool):
        raise ValueError('navigation_smooth_turns must be boolean')
    tp=c['navigation_turn_penalty']
    if type(tp) not in (int,float) or not .05<=tp<=2.0:
        raise ValueError('navigation_turn_penalty must be in 0.05..2.0')
    samples=c.get('assumed_samples')
    if isinstance(samples,dict):
        pan_enabled=samples.get('pan_servo_enabled',False)
        if not isinstance(pan_enabled,bool):
            raise ValueError('pan_servo_enabled must be boolean')
        if pan_enabled and samples.get('camera_mount')!='pan_servo':
            raise ValueError('pan_servo_enabled requires camera_mount pan_servo')
        if samples.get('camera_mount')=='pan_servo' or pan_enabled:
            from pan_servo import validate_pan_servo_config
            validate_pan_servo_config(samples)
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
    # Firmware AUTO is limited to 0.30 m/s. USB PWM drive is measured and limited on the Pi.
    fastest = 0.30 if c['camera_drive'] == 'firmware_auto' else 0.45
    if not 0 < c['cruise_mps'] <= c['max_wheel_mps'] <= fastest:
        raise ValueError(f'Require cruise <= max wheel <= {fastest:.2f} m/s for {c["camera_drive"]}')
    if not isinstance(c['lidar_speed_control'], bool):
        raise ValueError('lidar_speed_control must be boolean')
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
