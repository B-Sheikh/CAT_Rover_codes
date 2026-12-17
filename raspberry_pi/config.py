"""Single Pi configuration, validated before any hardware is opened."""
import json
import math
from pathlib import Path


def autonomy_ready(c):
    """Fail-closed competition gate; sample or incomplete profiles never arm."""
    samples=c.get('assumed_samples')
    if not isinstance(samples,dict):return False
    if c.get('hardware_confirmed') is not True:return False
    if c.get('calibration_confirmed') is not True:return False
    if c.get('measurement_status')!='CONFIRMED':return False
    if c.get('lidar_mode')!='pitched':return False
    if c.get('competition_mode') is not True:return False
    if c.get('controller_layout')!='dual':return False
    # Competition localization depends on an onboard gyro and surveyed visual
    # references. Keep the gate closed until these measured inputs are explicit.
    if samples.get('imu_confirmed') is not True:return False
    if samples.get('camera_mount')!='fixed_rear':return False
    calibration_path=samples.get('camera_calibration_path')
    if not isinstance(calibration_path,str) or calibration_path in ('','MEASURE'):return False
    for key in ('webcam_width_px','webcam_height_px'):
        if type(samples.get(key)) is not int or samples[key]<=0:return False
    try:
        from camera_capture import load_calibration
        load_calibration(calibration_path,
                         (samples['webcam_width_px'],samples['webcam_height_px']))
    except (OSError,ValueError,TypeError,KeyError,json.JSONDecodeError):
        return False
    for key in ('camera_latency_s','camera_exposure','tag_size_m','tag_max_range_m',
                'lidar_mount_height_m','lidar_pitch_deg'):
        value=samples.get(key)
        if type(value) not in (int,float) or not math.isfinite(value):return False
    # Tag fixes older than the mission's 0.5 s freshness window cannot safely
    # authorize dump alignment; require latency headroom for capture/processing.
    if (not 0<=samples['camera_latency_s']<.5 or samples['tag_size_m']<=0
            or not 0<samples['tag_max_range_m']<=c['lidar_max_m']):return False
    if samples['tag_max_range_m']<3.5:
        waypoint=samples.get('tag_reacquisition_waypoint_rulebook')
        if (not isinstance(waypoint,list) or len(waypoint)!=2
                or any(type(v) not in (int,float) or not math.isfinite(v) for v in waypoint)
                or not (0<=waypoint[0]<=c['arena_width_m']
                        and 0<=waypoint[1]<=c['arena_height_m'])):return False
    if type(samples.get('webcam_fps')) is not int or not 5<=samples['webcam_fps']<=60:return False
    if samples['lidar_mount_height_m']<=0 or not 0<samples['lidar_pitch_deg']<60:return False
    slip_limit=samples.get('slip_threshold_m')
    if type(slip_limit) not in (int,float) or not math.isfinite(slip_limit) or not .005<=slip_limit<=.20:return False
    extrinsics=samples.get('camera_extrinsics')
    if not isinstance(extrinsics,dict) or any(type(extrinsics.get(k)) not in (int,float)
            or not math.isfinite(extrinsics[k]) for k in ('x_m','y_m','z_m','roll_rad','pitch_rad','yaw_rad')):
        return False
    tags=samples.get('tag_map')
    required_tag=('id','x_rulebook','y_rulebook','z_m','roll_rad','pitch_rad','yaw_internal_rad')
    if not isinstance(tags,list) or not tags:return False
    if any(not isinstance(tag,dict) or any(k not in tag for k in required_tag) for tag in tags):return False
    if any(type(tag['id']) is not int or not 0<=tag['id']<=586 for tag in tags):return False
    if any(not (0<=tag['x_rulebook']<=c['arena_width_m']
                and 0<=tag['y_rulebook']<=c['arena_height_m'] and tag['z_m']>=0)
           for tag in tags):return False
    if len({tag['id'] for tag in tags})!=len(tags):return False
    if any(type(tag[k]) not in (int,float) or not math.isfinite(tag[k])
           for tag in tags for k in required_tag if k!='id'):return False
    stops=samples.get('mission_stops_rulebook')
    if not isinstance(stops,list) or not stops:return False
    if any(not isinstance(stop,dict) or stop.get('kind') not in ('waypoint','pickup','drop')
           or any(type(stop.get(k)) not in (int,float) or not math.isfinite(stop[k]) for k in ('x','y'))
           for stop in stops):return False
    if any('heading_cw_rad' in stop and (type(stop['heading_cw_rad']) not in (int,float)
           or not math.isfinite(stop['heading_cw_rad'])) for stop in stops):return False
    try:
        from hands_free_mission import MissionStop,validate_stops
        validate_stops([MissionStop(s['kind'],s['x'],s['y']) for s in stops])
    except (ValueError,KeyError,TypeError):return False
    if not any(s['kind']=='pickup' for s in stops) or not any(s['kind']=='drop' for s in stops):return False
    if any(s['kind']=='pickup' and s['x']<c['arena_zones_rulebook']['excavation_x_min'] for s in stops):
        return False
    if any(not (0<=s['x']<=c['arena_width_m'] and 0<=s['y']<=c['arena_height_m'])
           for s in stops):return False
    timings=samples.get('actuator_times_s')
    timed_states=('APPROACH','ALIGN','BUCKET_POSITIONING','PENETRATION','SCOOP','LIFT','DUMP','RESET')
    if not isinstance(timings,dict) or any(type(timings.get(k)) not in (int,float)
            or not math.isfinite(timings[k]) or timings[k]<=0 for k in timed_states):return False
    if samples.get('require_hx711') is not True:return False
    scale=samples.get('hx711_scale_kg_per_count')
    if type(scale) not in (int,float) or not math.isfinite(scale) or scale<=0:return False
    load_min,empty_max=samples.get('load_min_kg'),samples.get('empty_max_kg')
    if any(type(v) not in (int,float) or not math.isfinite(v) for v in (load_min,empty_max)):
        return False
    if load_min<=empty_max or empty_max<0:return False
    return True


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
    if type(c['competition_mode']) is not bool or type(c['calibration_confirmed']) is not bool:
        raise ValueError('Competition and calibration gates must be boolean')
    if c['measurement_status'] not in ('MEASURE', 'CONFIRMED'):
        raise ValueError('measurement_status must be MEASURE or CONFIRMED')
    if c['lidar_mode'] not in ('level', 'pitched'):
        raise ValueError('lidar_mode must be level or pitched')
    if c['arena_width_m'] <= 0 or c['arena_height_m'] <= 0 or c['competition_run_limit_s'] <= 0:
        raise ValueError('Arena dimensions and competition run limit must be positive')
    zones=c['arena_zones_rulebook'];start=zones['start']
    if not (0 <= start['x_min'] < start['x_max'] <= c['arena_width_m']
            and 0 <= start['y_min'] < start['y_max'] <= c['arena_height_m']
            and 0 <= zones['excavation_x_min'] <= c['arena_width_m']):
        raise ValueError('Invalid rulebook arena zones')
    if not isinstance(c['assumed_samples'], dict):
        raise ValueError('assumed_samples must be an object')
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
