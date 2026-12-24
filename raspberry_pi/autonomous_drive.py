"""LiDAR-only mapping/navigation using the existing ESP32 USB PWM interface."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import signal
import time

from checkpoint_mapping import save_checkpoint
from config import load_config, validate
from lidar import Lidar, scan_usable
from lidar_navigation import LidarMission, UsbDrive
from serial_link import SerialLink, controller_link
from stations import StationConfirmation


def load_mission(cfg, path):
    """Load ordered stops in metres relative to the rover's starting pose."""
    stops = json.loads(Path(path).read_text())
    if not isinstance(stops, list) or not stops:
        raise ValueError('Mission must be a nonempty list of stops')
    points, names, kinds = [], [], []
    carrying = False
    for i, stop in enumerate(stops, 1):
        if not isinstance(stop, dict) or set(stop) != {'name', 'kind', 'x', 'y'}:
            raise ValueError(f'Stop {i} needs name, kind, x and y')
        kind = stop['kind']
        if kind not in ('waypoint', 'pickup', 'drop'):
            raise ValueError(f'Stop {i} kind must be waypoint, pickup or drop')
        if (kind == 'pickup' and carrying) or (kind == 'drop' and not carrying):
            raise ValueError(f'Stop {i} must alternate pickup and drop')
        if kind != 'waypoint':
            carrying = kind == 'pickup'
        point = [stop['x'], stop['y']]
        if any(type(value) not in (int, float) or not
               -cfg['map_size_m']/2 < value < cfg['map_size_m']/2 for value in point):
            raise ValueError(f'Stop {i} coordinates must be numbers inside the map')
        points.append(point)
        names.append(stop['name'])
        kinds.append(kind)
    if carrying:
        raise ValueError('Add a drop stop after the last pickup')
    result = dict(cfg, waypoints=points, waypoint_names=names,
                  operator_confirm_stations=True)
    validate(result)
    return result, kinds


def step_mission(mission, scan, now, drive, kinds):
    pwm = mission.step(scan, now, drive=drive)
    if mission.waiting and kinds and kinds[mission.waypoint] == 'waypoint':
        mission.confirm()
    return pwm


def simulate(cfg, directory, kinds=None):
    """Closed-loop raycast test; only LiDAR scans reach the navigation algorithm."""
    import math
    import numpy as np
    from dataclasses import replace
    from simulate import scene_scan
    # This ideal model has no friction, so it takes the fixed speed-to-PWM scale.
    cfg = dict(cfg, lidar_angle_sign=1, lidar_speed_control=False, operator_confirm_stations=bool(kinds))
    mission = LidarMission(cfg)
    truth = (0., 0., 0.)
    rng = np.random.default_rng(7)
    obstacles = ((1., .35, .15),)
    minimum = float('inf')
    station_events = []
    station_started = None
    for step in range(4000):
        now = step*.1
        scan = scene_scan(truth, cfg, now, obstacles)
        points = np.asarray(scan.points)
        scan = replace(scan, points=tuple(map(tuple, points+rng.normal(0, .002, points.shape))))
        left, right = step_mission(mission, scan, now, True, kinds)
        if mission.waiting:
            if left or right:
                raise RuntimeError('Simulation tried to drive during a station stop')
            if station_started is None:
                station_started = now
            elif now - station_started >= 1.0:
                index = mission.waypoint
                station_events.append({'kind': kinds[index], 'name': cfg['waypoint_names'][index],
                                       'stationary_seconds': round(now - station_started, 2)})
                mission.confirm()
                station_started = None
        if mission.complete:
            save_checkpoint(directory, step, mission.grid, mission.odom.pose,
                            mission.odom.pose, scan, mission.path, mission.odom.match)
            return {'complete': True, 'seconds': now, 'pose': mission.odom.pose,
                    'truth': truth, 'position_error_m': math.dist(truth[:2], mission.odom.pose[:2]),
                    'minimum_obstacle_clearance_m': minimum, 'simulated_stations': station_events}
        # Deliberately imperfect actuator scale; no ground truth/encoder feedback to planner.
        l = left/cfg['lidar_drive_max_pwm']*cfg['max_wheel_mps']*.92
        r = right/cfg['lidar_drive_max_pwm']*cfg['max_wheel_mps']*.97
        v, w = (l+r)/2, (r-l)/cfg['track_width_m']
        x, y, a = truth
        truth = (x+v*math.cos(a+w*.05)*.1, y+v*math.sin(a+w*.05)*.1, a+w*.1)
        clearance = math.hypot(truth[0]-1, truth[1]-.35)-.15
        minimum = min(minimum, clearance)
        if clearance < math.hypot(cfg['body_length_m'], cfg['body_width_m'])/2:
            raise RuntimeError('Simulation collision')
    raise RuntimeError(f'Simulation did not finish: {mission.state}, {mission.odom.pose}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=str(Path(__file__).with_name('config.example.json')))
    parser.add_argument('--mission', help='JSON list of ordered waypoint, pickup and drop stops')
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--monitor', action='store_true', help='Map with LiDAR; do not open the motor controller')
    mode.add_argument('--arm', action='store_true', help='Start the configured autonomous waypoint mission')
    mode.add_argument('--simulate', action='store_true', help='Raycast simulation; opens no hardware')
    parser.add_argument('--maps', default='lidar_maps')
    args = parser.parse_args()
    cfg = load_config(args.config)
    kinds = None
    if args.mission:
        try:
            cfg, kinds = load_mission(cfg, args.mission)
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
    if args.simulate:
        print(json.dumps(simulate(cfg, args.maps, kinds), indent=2))
        return
    if args.arm and not cfg['hardware_confirmed']:
        raise SystemExit('Set hardware_confirmed after verifying LiDAR orientation, body size and PWM/speed bounds.')
    if cfg['camera'] != 'none' or cfg['require_red_at_goal']:
        raise SystemExit('LiDAR-only navigation requires camera=none and require_red_at_goal=false.')
    running = True
    def stop(*_):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    mission = LidarMission(cfg)
    drive = UsbDrive()
    confirmations = StationConfirmation()
    last_saved = last_print = -float('inf')
    last_scan = None
    with ExitStack() as stack:
        # Register motor cleanup after LiDAR cleanup so it runs first.
        lidar = Lidar(cfg)
        stack.callback(lidar.close)
        link = controller_link(cfg, single_factory=SerialLink) if args.arm else None
        if link:
            stack.callback(link.close)
        directory = Path(args.maps)
        directory.mkdir(parents=True, exist_ok=True)
        log = stack.enter_context(open(directory/'mission.jsonl', 'a', buffering=1))
        started = time.monotonic()
        print('Waiting for LiDAR. Origin is current position; +X is operator forward. Ctrl+C stops.')
        failure = None
        try:
            while running:
                now = time.monotonic()
                scan = lidar.get()
                if mission.odom.previous is None and not scan_usable(scan, cfg, now):
                    if now-started > 8:
                        raise RuntimeError('No usable full-coverage LiDAR scans after 8 seconds')
                    time.sleep(.05)
                    continue
                pwm = step_mission(mission, scan, now, args.arm, kinds)
                last_scan = scan
                # Planning/registration must not make an old scan appear fresh.
                send_time = time.monotonic()
                if not scan_usable(scan, cfg, send_time) or send_time-now > .20:
                    raise RuntimeError('Navigation processing exceeded freshness budget')
                if link:
                    packet = link.get()
                    if mission.waiting or mission.complete:
                        if packet is None or not 0 <= time.monotonic()-packet.received <= .25:
                            raise RuntimeError('Station stop could not be verified: stale ESP32 telemetry')
                        if packet.mode == 3:
                            link.request_mode(packet, 0)
                        drive = UsbDrive()
                    else:
                        drive.tick(link, packet, time.monotonic(), pwm)
                if mission.waiting:
                    if packet and packet.mode == 0:
                        name = cfg['waypoint_names'][mission.waypoint]
                        if kinds:
                            name = f'{name} ({kinds[mission.waypoint]})'
                        confirmations.request(mission.waypoint, name)
                    if packet and packet.mode == 0 and confirmations.poll(mission.waypoint):
                        mission.confirm()
                if now-last_print >= .5:
                    row = {'t': now, 'state': mission.state, 'pose': mission.odom.pose,
                           'wheel_pwm': pwm, 'waypoint': mission.waypoint,
                           'scan_points': len(scan.points), 'scan_match': mission.odom.match}
                    line = json.dumps(row)
                    print(line)
                    log.write(line+'\n')
                    last_print = now
                if now-last_saved > 5 or mission.complete:
                    save_checkpoint(directory, int(now*1000), mission.grid, mission.odom.pose,
                                    mission.odom.pose, scan, mission.path, mission.odom.match)
                    last_saved = now
                if mission.complete:
                    print('Waypoints complete. Rover stopped.')
                    break
                time.sleep(max(0, .05-(time.monotonic()-now)))
        except Exception as exc:
            failure = str(exc)
            raise
        finally:
            if link:
                # Stop before disk writes or LiDAR worker shutdown. Never override radio MANUAL.
                try:
                    pkt = link.get()
                except (OSError, RuntimeError):
                    pkt = link.latest
                if pkt and pkt.mode == 3:
                    try:
                        link.send_keyboard(pkt)
                        link.request_mode(pkt, 0)
                    except Exception:
                        pass  # Firmware command watchdog remains active.
            if failure:
                log.write(json.dumps({'t': time.monotonic(), 'state': 'FAULT',
                                      'error': failure, 'pose': mission.odom.pose})+'\n')
            if last_scan:
                save_checkpoint(directory, int(time.monotonic()*1000), mission.grid,
                                mission.odom.pose, mission.odom.pose, last_scan,
                                mission.path, mission.odom.match)


if __name__ == '__main__':
    main()
