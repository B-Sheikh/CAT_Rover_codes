"""LiDAR-only mapping/navigation using the existing ESP32 USB PWM interface."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import signal
import time

from checkpoint_mapping import save_checkpoint
from config import load_config
from lidar import Lidar, scan_usable
from lidar_navigation import LidarMission, UsbDrive
from serial_link import SerialLink, controller_link
from stations import StationConfirmation


def simulate(cfg, directory):
    """Closed-loop raycast test; only LiDAR scans reach the navigation algorithm."""
    import math
    import numpy as np
    from dataclasses import replace
    from simulate import scene_scan
    cfg = dict(cfg, lidar_angle_sign=1, operator_confirm_stations=False)
    mission = LidarMission(cfg)
    truth = (0., 0., 0.)
    rng = np.random.default_rng(7)
    obstacles = ((1., .35, .15),)
    minimum = float('inf')
    for step in range(4000):
        now = step*.1
        scan = scene_scan(truth, cfg, now, obstacles)
        points = np.asarray(scan.points)
        scan = replace(scan, points=tuple(map(tuple, points+rng.normal(0, .002, points.shape))))
        left, right = mission.step(scan, now, drive=True)
        if mission.complete:
            save_checkpoint(directory, step, mission.grid, mission.odom.pose,
                            mission.odom.pose, scan, mission.path, mission.odom.match)
            return {'complete': True, 'seconds': now, 'pose': mission.odom.pose,
                    'truth': truth, 'position_error_m': math.dist(truth[:2], mission.odom.pose[:2]),
                    'minimum_obstacle_clearance_m': minimum}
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
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--monitor', action='store_true', help='Map with LiDAR; do not open the motor controller')
    mode.add_argument('--arm', action='store_true', help='Start the configured autonomous waypoint mission')
    mode.add_argument('--simulate', action='store_true', help='Raycast simulation; opens no hardware')
    parser.add_argument('--maps', default='lidar_maps')
    args = parser.parse_args()
    cfg = load_config(args.config)
    if args.simulate:
        print(json.dumps(simulate(cfg, args.maps), indent=2))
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
                pwm = mission.step(scan, now, drive=args.arm)
                last_scan = scan
                # Planning/registration must not make an old scan appear fresh.
                send_time = time.monotonic()
                if not scan_usable(scan, cfg, send_time) or send_time-now > .20:
                    raise RuntimeError('Navigation processing exceeded freshness budget')
                if link:
                    drive.tick(link, link.get(), send_time, pwm)
                if mission.waiting:
                    confirmations.request(mission.waypoint, cfg['waypoint_names'][mission.waypoint])
                    if confirmations.poll(mission.waypoint):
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
                pkt = link.get() if not link.error else link.latest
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
