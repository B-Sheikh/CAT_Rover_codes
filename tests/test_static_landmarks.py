"""Drift correction and speed on open ground with static obstacles."""
import math
from dataclasses import replace
from pathlib import Path
import random
import sys
import unittest

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
from lidar import Scan, StrayFilter, convert_scan
from static_map import StaticMap, wrap
from test_open_space_navigation import World

OBSTACLES = ((3.2, 3.9, .15), (4.6, 1.5, .2), (6., 4.2, .15), (6.4, 2.2, .12), (2.6, .7, .2), (8.6, .5, .15), (.4, 2.9, .12))


def cast(origin, headings, obstacles, reach=6.):
    """Distance to the nearest cylinder along each ray; infinity when nothing is hit."""
    direction = np.stack((np.cos(headings), np.sin(headings)), 1)
    best = np.full(len(headings), np.inf)
    for x, y, radius in obstacles:
        offset = np.atleast_2d(origin) - (x, y)
        b = (offset * direction).sum(axis=1)
        disc = b*b - ((offset**2).sum(axis=1) - radius**2)
        distance = -b - np.sqrt(np.maximum(disc, 0.))
        hit = (disc >= 0) & (distance > 0)
        best[hit] = np.minimum(best[hit], distance[hit])
    return np.where(best <= reach, best, np.inf)


class ObstacleWorld(World):
    """The rendered-tag world plus a rotating 7 Hz LiDAR and a miscalibrated drive."""
    def __init__(self, case, obstacles=OBSTACLES, wheel_scale=1.06, gyro_bias=.004, **kwargs):
        self.obstacles, self.wheel_scale, self.gyro_bias = obstacles, wheel_scale, gyro_bias
        self.history, self.noise, self.next_scan = [], np.random.default_rng(5), 0.
        self.steady = StrayFilter()
        self.clearance, self.errors = math.inf, []
        super().__init__(case, **kwargs)

    def sense(self):
        super().sense()
        now = self.clock[0]
        self.history.append((now, *self.pose))
        self.history = self.history[-12:]
        # Drift the test must remove: wheels over-read and the gyro bias has moved
        # since it was calibrated at the start.
        if self.ticks % 2 == 0:
            encoder = lambda metres: round(-metres * self.wheel_scale / (math.pi * .12) * 600) & 0xffffffff
            counts = (encoder(self.travel[0]),) * 2 + (encoder(self.travel[1]),) * 2
            extra = self.gyro_bias if self.ticks > 200 else 0.
            self.excavator.latest = replace(self.excavator.latest, counts=counts,
                imu_yaw_rate_radps=self.excavator.latest.imu_yaw_rate_radps + extra)
        if now >= self.next_scan:
            self.next_scan = now + .14
            start = now - .15
            stamps = start + np.arange(240) / 240 * .14
            times = [h[0] for h in self.history]
            x, y, yaw = (np.interp(stamps, times, [h[i] for h in self.history]) for i in (1, 2, 3))
            beam = np.arange(240) / 240 * 2 * math.pi
            ahead = self.cfg['lidar_x_m']
            x, y = x + ahead * np.cos(yaw), y + ahead * np.sin(yaw)
            ranges = cast(np.stack((x, y), 1), yaw + beam, self.obstacles)
            ranges += self.noise.normal(0, .01, 240)
            raw = [(15, math.degrees(b) * self.cfg['lidar_angle_sign'], r * 1000 if math.isfinite(r) else 0.)
                   for b, r in zip(beam, ranges)]
            keep = [i for i, item in enumerate(raw) if item[2] > 0]
            self.current = self.steady(convert_scan([raw[i] for i in keep], self.cfg, start, [stamps[i] for i in keep]))
        self.lidar.get.return_value = self.current

    def step(self):
        status = super().step()
        x, y, yaw = self.pose
        for ox, oy, radius in self.obstacles:
            dx, dy = ox - x, oy - y
            bx, by = math.cos(yaw)*dx + math.sin(yaw)*dy, -math.sin(yaw)*dx + math.cos(yaw)*dy
            gap = math.hypot(max(0., abs(bx) - self.cfg['body_length_m']/2), max(0., abs(by) - self.cfg['body_width_m']/2))
            self.clearance = min(self.clearance, gap - radius)
        nav = self.control.camera_nav
        if nav and nav.localization.locked:
            self.errors.append(math.dist(nav.ekf.state[:2], self.pose[:2]))
        return status


class StaticMapTests(unittest.TestCase):
    def scan(self, pose, seed=0, obstacles=OBSTACLES):
        beam = np.arange(360) * math.pi / 180
        ranges = cast(pose[:2], beam + pose[2], obstacles)
        hit = np.isfinite(ranges)
        ranges = ranges[hit] + np.random.default_rng(seed).normal(0, .01, hit.sum())
        return np.stack((ranges*np.cos(beam[hit]), ranges*np.sin(beam[hit])), 1)

    def test_drifted_pose_is_pulled_back_to_first_sighting(self):
        world, tight = StaticMap(), np.diag((.02**2, .02**2, .01**2))
        for i in range(12):
            world.add(self.scan((1.4 + i*.1, 2.5, 0.), i), (1.4 + i*.1, 2.5, 0.), tight, stamp=i)
        truth = (2., 2.6, .1)
        drifted = (2.15, 2.48, .16)
        fix = world.match(self.scan(truth, 99), drifted, np.diag((.15**2, .15**2, .06**2)))
        self.assertIsNotNone(fix)
        self.assertLess(math.dist(fix['pose'][:2], truth[:2]), .04)
        self.assertLess(abs(wrap(fix['pose'][2] - truth[2])), .015)

    def test_single_wall_does_not_invent_position_along_it(self):
        world = StaticMap()
        wall = np.stack((np.linspace(-3, 3, 200), np.full(200, 1.5)), 1)
        for i in range(4):
            world.add(wall, (0., 0., 0.), stamp=i)
        fix = world.match(wall[40:160] - (0., .05), (0., 0., 0.), np.diag((.1**2, .1**2, .05**2)))
        self.assertAlmostEqual(fix['pose'][1], .05, delta=.01)
        self.assertGreater(fix['noise'][0, 0], .3**2)
        self.assertLess(fix['noise'][1, 1], .03**2)

    def test_unrelated_surroundings_are_rejected(self):
        world = StaticMap()
        for i in range(4):
            world.add(self.scan((3., 2.5, 0.), i), (3., 2.5, 0.), stamp=i)
        other = self.scan((3., 2.5, 0.), 9, ((3.7, 3.2, .3), (2.2, 1.9, .3), (3.4, 1.6, .25)))
        self.assertIsNone(world.match(other, (3., 2.5, 0.), np.diag((.1**2, .1**2, .05**2))))


def tour(case, corrected=True, **kwargs):
    world = ObstacleWorld(case, **kwargs)
    world.start()
    if not corrected:
        world.control.camera_nav.drift = None
    for _ in range(8400):
        world.step()
        if not world.control.camera_active:
            break
    print(f'\nLiDAR correction {"on" if corrected else "off"}: {world.control.camera_notice}, {world.clock[0]-100:.0f} s, '
          f'worst error {max(world.errors, default=9):.2f} m, mean {np.mean(world.errors or [9]):.2f} m, '
          f'closest obstacle {world.clearance:.2f} m, boundary {world.lowest_margin:.2f} m')
    return world


class ObstacleTourTests(unittest.TestCase):
    def test_tour_with_bad_odometry_stays_accurate_and_quick(self):
        world = tour(self)
        self.assertEqual(world.control.camera_notice, 'ROUTE_COMPLETE')
        self.assertLess(max(world.errors), .15)
        self.assertGreater(world.clearance, 0.)
        self.assertGreater(world.lowest_margin, 0.)
        self.assertLess(world.clock[0] - 100, 110)


def lidar_laps(settings, seconds=150, friction=75, gain=.0045, turn=.7):
    """LiDAR map mode in a 5 x 5 m room; motors need 75/255 before they turn."""
    from config import load_config
    from lidar_navigation import LidarMission, ScanTrackingError
    from simulate import scene_scan
    root = Path(__file__).resolve().parents[1] / 'raspberry_pi'
    cfg = load_config(root / 'config.dual.example.json')
    cfg.update(settings, lidar_angle_sign=1, operator_confirm_stations=False, lidar_self_mask_enabled=True,
               waypoints=[[1.6, 0.], [1.6, 1.6], [0., 1.6], [0., 0.]] * 2, waypoint_names=['p'] * 8)
    holds = 0
    mission, noise = LidarMission(cfg), np.random.default_rng(3)
    pose, speed, pwm, history, worst, now = (0., 0., 0.), [0., 0.], (0, 0), [], 0., 0.
    for tick in range(round(seconds / .01)):
        now = tick * .01
        for i in (0, 1):
            goal = math.copysign(max(0, abs(pwm[i]) - friction) * gain, pwm[i])
            speed[i] += (goal - speed[i]) * .1
        v, w = sum(speed) / 2, turn * (speed[1] - speed[0]) / cfg['track_width_m']
        x, y, yaw = pose
        pose = x + v*math.cos(yaw)*.01, y + v*math.sin(yaw)*.01, yaw + w*.01
        history = (history + [(now, *pose)])[-20:]
        if tick < 20 or tick % 14:
            continue
        # One revolution: each return is seen from where the rover was at that instant.
        start, points, stamps = now - .14, [], []
        for part in range(14):
            then = min(history, key=lambda h: abs(h[0] - start - part*.01))
            view = scene_scan(then[1:], cfg, start, [(.8, .8, .15)]).points
            angle = [math.atan2(b, a) % (2*math.pi) for a, b in view]
            chosen = [p for p, a in zip(view, angle) if part <= a / (2*math.pi) * 14 < part + 1]
            points += chosen
            stamps += [start + part*.01] * len(chosen)
        points = np.array(points) * (1 + noise.normal(0, .004, (len(points), 1)))
        scan = Scan(tuple(map(tuple, points.tolist())), start, 1., (), tuple(stamps))
        try:
            pwm = mission.step(scan, now, True)
        except ScanTrackingError:
            # The mapping worker holds zero output and tries the next revolution.
            pwm = (0, 0)
            mission.motion.reset()
            holds += 1
            continue
        except RuntimeError as exc:
            print(f'\nstopped at {now:.1f} s: {exc}; true speed {v:.3f} m/s {w:.3f} rad/s, pwm {pwm}, '
                  f'measured {mission.odom.v:.3f} {mission.odom.w:.3f}, pose {pose}, estimate {mission.odom.pose}')
            break
        # The published pose belongs to the start of the revolution.
        then = min(history, key=lambda h: abs(h[0] - start))
        worst = max(worst, math.dist(then[1:3], mission.odom.pose[:2]))
        if mission.complete:
            break
    print(f'\nLiDAR mode: complete={mission.complete}, waypoint {mission.waypoint}, {now:.0f} s, worst error {worst:.3f} m, {holds} holds')
    return mission, now, worst


class LidarModeTests(unittest.TestCase):
    def test_two_laps_do_not_accumulate_drift(self):
        mission, seconds, worst = lidar_laps({})
        self.assertTrue(mission.complete)
        self.assertLess(worst, .06)
        self.assertLess(seconds, 100)

    def test_stronger_motors_are_held_to_the_requested_speed(self):
        mission, seconds, worst = lidar_laps({}, 90, friction=40, gain=.007, turn=1.)
        self.assertTrue(mission.complete)
        self.assertLess(worst, .06)

    def test_stop_forgets_boosted_power(self):
        from config import load_config
        from wheel_speed import WheelSpeedPwm
        drive = WheelSpeedPwm(load_config(Path(__file__).resolve().parents[1] / 'raspberry_pi/config.dual.example.json'))
        first = drive.step((.1, .1), (0., 0.), 0.)
        for i in range(1, 15):
            boosted = drive.step((.1, .1), (0., 0.), i*.1)
        self.assertGreater(boosted[0], first[0])
        self.assertEqual(drive.step((.1, .1), (0., 0.), 5.), first)


if __name__ == '__main__':
    if 'laps' in sys.argv:
        lidar_laps(dict(cruise_mps=.12, max_wheel_mps=.25, max_yaw_radps=.5, lidar_drive_max_pwm=64,
                        lidar_speed_control=False), 60)
    elif 'compare' in sys.argv:
        case = unittest.TestCase()
        tour(case, 'off' not in sys.argv)
    else:
        unittest.main()
