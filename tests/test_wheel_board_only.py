"""AprilTag tour on the wheel ESP32 alone: no reverse, encoders, gyro or role 2."""
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
import test_static_landmarks as landmarks
from config import camera_navigation_blockers, load_config
from keyboard_drive import KeyboardControl, forward_mix
from lidar_wheels import LidarWheels, lidar_motion_config
from motion_control import SmoothFollower
from protocol import Telemetry
from test_camera_autocal import Drive, solve_here
from test_open_space_navigation import FX, MOUNT

ROOM = (-1.2, -1., 10.3, 6.1)
OPEN_CAST = landmarks.cast


def cast_room(origin, headings, obstacles, reach=6.):
    """Static objects inside a room whose walls stand outside the arena."""
    origin = np.atleast_2d(origin)
    c, s = np.cos(headings), np.sin(headings)
    with np.errstate(divide='ignore'):
        along_x = np.where(c > 0, ROOM[2] - origin[:, 0], ROOM[0] - origin[:, 0]) / c
        along_y = np.where(s > 0, ROOM[3] - origin[:, 1], ROOM[1] - origin[:, 1]) / s
    wall = np.minimum(np.where(np.abs(c) > 1e-9, along_x, np.inf), np.where(np.abs(s) > 1e-9, along_y, np.inf))
    best = np.minimum(wall, OPEN_CAST(origin, headings, obstacles, 99.))
    return np.where(best <= reach, best, np.inf)


class WheelOnlyWorld(landmarks.ObstacleWorld):
    def __init__(self, case, **kwargs):
        target = patch.object(landmarks, 'cast', cast_room)
        target.start()
        case.addCleanup(target.stop)
        self.slowest = 0.
        super().__init__(case, **kwargs)
        raw = json.loads(self.path.read_text())
        raw.update(forward_only=True, lidar_odometry=True)
        raw['assumed_samples']['imu_confirmed'] = False
        self.path.write_text(json.dumps(raw))
        self.cfg = load_config(self.path)
        self.link = self.wheels  # the dashboard opens a plain link when role 2 is absent
        self.control.keyboard.forward_only = True
        self.control.camera_setup = self.control._camera_setup()

    def step(self):
        begin = time.perf_counter()
        status = super().step()
        self.slowest = max(self.slowest, time.perf_counter() - begin)
        if min(self.wheels.pwm) < 0:
            raise AssertionError(f'Reverse commanded: {self.wheels.pwm}')
        return status


class PushedWorld(WheelOnlyWorld):
    """Motor power off: the operator pushes the rover by hand."""
    push = (0., 0.)

    def step(self):
        v, w = self.push
        x, y, yaw = self.pose
        self.pose = x + v*math.cos(yaw)*.05, y + v*math.sin(yaw)*.05, yaw + w*.05
        return super().step()


class WheelBoardOnlyTests(unittest.TestCase):
    def tour(self, start, **kwargs):
        world = WheelOnlyWorld(self, start=start, **kwargs)
        self.assertEqual(camera_navigation_blockers(world.cfg, route_only=True), [])
        reached, last = {}, None
        world.start()
        for _ in range(round(500 / .05)):
            world.step()
            mission = world.control.camera_mission
            if not world.control.camera_active:
                break
            if mission.home:
                if last and last[0] != mission.leg_index:
                    reached[last[2]] = math.dist(last[1], world.pose[:2])
                last = mission.leg_index, mission.goal, mission.leg
        notice = world.control.camera_notice
        print(f'\nfrom {start}: {notice}, {world.clock[0]-100:.0f} s, zone errors '
              f'{ {k: round(v, 2) for k, v in reached.items()} }, home error {math.dist(world.pose[:2], start[:2]):.2f} m, worst position '
              f'error {world.worst_error:.2f} m, clearance {world.clearance:.2f} m, boundary {world.lowest_margin:.2f} m, '
              f'slowest cycle {1000*world.slowest:.0f} ms, pose {[round(v, 2) for v in world.pose]}')
        self.assertEqual(notice, 'ROUTE_COMPLETE')
        self.assertLess(max(reached['excavation'], reached['dump'], math.dist(world.pose[:2], start[:2])), .35)
        self.assertGreater(world.clearance, 0.)
        self.assertGreater(world.lowest_margin, 0.)
        self.assertLess(world.worst_error, .25)

    def test_tour_facing_the_course(self):
        self.tour((1.4, 4.3, 0.))

    def test_tour_starting_sideways(self):
        self.tour((1.2, 4., -.7))

    def test_tour_starting_close_to_the_wall(self):
        self.tour((1., 3.8, -1.2))

    def test_tour_without_obstacles(self):
        self.tour((1.3, 4.2, -.3), obstacles=((20., 20., .1),))

    def test_lost_surroundings_stop_the_rover(self):
        world = WheelOnlyWorld(self)
        world.start()
        for _ in range(500):
            world.step()
            if world.pose[0] > 2.2:
                break
        self.assertGreater(world.pose[0], 2.2)
        with patch.object(landmarks, 'cast', lambda origin, headings, *_: np.full(len(headings), np.inf)):
            for _ in range(12):
                world.step()
            self.assertEqual(world.wheels.pwm, (0, 0), 'braked while searching')
            for _ in range(90):
                world.step()
        self.assertFalse(world.control.camera_active)
        self.assertRegex(world.control.camera_notice, 'LiDAR|tracking')
        self.assertEqual(world.wheels.pwm, (0, 0))

    def test_calibration_by_pushing_with_motor_power_off(self):
        world = type('Pushed', (PushedWorld, Drive), {})(self)
        with patch('camera_autocal.threading.Thread'):
            world.step()
            tags = {k: list(t['xyz']) for k, t in world.control.camera_setup['survey']['tags'].items()}
            world.send('camera_calibrate', arena_survey={'tags': tags, 'tag_size_m': .2, 'verified': True})
        calibration = world.control.calibration
        calibration.solver = solve_here
        for _ in range(40):
            world.step()
        for v, w in ((0., .35), (0., -.7), (-.35, 0.), (0., .5), (0., .3), (.3, 0.), (0., -.4), (0., -.35),
                     (-.2, .4), (0., .35), (.35, 0.), (0., -.5)) * 3:
            world.push = v, w
            for _ in range(18):
                world.step()
            world.push = 0., 0.
            for _ in range(10):
                world.step()
            self.wait_recorded(world, calibration)
            if calibration.done.is_set():
                break
        self.check_calibration(world, calibration)

    def wait_recorded(self, world, calibration):
        """The page tells the operator to wait for "Recorded"."""
        for _ in range(80):
            if calibration.recorder.recorded_here or calibration.done.is_set():
                break
            world.step()

    def check_calibration(self, world, calibration):
        print('\ncalibration:', calibration.status(0))
        self.assertIsNotNone(calibration.result)
        mount = calibration.result['camera_extrinsics']
        self.assertLess(abs(calibration.result['camera_matrix'][0][0] / FX - 1), .03)
        for key in ('x_m', 'y_m', 'z_m'):
            self.assertLess(abs(mount[key] - MOUNT[key]), .04, key)
        saved = json.loads(world.path.read_text())
        self.assertEqual(saved['counts_per_rev'], [900] * 4, 'encoder settings must survive')
        self.assertEqual(camera_navigation_blockers(load_config(world.path), route_only=True), [])

    def test_map_mode_drives_laps_without_reverse(self):
        from lidar_navigation import LidarMission
        original, lowest = LidarMission.motor_pwm, [0.]
        def motor_pwm(mission, left, right, now):
            lowest[0] = min(lowest[0], left, right)
            return original(mission, left, right, now)
        with patch.object(LidarMission, 'motor_pwm', motor_pwm):
            mission, _, worst = landmarks.lidar_laps(dict(forward_only=True, navigation_allow_reverse=False,
                                                          lidar_speed_control=True), seconds=170)
        self.assertGreaterEqual(lowest[0], 0.)
        self.assertGreaterEqual(mission.waypoint, 4, 'One full lap')
        self.assertLess(worst, .15)

    def test_real_keyboard_loop_stops_on_s(self):
        world = WheelOnlyWorld(self)
        world.step()
        sent = []
        def send(op, keys):
            sent.append(op)
            world.control.accept({'op': op, 'session': 'k', 'seq': len(sent), 'stamp': world.clock[0], 'keys': keys})
        send('arm', [])
        for keys, expected in (([], (0, 0)), (['s'], (0, 0)), (['q'], (0, 200)), (['e'], (200, 0)), (['w'], (200, 200))):
            for _ in range(8):
                send('state', keys)
                status = world.step()
            self.assertEqual(world.wheels.pwm, expected, keys)
            self.assertEqual(status['reverse_refused'], keys == ['s'])

    def test_every_key_with_the_dashboard_start_options(self):
        # scripts/start_dashboard.sh always passes --arc-steering, which shapes the wheels differently.
        world = WheelOnlyWorld(self)
        world.control.keyboard.arc_steering = True
        world.control.keyboard.turn_effort = 112
        world.step()
        sent = []
        def send(op, keys):
            sent.append(op)
            world.control.accept({'op': op, 'session': 'k', 'seq': len(sent), 'stamp': world.clock[0], 'keys': list(keys)})
        send('arm', '')
        for keys, expected in (('', (0, 0)), ('w', (200, 200)), ('q', (0, 200)), ('e', (200, 0)), ('', (0, 0)),
                               ('q', (0, 200)), ('', (0, 0)), ('e', (200, 0)), ('s', (0, 0)),
                               ('a', (88, 200)), ('d', (200, 88)), ('wa', (88, 200)), ('ws', (0, 0))):
            for _ in range(12):
                send('state', keys)
                world.step()
            self.assertEqual(world.wheels.pwm, expected, keys)

    def test_keyboard_reverse_moves_only_s_backward(self):
        for arc in (True, False):
            keyboard = KeyboardControl(200, turn_effort=112, arc_steering=arc)
            keyboard.forward_only = keyboard.keyboard_reverse = True
            keyboard.armed, keyboard.owner, keyboard.armed_at = True, 'k', 100.
            sent, now, ms = [], 100., 0
            link = SimpleNamespace(send_keyboard=lambda p, l=0, r=0, *a: sent.append((l, r)), request_mode=lambda *a: None)
            def hold(keys, ticks=20):
                nonlocal now, ms
                for _ in range(ticks):
                    now, ms = now+.05, ms+50
                    keyboard.keys, keyboard.last_input = set(keys), now
                    keyboard.tick(link, Telemetry(ms, 1, 3, 0, (0,)*4, (0,)*4, now), now)
                return sent[-1]
            hold('')
            for keys, sign in (('w', (1, 1)), ('s', (-1, -1)), ('q', (0, 1)), ('s', (-1, -1)), ('e', (1, 0)),
                               ('sa', (-1, -1)), ('sd', (-1, -1)), ('sq', (0, 0)), ('ws', (0, 0)), ('', (0, 0))):
                self.assertEqual(tuple((v > 0)-(v < 0) for v in hold(keys)), sign, (arc, keys))
            if not arc:
                continue  # the ESP32 alone inserts the pause here (REVERSAL_PAUSE_MS)
            for before, after in (('w', 's'), ('s', 'w')):
                hold(before)
                start = len(sent)
                hold(after)
                self.assertIn((0, 0), sent[start:start+2], 'power removed before changing direction')

    def test_keyboard_never_reverses(self):
        self.assertEqual(forward_mix({'s'}, (-200, -200)), (0, 0))
        self.assertEqual(forward_mix({'q'}, (-200, 200)), (0, 200))
        self.assertEqual(forward_mix({'e'}, (200, -200)), (200, 0))
        self.assertEqual(forward_mix({'w', 'a'}, (88, 200)), (88, 200))
        self.assertFalse(KeyboardControl().forward_only)

    def test_follower_reaches_goals_all_around_without_reverse(self):
        cfg = load_config(Path(__file__).resolve().parents[1] / 'raspberry_pi/config.dual.example.json')
        cfg.update(forward_only=True, navigation_allow_reverse=False)
        for radius in (.25, .4, .8, 2.):
            for bearing in range(0, 360, 30):
                goal = radius*math.cos(math.radians(bearing)), radius*math.sin(math.radians(bearing))
                follower, pose, now = SmoothFollower(), (0., 0., 0.), 0.
                for _ in range(900):
                    distance = math.dist(pose[:2], goal)
                    if distance <= cfg['goal_tolerance_m']:
                        break
                    l, r = follower.command(pose, [pose[:2], goal], cfg, now, distance)
                    follower.commit(l, r, cfg)
                    self.assertGreaterEqual(min(l, r), 0.)
                    v, w = (l+r)/2, (r-l)/cfg['track_width_m']
                    pose = pose[0]+v*math.cos(pose[2])*.05, pose[1]+v*math.sin(pose[2])*.05, pose[2]+w*.05
                    now += .05
                self.assertLessEqual(math.dist(pose[:2], goal), cfg['goal_tolerance_m'], (radius, bearing))


if __name__ == '__main__':
    unittest.main()
