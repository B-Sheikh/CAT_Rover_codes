"""Full task on the competition map: tags, dig, carry, drop, rounds and a saved map."""
import json
import math
import os
from dataclasses import replace
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
import test_static_landmarks as landmarks
from config import load_config
from dig_mission import DIG_STEPS, DigMission, validate_dig_settings
from dual_serial_link import DualSerialLink
from lidar import convert_scan
from test_open_space_navigation import Board
from test_wheel_board_only import WheelOnlyWorld, cast_room

# Read off the competition drawing: X right and Y down from the top-left corner, metres.
ROCKS = ((2.83, .78), (5.48, .49), (.37, 2.69), (5.20, 3.49), (3.61, 3.96), (3.13, 4.42), (7.06, .97), (8.59, .59), (6.94, 4.50))
CRATERS = [[4.18, .49, .5], [4.10, 2.88, .5], [8.47, 2.74, .5]]
OBSTACLES = tuple((x, 5 - y, .15) for x, y in ROCKS)
BERM = (1.36, 4.12)


class ArmBoard(Board):
    """Role 2 with a boom and bucket that move at fixed rates while commanded."""
    boom, bucket = 1., 1.       # 1 raised / 1 open
    failed = False

    def send_keyboard(self, packet, left=0, right=0, boom=0, bucket=0, implements=False):
        if self.failed or self.latest.mode != 3:
            return
        self.last_command = self.clock[0]
        armed = bool(implements)
        if (boom or bucket) and not self.latest.implements_armed:
            raise AssertionError('Actuator command before the board reported armed')
        self.latest = replace(self.latest, implements_armed=armed, boom_output_pwm=boom, bucket_output_pwm=bucket)

    def move(self, dt):
        self.boom = min(1., max(0., self.boom - self.latest.boom_output_pwm / 255 * dt / .95))
        self.bucket = min(1., max(0., self.bucket - self.latest.bucket_output_pwm / 255 * dt / 3.2))


# Measured on the rover, 30 Dec 2026: its own parts block these directions (degrees, left
# positive) at these distances. The furthest reach 31.5 cm behind the LiDAR.
BODY_BLOCKS = ((99, 106, .14), (106, 111, .145), (111, 121, .20), (144, 149, .29), (149, 155, .31),
               (162, 164, .327), (164, 202, .23), (202, 210, .28), (210, 230, .18), (230, 245, .24), (245, 263, .15))
BODY_MASK = [-.35, -.25, 0., .25]


def scan_past_body(raw, cfg, start, stamps, *, thin=np.random.default_rng(8)):
    """What the mounted LiDAR reports: its own rover behind it, and some rays lost."""
    items, times = [], []
    for (quality, degrees, mm), stamp in zip(raw, stamps):
        side = degrees * cfg['lidar_angle_sign'] % 360
        own = next((r for a, b, r in BODY_BLOCKS if a <= side < b), None)
        if own is None and thin.random() < .25:
            continue
        items.append((quality, degrees, mm if own is None else own * 1000))
        times.append(stamp)
    return convert_scan(items, cfg, start, times)


class DigWorld(WheelOnlyWorld):
    """The drawing's arena, both boards, sand picked up and dropped by the bucket."""
    reach = .6
    keyboard_reverse = True     # as on the rover

    def __init__(self, case, settings=None, obstacles=OBSTACLES, start=(1.4, 4.1, 0.), saved=None, **kwargs):
        super().__init__(case, obstacles=obstacles, start=start, deaf=False, **kwargs)
        raw = json.loads(self.path.read_text())
        blocked = patch.object(landmarks, 'convert_scan', scan_past_body)
        blocked.start()
        case.addCleanup(blocked.stop)
        raw.update(lidar_self_mask_enabled=True, lidar_frame_masks=[BODY_MASK], lidar_min_points=80, lidar_max_m=8.)
        raw['keyboard_reverse'] = self.keyboard_reverse
        raw['fixed_map'] = os.environ.get('FIXED', '1') == '1'
        raw['dig_mission'] = dict({'rounds': 1, 'craters': CRATERS}, **(settings or {}))
        self.path.write_text(json.dumps(raw))
        self.cfg = load_config(self.path)
        reach = patch.object(landmarks, 'cast', lambda *args: cast_room(*args, reach=self.cfg['lidar_max_m']))
        reach.start()
        case.addCleanup(reach.stop)
        self.map_path = self.path.with_name('saved_map.json')
        if saved:
            self.map_path.write_text(saved)
        self.control.camera_setup = self.control._camera_setup()
        self.arm = ArmBoard(2, self.clock[0])
        self.arm.latest = self.excavator.latest
        self.excavator = self.arm
        self.arm.clock = self.clock
        boards = iter((self.wheels, self.arm))
        self.link = DualSerialLink('/w', '/a', link_factory=lambda _: next(boards), clock=lambda: self.clock[0])
        self.loaded, self.digs, self.heaps, self.events = False, [], [], []
        self.crater_gap = math.inf
        self.visited = []

    def send_command(self, op, **data):
        self.seq = getattr(self, 'seq', 1) + 1
        self.control.accept(dict(data, op=op, session='test', seq=self.seq, stamp=self.clock[0]))

    def start(self, mission='dig', **data):
        for _ in range(3):
            WheelOnlyWorld.step(self)
        self.send_command('camera_start', mission=mission, **data)
        nav = self.control.camera_nav
        if nav:     # threads are replaced in the simulator, so save at once
            original = nav.save_map
            nav.save_map = lambda wait=True: original(wait=True)

    def bucket_at(self):
        x, y, yaw = self.pose
        reach = self.reach + self.cfg['lidar_x_m']
        return x + reach*math.cos(yaw), self.cfg['arena_height_m'] - (y + reach*math.sin(yaw))

    def sense(self):
        super().sense()
        arm = getattr(self, 'arm', None)
        if arm and arm.boom < .8 and self.current and self.current.points:
            # A lowered boom hides what is behind it.
            points = np.array(self.current.points)
            ahead = np.abs(np.arctan2(points[:, 1], points[:, 0])) < .3
            points[ahead] = points[ahead] / np.hypot(*points[ahead].T)[:, None] * .42
            self.current = replace(self.current, points=tuple(map(tuple, points.tolist())))
            self.lidar.get.return_value = self.current

    def step(self):
        before = self.arm.bucket
        self.arm.move(.05)
        if self.arm.latest.implements_armed and max(map(abs, self.speed)) > .02:
            raise AssertionError('Boom or bucket enabled while driving')
        if max(self.wheels.pwm) and self.arm.boom < .9:
            raise AssertionError('Driving with the boom down')
        if not self.loaded and self.arm.boom < .1 and before > .1 >= self.arm.bucket:
            self.loaded = True
            self.digs.append(self.bucket_at())
        if self.loaded and self.arm.bucket > .5:
            self.loaded = False
            self.heaps.append(self.bucket_at())
        status = super().step()
        x, y, yaw = self.pose
        for cx, cy, size in self.cfg['dig_mission']['craters']:
            dx, dy = cx - x, (self.cfg['arena_height_m'] - cy) - y
            bx, by = math.cos(yaw)*dx + math.sin(yaw)*dy, -math.sin(yaw)*dx + math.cos(yaw)*dy
            gap = math.hypot(max(0., abs(bx) - self.cfg['body_length_m']/2), max(0., abs(by) - self.cfg['body_width_m']/2))
            self.crater_gap = min(self.crater_gap, gap - size/2)
        return status

    def finish(self, seconds=580):
        for _ in range(round(seconds / .05)):
            self.step()
            if not self.control.camera_active:
                break
        return self.control.camera_notice

    def report(self, name):
        nav_message = self.control.map_notice
        print(f'\n{name}: {self.control.camera_notice}, {self.clock[0]-100:.0f} s, digs {[tuple(round(v, 2) for v in p) for p in self.digs]}, '
              f'drops {[tuple(round(v, 2) for v in p) for p in self.heaps]}, rock clearance {self.clearance:.2f} m, crater clearance '
              f'{self.crater_gap:.2f} m, edge {self.lowest_margin:.2f} m, worst position error {self.worst_error:.2f} m, '
              f'home {math.dist(self.pose[:2], self.home):.2f} m, slowest cycle {1000*self.slowest:.0f} ms; {nav_message}', flush=True)


class DigMissionTests(unittest.TestCase):
    def play(self, name, rounds=1, start=(1.4, 4.1, 0.), mission='dig', **kwargs):
        world = DigWorld(self, dict(rounds=rounds, **kwargs.pop('settings', {})), start=start, **kwargs)
        world.home = start[:2]
        world.start(mission)
        world.finish()
        world.report(name)
        self.check(world, rounds, mission)
        return world

    def check(self, world, rounds, mission='dig'):
        self.assertEqual(world.control.camera_notice, 'MISSION_COMPLETE')
        self.assertGreater(world.clearance, 0.)
        self.assertGreater(world.crater_gap, 0.)
        self.assertGreater(world.lowest_margin, 0.)
        self.assertLess(world.worst_error, .35)
        self.assertLess(math.dist(world.pose[:2], world.home), .35)
        self.assertFalse(world.arm.latest.implements_armed)
        if mission != 'dig':
            self.assertEqual((world.digs, world.heaps), ([], []))
            return
        self.assertEqual((len(world.digs), len(world.heaps)), (rounds, rounds))
        for x, y in world.digs:
            self.assertGreaterEqual(x, 7.5, 'Digging is only allowed in the excavation zone')
        for x, y in world.heaps:
            self.assertLess(abs(x - BERM[0]), .625, 'Dropped outside the berm target')
            self.assertLess(abs(y - BERM[1]), .45, 'Dropped outside the berm target')

    def test_one_round_facing_the_course(self):
        self.play('one round')

    def test_one_round_starting_toward_the_wall(self):
        self.play('starting toward the wall', start=(1., 3.8, -1.2))

    def test_three_rounds_dig_in_different_places(self):
        world = self.play('three rounds', rounds=3, start=(1.2, 4., -.7))
        for i, a in enumerate(world.digs):
            for b in world.digs[i+1:]:
                self.assertGreater(math.dist(a, b), .25)

    def test_saved_map_is_reused_and_a_moved_rock_is_still_avoided(self):
        first = self.play('mapping run')
        self.assertTrue(first.map_path.exists())
        saved = first.map_path.read_text()
        moved = tuple((o[0]-.5, o[1]-.45, .15) if i == 3 else o for i, o in enumerate(OBSTACLES))
        second = self.play('saved map, moved rock', start=(1.3, 4.2, -.3), obstacles=moved, saved=saved)
        self.assertIn('Using the saved map', second.control.map_notice)

    def test_rehearsal_never_moves_the_boom(self):
        self.play('rehearsal', mission='rehearsal')


class DigFailureTests(unittest.TestCase):
    def test_own_body_behind_the_lidar_is_never_an_obstacle(self):
        cfg = dict(json.loads((Path(__file__).resolve().parents[1] / 'raspberry_pi/config.example.json').read_text()),
                   lidar_self_mask_enabled=True, lidar_angle_sign=-1, lidar_yaw_deg=0,
                   lidar_x_m=0., lidar_y_m=0., body_length_m=.6, body_width_m=.5, margin_m=.05)
        own = [(15, -(a + b) / 2 % 360, r * 1000) for a, b, r in BODY_BLOCKS]
        for angle, metres in ((162, .3275), (163.4, .3249)):    # the rear parts that showed up on the map
            own.append((15, -angle % 360, metres * 1000))
        outside = [(15, 0., 450.), (15, 90., 450.), (15, 180., 450.), (15, 270., 450.), (15, 0., 330.)]
        plain = convert_scan(own + outside, dict(cfg, lidar_frame_masks=[]), 0.)
        self.assertGreater(len(plain.points), len(outside), 'the old outline let the body through')
        scan = convert_scan(own + outside, dict(cfg, lidar_frame_masks=[BODY_MASK]), 0.)
        self.assertEqual(len(scan.points), len(outside), 'everything outside the body still counts')
        self.assertEqual(len(scan.frame_points), len(own))

    def test_lidar_sees_rocks_in_every_direction(self):
        # Rocks all around, checked in every beam direction, standing and driving.
        start = (4.5, 2.5, .3)
        ring = [(start[0] + 1.3*math.cos(a), start[1] + 1.3*math.sin(a), .12)
                for a in np.arange(12) / 12 * math.tau]
        world = DigWorld(self, dict(craters=[]), obstacles=ring)
        world.start()
        nav = world.control.camera_nav
        while nav.state and not nav.localization.locked:
            world.step()
        mapper = nav.navigator.mapper
        for v in (0., .25):
            scan = world.current
            begin = scan.received
            ekf = SimpleNamespace(stamp=begin, state=(*start, 0.), position_std=.03,
                                  trajectory=lambda: ((begin-.14, begin), ((start[0]-.14*v, *start[1:]), start)))
            beams = np.arange(240) / 240 * math.tau
            ranges = landmarks.cast(start[:2], beams + start[2], ring)
            hit = np.isfinite(ranges)
            scan = replace(scan, points=tuple(zip(ranges[hit]*np.cos(beams[hit]), ranges[hit]*np.sin(beams[hit]))),
                           return_times=tuple(begin + beams[hit]/math.tau*.18), received=begin + .001*v)
            mapper.grid.occupied[:] = False
            mapper.last_scan_received = None
            mapper.update(ekf, scan)
            for x, y, _ in ring:
                cx, cy = mapper.grid.cell(x, y)
                self.assertTrue(mapper.grid.occupied[cy-2:cy+3, cx-2:cx+3].any(), f'Rock at {x:.1f}, {y:.1f} not seen')
            self.assertGreater(len(mapper.latest_scan.points), .95 * hit.sum())

    def until(self, world, condition, seconds=200):
        for _ in range(round(seconds / .05)):
            world.step()
            if condition():
                return
            self.assertTrue(world.control.camera_active, world.control.camera_notice)
        self.fail('Condition never reached')

    def test_lidar_lost_on_the_way_keeps_the_map_for_the_next_run(self):
        from lidar import LidarLost
        world = DigWorld(self)
        world.start()
        self.until(world, lambda: world.pose[0] > 5.)
        shown = world.step()['sensors']     # the panel next to the camera
        self.assertEqual((shown.get('error'), shown['fresh'], shown['lidar']['source'], shown['lidar']['ok']),
                         (None, True, 'mission', True))
        self.assertTrue(any(shown['wheel_pwm']))
        world.lidar.get.side_effect = LidarLost('LiDAR failed: unplugged')
        for _ in range(4):
            super(DigWorld, world).step()
        self.assertTrue(world.control.camera_active, 'it waits for the LiDAR to come back')
        self.assertEqual(world.wheels.pwm, (0, 0))
        self.assertTrue(world.map_path.exists(), 'the map up to here must be on disk')
        again = DigWorld(self, saved=world.map_path.read_text())
        again.start()
        self.until(again, lambda: 'Using the saved map' in again.control.camera_nav.map_message)

    def test_excavator_lost_while_digging_stops_the_motors_and_waits(self):
        world = DigWorld(self)
        world.start()
        self.until(world, lambda: world.arm.latest.boom_output_pwm)
        world.arm.failed = True
        with patch.object(world.arm, 'get', return_value=world.arm.latest):
            for _ in range(20):
                world.control.tick(world.link, None, world.clock[0])
                world.clock[0] += .05
        self.assertTrue(world.control.camera_active)
        self.assertEqual(world.control.camera_mission.state, 'WAITING_FOR_ESP32')
        self.assertEqual(world.wheels.pwm, (0, 0))

    def test_force_stop_while_digging(self):
        world = DigWorld(self)
        world.start()
        self.until(world, lambda: world.arm.latest.bucket_output_pwm)
        world.send_command('camera_stop')
        for _ in range(4):
            super(WheelOnlyWorld, world).step()
        self.assertFalse(world.control.camera_active)
        self.assertEqual(world.wheels.pwm, (0, 0))
        self.assertEqual(world.arm.latest.mode, 0)

    def test_needs_the_excavator_board_and_valid_places(self):
        world = DigWorld(self)
        world.arm.latest = replace(world.arm.latest, implements_enabled=False)
        with self.assertRaisesRegex(ValueError, 'excavator ESP32'):
            world.start()
        for bad, message in (({'dig_xy': [6., 3.]}, 'excavation zone'), ({'berm_xy': [1.9, 4.1]}, 'berm target'),
                             ({'dig_xy': [8.4, 2.8]}, 'too close to the crater'), ({'rounds': -1}, 'Rounds'),
                             ({'lower_s': 40}, 'Lower time'), ({'reach_m': .1}, 'Bucket distance'), ({'x': 1}, 'Unknown')):
            with self.assertRaisesRegex(ValueError, message):
                validate_dig_settings(world.cfg, bad)


if __name__ == '__main__':
    unittest.main()
