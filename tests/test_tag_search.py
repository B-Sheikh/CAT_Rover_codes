"""Finding the start tags by turning, and the calibration that drives itself."""
import json
import math
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
import test_static_landmarks as landmarks
from camera_autocal import StopLog, solve
from config import load_config
from lidar import Scan, StrayFilter
from tag_search import TagSearch, front_room, turn_room
from test_camera_autocal import Drive
from test_dig_mission import BODY_MASK, DigWorld, scan_past_body
import test_wheel_board_only as wheel_board
from test_wheel_board_only import WheelOnlyWorld, cast_room

BODY = {'body_length_m': .6, 'body_width_m': .5, 'track_width_m': .4}


class SelfDrive(WheelOnlyWorld, Drive):
    allow_reverse = True


class SelfDrivingCalibrationTests(unittest.TestCase):
    check_calibration = wheel_board.WheelBoardOnlyTests.check_calibration

    room = staticmethod(cast_room)
    obstacles = {}

    def configure(self, world, raw):
        world.path.write_text(json.dumps(raw))

    def world(self, pose, seed=3):
        for target in (patch.object(landmarks, 'convert_scan', scan_past_body),
                       patch.dict(scan_past_body.__kwdefaults__, thin=np.random.default_rng(seed))):
            target.start()
            self.addCleanup(target.stop)
        world = SelfDrive(self, **self.obstacles)
        reach = patch.object(landmarks, 'cast', lambda *args: self.room(*args, reach=8.))
        reach.start()
        self.addCleanup(reach.stop)
        raw = json.loads(world.path.read_text())
        raw.update(lidar_self_mask_enabled=True, lidar_frame_masks=[BODY_MASK], lidar_min_points=80, lidar_max_m=8.)
        self.configure(world, raw)
        world.cfg = load_config(world.path)
        world.control.camera_setup = world.control._camera_setup()
        world.control.keyboard.keyboard_reverse = True
        world.pose = pose
        world.frames.clear()
        with patch('camera_autocal.threading.Thread'):
            world.step()
            tags = {k: list(t['xyz']) for k, t in world.control.camera_setup['survey']['tags'].items()}
            world.send('camera_calibrate', drive=True, arena_survey={'tags': tags, 'tag_size_m': .2, 'verified': True})
        world.control.calibration.solver = lambda data: solve(json.loads(json.dumps(data)))
        for _ in range(20):
            world.step()
        world.send('arm', keys=[])
        return world, world.control.calibration

    def run_until(self, world, seconds, condition):
        for _ in range(round(seconds / .05)):
            world.step()
            if condition():
                return True
        return False

    def test_finds_the_tags_and_calibrates_from_any_heading(self):
        for heading in [float(os.environ['HEADING'])] if 'HEADING' in os.environ else [2.2]:
            world, calibration = self.world((1.75, 3.35, heading), seed=int(os.environ.get('SEED', 3)))
            begin, truth = world.clock[0], []
            self.run_until(world, float(os.environ.get('LIMIT', 420)), lambda: (len(truth) < len(calibration.recorder.stops) and truth.append(world.pose))
                           or calibration.done.is_set() or calibration.drive.error)
            print(f'\nheading {heading}: {world.clock[0]-begin:.0f} s, {len(calibration.recorder.stops)} stops, moved '
                  f'{math.dist(world.pose[:2], (1.75, 3.35)):.2f} m, {calibration.drive.error} {calibration.hint}')
            if 'DUMP' in os.environ:
                import pickle
                from camera_autocal import problem_data
                pickle.dump((problem_data(calibration.cfg, calibration.recorder.stops), truth), open(os.environ['DUMP'], 'wb'))
            self.check_calibration(world, calibration)
            self.assertLess(math.dist(world.pose[:2], (1.75, 3.35)), 1.)
            for _ in range(10):
                world.step()
            self.assertEqual(world.wheels.pwm, (0, 0))

    def test_mission_starts_with_the_fresh_calibration(self):
        world, calibration = self.world((1.75, 3.35, 2.2))
        self.run_until(world, 420, lambda: calibration.done.is_set())
        self.assertIsNotNone(calibration.result)
        world.keys = []
        world.send('stop', keys=[])
        for _ in range(20):
            world.step()
        self.assertEqual(world.control.camera_setup['blockers'], [])
        world.control.closing = None
        calibration.thread.is_alive.return_value = False
        world.send('camera_start', mission='rehearsal')
        begin, turning = world.clock[0], None
        mission = world.control.camera_mission
        done = self.run_until(world, 90, lambda: mission.circle_done or not world.control.camera_active)
        print(f'\nafter calibration: {world.clock[0]-begin:.0f} s, {mission.state}, {world.control.camera_notice}')
        self.assertTrue(done and world.control.camera_active, world.control.camera_notice)
        nav = world.control.camera_nav
        self.assertTrue(nav.localization.locked)
        self.assertLess(math.dist(nav.ekf.state[:2], world.pose[:2]), .15)

    def test_gives_up_after_one_full_turn_without_tags(self):
        world, calibration = self.world((1.75, 3.35, 0.))
        with patch.object(calibration.decoder, 'detect', return_value={}):
            self.assertTrue(self.run_until(world, 150, lambda: calibration.drive.error))
        self.assertIn('No AprilTag was found in a full turn', calibration.status(0)['error'])
        self.run_until(world, 1, lambda: False)
        self.assertEqual(world.wheels.pwm, (0, 0))

    def test_operator_key_and_stop_win_at_once(self):
        world, calibration = self.world((1.75, 3.35, 2.2))
        self.assertTrue(self.run_until(world, 30, lambda: any(world.wheels.pwm)))
        world.keys = ['w']
        self.run_until(world, 1, lambda: False)
        self.assertGreater(min(world.wheels.pwm), 0, 'W drives, not the calibration')
        world.keys = []
        world.send('stop', keys=[])
        self.run_until(world, 3, lambda: False)
        self.assertEqual(world.wheels.pwm, (0, 0))
        self.assertFalse(calibration.done.is_set(), 'the stops stay usable')


class RecordedStopTests(unittest.TestCase):
    def test_a_standing_rover_adds_no_stops_and_old_repeats_are_dropped(self):
        world = Drive(self)
        square = lambda s: [[100+s, 100], [150+s, 100], [150+s, 150], [100+s, 150]]
        log, cfg = StopLog(world.path), dict(world.cfg, lidar_odometry=True)
        leg = {k: [1] * 4 for k in ('path', 'net', 'ahead', 'side', 'driven')}
        log.save(cfg, [{'tags': {'0': square(s)}, 'leg': dict(leg, turn=0.)} for s in (0, .4, .2, 30, 30.5)])
        self.assertEqual([s['tags']['0'][0][0] for s in log.load(cfg)], [100, 130])


class StrayPointTests(unittest.TestCase):
    def test_single_flicker_is_dropped_but_a_thin_post_is_kept(self):
        wall = tuple((2., y / 20) for y in range(20))
        scan = lambda extra, t: Scan(wall + extra, t, 0., (), (t,) * (20 + len(extra)))
        steady = StrayFilter()
        shown = [len(steady(scan(((0., .5),) if i % 4 == 0 else (), i)).points) for i in range(12)]
        self.assertEqual(shown, [20] * 12)
        steady = StrayFilter()
        shown = [steady(scan(((.5 - .02 * i, 0.),), i)) for i in range(5)]     # approaching one thin post
        self.assertEqual([len(s.points) for s in shown], [20, 20, 21, 21, 21])
        self.assertEqual(len(shown[0].return_times), 20)
        self.assertEqual(len(StrayFilter()(scan(((.5, 0.), (.5, .03)), 0)).points), 22, 'two returns are an object')


class RoomTests(unittest.TestCase):
    def test_turning_and_front_room(self):
        self.assertTrue(turn_room([(.5, 0)], BODY, 1, True))
        self.assertFalse(turn_room([(.4, 0)], BODY, 1, True))
        self.assertFalse(turn_room([(0, .7)], BODY, 1, False), 'a swing to the left needs more room there')
        self.assertTrue(turn_room([(0, .7)], BODY, -1, False))
        self.assertAlmostEqual(front_room([(1., .1), (.5, .9)], BODY), .7)


class MissionSearchTests(unittest.TestCase):
    def play(self, heading, settings=None, seconds=400, **start):
        """Start clicked once; returns the world and how far it had turned before driving off."""
        world = DigWorld(self, dict({'rounds': 1}, **(settings or {})), start=(1.4, 4.0, heading))
        world.home = world.pose
        world.start('dig', **start)
        turned, last, begun = 0., world.pose[2], None
        for _ in range(round(seconds / .05)):
            world.step()
            mission = world.control.camera_mission
            if not mission.circle_done:
                turned += math.remainder(world.pose[2] - last, math.tau)
                last = world.pose[2]
                if begun is None and any(world.wheels.pwm):
                    begun = world.clock[0] - 100
            if not world.control.camera_active:
                break
        print(f'\nheading {heading}: {world.control.camera_notice}, {world.clock[0]-100:.0f} s, turned '
              f'{math.degrees(turned):.0f} deg from {begun:.1f} s, rounds {mission.rounds}, digs {len(world.digs)}, drops '
              f'{len(world.heaps)}, position error {world.worst_error:.2f} m, rocks {world.clearance:.2f} m, craters '
              f'{world.crater_gap:.2f} m, home {math.dist(world.pose[:2], mission.home[:2]) if mission.home else -1:.2f} m')
        self.assertGreater(abs(turned), math.radians(345))
        self.assertLess(begun, 6.)
        self.assertGreater(min(world.clearance, world.crater_gap, world.lowest_margin), 0.)
        return world, mission

    def test_full_circle_then_dig_and_drop_from_any_heading(self):
        for heading in [float(os.environ['HEADING'])] if 'HEADING' in os.environ else [2.4]:
            world, mission = self.play(heading)
            self.assertEqual(world.control.camera_notice, 'MISSION_COMPLETE')
            self.assertEqual((len(world.digs), len(world.heaps)), (1, 1))
            self.assertLess(math.dist(world.pose[:2], mission.home[:2]), .35)

    def test_full_circle_without_any_reverse(self):
        with patch.object(DigWorld, 'keyboard_reverse', False):
            world, mission = self.play(-1.)
        self.assertEqual(world.control.camera_notice, 'MISSION_COMPLETE')

    def test_as_many_rounds_as_the_time_allows_and_home_before_the_end(self):
        world, mission = self.play(0., {'rounds': 0}, duration_s=float(os.environ.get('LIMIT', 300)))
        self.assertEqual(world.control.camera_notice, 'MISSION_COMPLETE')
        self.assertGreaterEqual(mission.rounds, 2)
        self.assertEqual(len(world.heaps), mission.rounds)
        self.assertLess(math.dist(world.pose[:2], mission.home[:2]), .35)

    def test_tags_that_disagree_with_the_survey_are_named_as_the_cause(self):
        search = TagSearch(BODY, pivot=False)
        search.total, search.seen = 7., True
        with self.assertRaisesRegex(RuntimeError, 'do not agree with the entered tag'):
            search.begin_turn((0., 0., 0.), [], 0.)


if __name__ == '__main__':
    unittest.main()
