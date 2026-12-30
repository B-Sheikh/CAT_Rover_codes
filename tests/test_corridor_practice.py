"""The smaller practice course, in a corridor like the one the rover was scanned in."""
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
import test_tag_search as tag_search
from competition_arena import validate_zones
from config import load_config
from dig_mission import save_dig_settings, validate_dig_settings
from practice_arena import choose
from test_dig_mission import DigWorld
from test_wheel_board_only import OPEN_CAST

LENGTH, WIDTH = 6., 2.7
# Internal frame: y up from the right-hand wall. Stands behind the tags, railing posts, then boxes.
STANDS = ((.5, WIDTH + .10, .10), (-.10, WIDTH - .5, .10))
POSTS = tuple((x, WIDTH + .16, .12) for x in (-1.6, 1., 3.6, 6.2, 8.8))
BOXES = ((2.9, .02, .20), (3.5, WIDTH - .02, .20), (5.8, .05, .20))


def cast_corridor(origin, headings, obstacles, reach=8., luck=np.random.default_rng(4)):
    """Solid wall right, railing left that three rays in four miss, open behind, an end 9.5 m ahead."""
    origin = np.atleast_2d(origin)
    c, s = np.cos(headings), np.sin(headings)
    with np.errstate(divide='ignore', invalid='ignore'):
        right = np.where(s < -1e-9, (-.04 - origin[:, 1]) / s, np.inf)
        left = np.where((s > 1e-9) & (luck.random(len(s)) < .25), (WIDTH + .04 - origin[:, 1]) / s, np.inf)
        end = np.where(c > 1e-9, (9.5 - origin[:, 0]) / c, np.inf)
    best = np.minimum.reduce((right, left, end, OPEN_CAST(origin, headings, obstacles, 99.)))
    best = np.where(best <= reach, best, np.inf)
    # The real LiDAR throws a single point half a metre to the left in one scan of five.
    if luck.random() < .2:
        best[len(best) // 4] = .5
    return best


class CorridorWorld(DigWorld):
    def __init__(self, case, start=(1.6, 1.6, 0.), boxes=BOXES, rounds=1):
        super().__init__(case, dict(rounds=rounds), obstacles=STANDS + POSTS + boxes, start=start)
        reach = patch.object(landmarks, 'cast', cast_corridor)
        reach.start()
        case.addCleanup(reach.stop)
        choose(self.path, True, LENGTH, WIDTH)
        self.cfg = load_config(self.path)
        self.control.camera_setup = self.control._camera_setup()
        self.map_path = self.control.map_path
        self.lowest_margin = math.inf
        self.home = start[:2]


class CorridorMissionTests(unittest.TestCase):
    def play(self, name, mission='dig', seconds=590, **kwargs):
        world = CorridorWorld(self, **kwargs)
        world.start(mission)
        world.finish(seconds)
        world.report(name)
        self.assertEqual(world.control.camera_notice, 'MISSION_COMPLETE')
        self.assertGreater(world.clearance, 0.)
        self.assertGreater(world.lowest_margin, 0.)
        self.assertLess(world.worst_error, .30)
        self.assertLess(math.dist(world.pose[:2], world.control.camera_mission.home[:2]), .35)
        return world

    def test_dig_and_drop(self):
        heading = float(os.environ.get('HEADING', 0.))
        boxes = () if 'BARE' in os.environ else BOXES
        world = self.play(f'corridor {heading}', start=(1.6, float(os.environ.get('Y', 1.6)), heading),
                          boxes=boxes if 'BOXES' not in os.environ else eval(os.environ['BOXES']), rounds=int(os.environ.get('ROUNDS', 1)))
        self.assertEqual(world.map_path.name, 'saved_map_corridor.json')
        self.assertTrue(world.map_path.exists())
        self.assertFalse(world.path.with_name('saved_map.json').exists())
        spots = world.cfg['dig_mission']
        self.assertEqual(len(world.digs), len(world.heaps))
        for point in world.digs:
            self.assertGreaterEqual(point[0], LENGTH - 1.8)
        for point in world.heaps:
            self.assertLess(math.dist(point, spots['berm_xy']), .35)

    def test_bare_corridor_stops_before_the_position_slides(self):
        world = CorridorWorld(self, boxes=(), rounds=3)
        world.start()
        world.finish(300)
        world.report('bare corridor')
        self.assertLess(world.worst_error, .35)

    def test_rehearsal(self):
        world = self.play('rehearsal', mission='rehearsal', start=(1.6, 1.6, .5))
        self.assertEqual((world.digs, world.heaps), ([], []))


class CorridorCalibrationTests(unittest.TestCase):
    """One Start click in the corridor: calibration comes first."""
    room = staticmethod(cast_corridor)
    obstacles = {'obstacles': STANDS + POSTS + BOXES}
    world, run_until = tag_search.SelfDrivingCalibrationTests.world, tag_search.SelfDrivingCalibrationTests.run_until
    check_calibration = tag_search.SelfDrivingCalibrationTests.check_calibration

    def configure(self, world, raw):
        world.path.write_text(json.dumps(dict(raw, keyboard_reverse=True)))     # as on the rover
        choose(world.path, True, LENGTH, WIDTH)

    def test_calibrates_by_itself_then_fixes_the_position(self):
        start = 1.6, 1.6, float(os.environ.get('HEADING', 0.))
        world, calibration = self.world(start, seed=int(os.environ.get('SEED', 3)))
        begin = world.clock[0]
        self.run_until(world, 420, lambda: calibration.done.is_set() or calibration.drive.error)
        print(f'\ncorridor calibration {start[2]}: {world.clock[0]-begin:.0f} s, {len(calibration.recorder.stops)} stops, moved '
              f'{math.dist(world.pose[:2], start[:2]):.2f} m, {calibration.drive.error} {calibration.hint}')
        self.check_calibration(world, calibration)
        world.send('stop', keys=[])
        self.run_until(world, 1, lambda: False)
        world.control.closing = None
        calibration.thread.is_alive.return_value = False
        world.send('camera_start', mission='rehearsal')
        mission = world.control.camera_mission
        self.run_until(world, 90, lambda: mission.circle_done or not world.control.camera_active)
        print(f'after: {mission.state} {world.control.camera_notice}')
        self.assertTrue(world.control.camera_active, world.control.camera_notice)
        nav = world.control.camera_nav
        self.assertLess(math.dist(nav.ekf.state[:2], world.pose[:2]), .15)


class CorridorSettingsTests(unittest.TestCase):
    def test_switching_keeps_the_competition_settings(self):
        world = DigWorld(self)
        before = json.loads(world.path.read_text())
        for size in ((5.5, 2.6), (6., 2.7), (9., 5.)):
            choose(world.path, True, *size)
            cfg = load_config(world.path)
            validate_zones(cfg)
            settings = validate_dig_settings(cfg, cfg['dig_mission'])
            self.assertEqual((cfg['arena_width_m'], cfg['arena_height_m'], settings['craters']), (*size, []))
        save_dig_settings(world.path, dict(settings, dig_xy=[8., 2.4], lower_s=1.4))
        self.assertEqual(load_config(world.path)['dig_mission']['dig_xy'], [8., 2.4])
        choose(world.path, False)
        cfg = load_config(world.path)
        self.assertEqual((cfg['arena_width_m'], cfg['arena_height_m']), (9., 5.))
        self.assertEqual(cfg['dig_mission']['dig_xy'], load_config(Path(__file__).resolve().parents[1]
                         / 'raspberry_pi/config.example.json')['dig_mission']['dig_xy'])
        self.assertEqual(cfg['dig_mission']['craters'], before['dig_mission']['craters'])
        self.assertEqual(cfg['dig_mission']['lower_s'], 1.4, 'step times belong to the rover, not the course')
        for bad in ((5., 2.7), (6., 2.), (None, 'x')):
            with self.assertRaisesRegex(ValueError, 'corridor must be|must be'):
                choose(world.path, True, *(b if b is not None else 1. for b in bad))

    def test_page_operation(self):
        world = DigWorld(self)
        world.step()
        world.send_command('camera_arena', practice=True, length_m=6.5, width_m=2.8)
        self.assertEqual(world.control.camera_setup['arena_m'], [6.5, 2.8])
        self.assertEqual(world.control.map_path.name, 'saved_map_corridor.json')
        world.send_command('camera_arena', practice=False)
        self.assertEqual(world.control.camera_setup['arena_m'], [9., 5.])
        world.start()
        with self.assertRaisesRegex(ValueError, 'Stop and disarm'):
            world.send_command('camera_arena', practice=True)


if __name__ == '__main__':
    unittest.main()
