"""Missions on approximate values: small tags, a guessed camera, tags put down by eye."""
import copy
import json
import math
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
import test_open_space_navigation as open_space
from config import load_config
from rough_start import RoughStart, wall_direction
from test_corridor_practice import CorridorWorld
from test_dig_mission import DigWorld
from test_open_space_navigation import CAMERA

SIZE = .083


def approximate(world, sign, camera_deg=2., focal=.05, tag_deg=8., shift=.05, tag1=(0., .28)):
    """Give the rover wrong values; `world.cfg`, which draws the pictures, keeps the true ones."""
    raw = json.loads(world.path.read_text())
    samples = raw['assumed_samples']
    samples['tag_size_m'] = SIZE
    samples['tag_max_range_m'] = 2.2
    true = copy.deepcopy(samples)
    mount = samples['camera_extrinsics']
    mount['yaw_rad'] += math.radians(camera_deg) * sign
    mount['roll_rad'] -= math.radians(1.) * sign
    mount['x_m'] += .05 * sign
    mount['y_m'] += .02 * sign
    lens = Path(world.path).with_name('rough_lens.json')
    matrix = np.array(CAMERA['camera_matrix'], float)
    matrix[0, 0] *= 1 + focal * sign
    matrix[1, 1] *= 1 + focal * sign
    lens.write_text(json.dumps(dict(CAMERA, camera_matrix=matrix.tolist())))
    samples['camera_calibration_path'] = str(lens)
    raw['rough_start'] = True
    world.path.write_text(json.dumps(raw))
    for tag in true['tag_map']:
        if tag['id'] == 0:
            tag['x_rulebook'] += shift * sign
            tag['yaw_internal_rad'] += math.radians(tag_deg) * sign
        else:
            tag['x_rulebook'], tag['y_rulebook'] = tag1
    world.cfg = dict(load_config(world.path), assumed_samples=true)
    world.control.camera_setup = world.control._camera_setup()
    world.home = world.pose[:2]


class RoughStartTests(unittest.TestCase):
    def mission(self, world, name):
        sign = float(os.environ.get('SIGN', 1))
        if 'REAL' in os.environ:    # the camera as seen on the rover: front, tilted down, rolled
            mount = dict(x_m=.0914, y_m=.0703, z_m=.5645, roll_rad=-1.7385, pitch_rad=-.1042, yaw_rad=-1.5373)
            change = patch.dict(open_space.MOUNT, mount)
            change.start()
            self.addCleanup(change.stop)
            raw = json.loads(world.path.read_text())
            raw['assumed_samples']['camera_extrinsics'] = mount
            for tag in raw['assumed_samples']['tag_map']:
                tag['z_m'] = .41
            world.path.write_text(json.dumps(raw))
        approximate(world, sign, camera_deg=float(os.environ.get('CAMERA', 2)), tag_deg=float(os.environ.get('TAG', 8)))
        world.start('dig')
        world.finish()
        world.report(f'rough {name} {sign:+g}')
        self.assertEqual(world.control.camera_notice, 'MISSION_COMPLETE')
        self.assertGreater(min(world.clearance, world.lowest_margin, world.crater_gap), 0.)
        self.assertEqual((len(world.digs), len(world.heaps)), (1, 1))
        spots = world.cfg['dig_mission']
        self.assertLess(math.dist(world.digs[0], spots['dig_xy']), .6)
        self.assertLess(math.dist(world.heaps[0], spots['berm_xy']), .4)

    def test_corridor(self):
        self.mission(CorridorWorld(self, start=(1.6, 1.6, float(os.environ.get('HEADING', 0.)))), 'corridor')

    def test_arena(self):
        self.mission(DigWorld(self, start=(1.4, 4., float(os.environ.get('HEADING', 0.)))), 'arena')

    def test_wall_direction_and_open_ground(self):
        for angle in (-.6, 0., .5):
            along = np.linspace(-2, 2, 60)
            points = np.concatenate((np.stack((along, 0 * along + 1.2), 1), np.stack((0 * along + 2., along), 1)))
            c, s = math.cos(angle), math.sin(angle)
            found = wall_direction(points @ np.array([[c, s], [-s, c]]))
            self.assertLess(abs((found - angle + math.pi / 4) % (math.pi / 2) - math.pi / 4), .01)
        cloud = np.random.default_rng(2).uniform(-4, 4, (150, 2))
        self.assertIsNone(wall_direction(cloud))

    def test_swapped_tags_are_reported(self):
        rough = RoughStart()
        # What the rover saw in the corridor: tag 0 to the left of tag 1.
        view = [{'id': 0, 'seen': (1.18, .31)}, {'id': 1, 'seen': (1.16, .07)}]
        rough._check_sides(view)
        rough._check_sides(view)
        with self.assertRaisesRegex(RuntimeError, 'tag 1 belongs on the left'):
            rough._check_sides(view)
        right = [dict(view[0], id=1), dict(view[1], id=0)]
        for _ in range(5):
            RoughStart()._check_sides(right)


if __name__ == '__main__':
    unittest.main()
