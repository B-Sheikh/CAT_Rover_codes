"""Camera setup from one still picture and tape measurements, then missions that rely on it."""
import json
import math
import os
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
from apriltag_localizer import AprilTagDecoder
from config import camera_navigation_blockers, load_config
from one_picture import camera_axes, solve
from test_corridor_practice import CorridorWorld
from test_dig_mission import DigWorld
from test_open_space_navigation import FX, MOUNT, render

TAPE = {'x_m': -.25, 'y_m': 0., 'z_m': .35, 'distance_m': 1.2, 'faces': 'rear'}


def picture(cfg, distance=1.2, aside=0., turned=0., seed=1):
    """The rear camera looks squarely at tag 0, which stands `aside` metres off the middle line."""
    pose = .5 + aside, cfg['arena_height_m'] - distance + MOUNT['x_m'], -math.pi / 2 + turned
    return render(pose, cfg, seed)


class OnePictureTests(unittest.TestCase):
    def view(self, world, **kwargs):
        found = [AprilTagDecoder([0]).detect(picture(world.cfg, seed=i, **kwargs))[0] for i in range(8)]
        return found

    def test_exact_measurements_recover_the_camera(self):
        world = DigWorld(self)
        for distance in (.8, 1.2, 1.5):
            result = solve(self.view(world, distance=distance), .2, .3, dict(TAPE, distance_m=distance))
            mount = result['camera_extrinsics']
            self.assertLess(abs(result['camera_matrix'][0][0] / FX - 1), .012)
            self.assertLess(max(abs(math.remainder(mount[k] - MOUNT[k], math.tau))
                                for k in ('roll_rad', 'pitch_rad', 'yaw_rad')), math.radians(.5))

    def test_a_front_camera_tilted_down(self):
        axes, focal = camera_axes(0., .05, .2, -.03), 610.
        h, lens = .08, np.array([.28, .04, .5])
        tag = np.array([.28 + 1.1, 0., .3]) + np.array([[0, h, h], [0, -h, h], [0, -h, -h], [0, h, -h]])
        seen = (tag - lens) @ axes
        corners = focal * seen[:, :2] / seen[:, 2:] + (320, 240)
        result = solve(corners, .16, .3, dict(x_m=.28, y_m=.04, z_m=.5, distance_m=1.1, faces='front'))
        self.assertAlmostEqual(result['camera_matrix'][0][0], focal, delta=1.)
        self.assertAlmostEqual(result['camera_facing_deg'], math.degrees(.05), delta=.1)

    def test_wrong_entries_are_refused(self):
        world = DigWorld(self)
        view = self.view(world)
        for change, message in (({'distance_m': 2.8}, 'impossible lens'), ({'z_m': 1.1}, 'would point|upright'),
                                ({'z_m': float('nan')}, 'Lens height'), ({'faces': None}, 'faces the front')):
            with self.assertRaisesRegex(ValueError, message):
                solve(view, .2, .3, dict(TAPE, **change))

    def set_up(self, world, error):
        """Through the page's operation, with an imperfect tape measure."""
        raw = json.loads(world.path.read_text())
        raw.update(calibration_confirmed=False, measurement_status='MEASURE')
        raw['assumed_samples'].update(camera_extrinsics=None, tag_max_range_m=None, camera_calibration_path='MEASURE')
        world.path.write_text(json.dumps(raw))
        self.assertTrue(camera_navigation_blockers(load_config(world.path), route_only=True))
        shots = iter([(i, picture(world.cfg, aside=error['aside'], seed=i)) for i in range(20)])
        world.camera.get.side_effect = lambda: next(shots)
        for _ in range(3):
            world.step.__func__.__globals__['WheelOnlyWorld'].step(world)
        shots = iter([(100 + i, picture(world.cfg, aside=error['aside'], seed=i)) for i in range(20)])
        tags = {k: list(t['xyz']) for k, t in world.control.camera_setup['survey']['tags'].items()}
        world.send_command('camera_one_picture', arena_survey={'tags': tags, 'tag_size_m': .2, 'verified': True}, tag_height_m=.3,
                           measured=dict(TAPE, x_m=-.25 + error['x'], y_m=error['y'], z_m=.35 + error['z'],
                                         distance_m=1.2 + error['distance']))
        world.camera.get.side_effect = None
        self.assertEqual(world.control.camera_setup['blockers'], [])
        world.cfg = load_config(world.path)
        print('\nsaved', {k: round(v, 3) for k, v in world.cfg['assumed_samples']['camera_extrinsics'].items()})

    def mission(self, world):
        s = float(os.environ.get('SIGN', 1))
        self.set_up(world, dict(x=.01 * s, y=-.01 * s, z=.01, distance=.015 * s, aside=.015 * s))
        world.home = world.pose[:2]
        world.start('dig')
        world.finish()
        world.report(f'one picture, {s:+g}')
        self.assertEqual(world.control.camera_notice, 'MISSION_COMPLETE')
        self.assertGreater(min(world.clearance, world.lowest_margin, world.crater_gap), 0.)
        self.assertEqual((len(world.digs), len(world.heaps)), (1, 1))
        self.assertLess(math.dist(world.digs[0], world.cfg['dig_mission']['dig_xy']), .5)
        self.assertLess(math.dist(world.heaps[0], world.cfg['dig_mission']['berm_xy']), .4)

    def test_arena_mission_with_tape_errors(self):
        self.mission(DigWorld(self, start=(1.4, 4., 0.)))

    def test_corridor_mission_with_tape_errors(self):
        self.mission(CorridorWorld(self))


if __name__ == '__main__':
    unittest.main()
