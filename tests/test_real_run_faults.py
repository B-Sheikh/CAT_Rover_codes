"""What stopped the rover in the corridor on 31 Dec 2026, one small test each."""
import json
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
from competition_navigation import ArenaObstacleMapper
from rough_start import RoughStart
from saved_map import PREPARE, SavedMapCheck
from static_map import StaticMap
from wheel_speed import WheelSpeedPwm

CFG = dict(track_width_m=.4, max_wheel_mps=.4, camera_drive_min_pwm=60, camera_drive_max_pwm=255)


class RealRunTests(unittest.TestCase):
    def test_saved_map_is_prepared_in_short_steps(self):
        check = SavedMapCheck('/nonexistent', {'assumed_samples': {'tag_size_m': .1, 'tag_map': []}, 'arena_width_m': 6.,
                                               'arena_height_m': 3., 'grid_resolution_m': .1})
        whole, parts = StaticMap(), StaticMap()
        for m in (whole, parts):
            m.count = 5 * PREPARE + 7
            m.xy[:m.count] = np.random.default_rng(3).random((m.count, 2)) * (6., .02)
            m.dirty[:m.count] = True
        whole._refresh_normals()
        check.landmarks, steps = parts, 1
        while not check.prepare():
            steps += 1
        self.assertEqual(steps, 6)
        np.testing.assert_allclose(parts.normal[:parts.count], whole.normal[:whole.count])

    def drive(self, answer, limit=270., seconds=12., wheels=(.25, .15)):
        """Turning the rover achieves, with the LiDAR's delay, when it answers with `answer` rad/s per PWM."""
        power, late = WheelSpeedPwm(dict(CFG, turn_pwm_per_radps=limit), 'LiDAR scans'), [(0., 0.)] * 6
        v = w = 0.
        for i in range(round(seconds / .05)):
            left, right = power.step(wheels, late.pop(0), i * .05)
            v += (.00176 * (left + right) / 2 - v) * .3
            w += (answer * (right - left) / 2 - w) * .3
            late.append((v, w))
        return w

    def test_curves_get_the_turning_that_was_asked(self):
        for answer in (.003, .006, .015):       # the real rover first, then easier floors
            self.assertAlmostEqual(self.drive(answer), -.25, delta=.05)

    def test_a_false_backwards_reading_does_not_call_full_power(self):
        power = WheelSpeedPwm(dict(CFG, turn_pwm_per_radps=270.), 'LiDAR scans')
        for i in range(10):
            left, right = power.step((.1, .1), (-.5, 0.), i * .05)
        self.assertLess(max(left, right), 110)

    def test_a_reversed_motor_is_still_found_and_a_dragged_wheel_is_not_one(self):
        for wheels, motion, wrong in (((.2, .2), (0., -.25), True), ((.2, .2), (-.1, 0.), True), ((.2, .02), (.05, -.45), False)):
            power = WheelSpeedPwm(dict(CFG, turn_pwm_per_radps=270.), 'LiDAR scans')
            try:
                for i in range(40):
                    power.step(wheels, motion, i * .05)
                found = False
            except RuntimeError as exc:
                found = 'backwards' in str(exc)
            self.assertEqual(found, wrong, (wheels, motion))

    def test_a_tag_read_tilted_the_wrong_way_is_put_right_by_the_walls(self):
        yaw, place = 2.45, (1.54, 1.32)
        dx, dy = .5 - place[0], 2.7 - place[1]
        seen = math.cos(yaw)*dx + math.sin(yaw)*dy, -math.sin(yaw)*dx + math.cos(yaw)*dy
        tag = {'id': 0, 'pose': (.06, 1.07, 1.53), 'landmark': (.5, 2.7), 'seen': seen, 'distance_m': 1.7}
        fixed = RoughStart._along_walls(tag, -yaw % (math.pi / 2))
        self.assertLess(math.dist(fixed['pose'][:2], place), .02)

    def test_no_fixed_obstacle_where_the_rover_has_driven(self):
        raw = json.loads((Path(__file__).resolve().parents[1] / 'raspberry_pi/config.example.json').read_text())
        mapper = ArenaObstacleMapper(raw)
        for x in (3., 4.):
            cell = mapper.grid.cell(x, 3.)
            mapper.grid.occupied[cell[1], cell[0]] = True
        mapper._mark_driven((3., 3., .4))
        occupied = [bool(mapper.grid.occupied[mapper.grid.cell(x, 3.)[::-1]]) for x in (3., 4.)]
        self.assertEqual(occupied, [False, True])


if __name__ == '__main__':
    unittest.main()
