"""Automatic camera calibration, driven through the real dashboard control loop."""
import json
import math
import unittest
from unittest.mock import patch

import numpy as np

from test_open_space_navigation import World, render, FX, MOUNT
from camera_autocal import NotReady, solve
from config import camera_navigation_blockers, load_config

# (keys, control steps held): short moves around the start corner.
DRIVE = [('w', 10), ('q', 12), ('w', 10), ('e', 12), ('e', 12), ('s', 14), ('q', 10), ('w', 16), ('q', 12),
         ('s', 10), ('e', 12), ('w', 10), ('e', 10), ('s', 16), ('q', 14), ('w', 10), ('e', 10), ('w', 12),
         ('q', 10), ('s', 12), ('e', 10), ('q', 12), ('w', 8), ('e', 12)]


def solve_here(data):
    return solve(json.loads(json.dumps(data)))


class Drive(World):
    def __init__(self, case, survey_error=0., **kwargs):
        super().__init__(case, start=(1.7, 4.2, .1), deaf=False, **kwargs)
        raw = json.loads(self.path.read_text())
        # Everything the calibration must find starts out wrong or missing.
        raw.update(encoder_sign=[1] * 4, counts_per_rev=[900] * 4, calibration_confirmed=False, measurement_status='MEASURE')
        raw['assumed_samples'].update(camera_mount='MEASURE', camera_calibration_path='MEASURE',
                                      camera_extrinsics={}, tag_max_range_m=None, imu_yaw_sign=1)
        self.path.write_text(json.dumps(raw))
        self.control.camera_setup = self.control._camera_setup()
        self.seq, self.survey_error = 0, survey_error
        self.keys = []
        self.control.keyboard.effort = self.control.keyboard.turn_effort = 140

    def send(self, op, **extra):
        self.seq += 1
        self.control.accept({'op': op, 'session': 'test', 'seq': self.seq, 'stamp': self.clock[0], **extra})

    def step(self):
        if self.control.keyboard.armed:
            self.send('state', keys=self.keys)
        status = super().step()
        calibration = self.control.calibration
        if calibration and not calibration.done.is_set():
            stamp, pose = self.frames[max(0, len(self.frames) - 3)]
            recorder = calibration.recorder
            image = render(pose, self.cfg, self.ticks) if recorder.settled and not recorder.recorded_here else np.zeros((480, 640), np.uint8)
            self.camera.get.return_value = (stamp, image)
            calibration.step()
        return status

    def calibrate(self, moves=DRIVE):
        self.step()
        survey = self.control.camera_setup['survey']
        tags = {k: list(t['xyz']) for k, t in survey['tags'].items()}
        tags['0'][0] += self.survey_error
        with patch('camera_autocal.threading.Thread'):
            self.send('camera_calibrate', arena_survey={'tags': tags, 'tag_size_m': .2, 'verified': True})
        calibration = self.control.calibration
        calibration.solver = solve_here
        for _ in range(20):
            self.step()
        self.send('arm', keys=[])
        for _ in range(10):
            self.step()
        for key, held in moves:
            self.keys = [key]
            for _ in range(held):
                self.step()
            self.keys = []
            for _ in range(32):
                self.step()
            if calibration.done.is_set():
                break
        return calibration


class AutoCalibrationTests(unittest.TestCase):
    def test_short_drive_calibrates_everything_and_unblocks_the_mission(self):
        world = Drive(self)
        self.assertTrue(camera_navigation_blockers(load_config(world.path), route_only=True))
        calibration = world.calibrate()
        self.assertIsNotNone(calibration.result, calibration.status(0))
        result, mount = calibration.result, calibration.result['camera_extrinsics']
        print(f"calibrated in {result['stops']} stops:", result)
        self.assertLess(abs(result['camera_matrix'][0][0] / FX - 1), .03)
        for key in ('x_m', 'y_m', 'z_m'):
            self.assertLess(abs(mount[key] - MOUNT[key]), .03, key)
        self.assertLess(abs(abs(result['camera_facing_deg']) - 180), 2.)
        self.assertEqual(result['encoder_sign'], [-1] * 4)
        self.assertEqual(result['imu_yaw_sign'], 1)
        for counts in result['counts_per_rev']:
            self.assertLess(abs(counts / 600 - 1), .06)
        self.assertEqual(camera_navigation_blockers(load_config(world.path), route_only=True), [])
        self.assertEqual(world.control.camera_setup['blockers'], [])
        self.assertTrue(world.path.with_suffix('.json.bak').exists())

    def test_tour_reaches_both_zones_with_only_the_automatic_calibration(self):
        world = Drive(self)
        self.assertIsNotNone(world.calibrate().result)
        world.send('stop', keys=[])
        world.pose, world.speed = (1.4, 4.3, 0.), [0., 0.]  # carried back to the start
        world.frames.clear()
        for _ in range(10):
            world.step()
        world.worst_error, reached, last = 0., {}, None
        world.send('camera_start')
        for _ in range(2600):
            world.step()
            mission = world.control.camera_mission
            if not world.control.camera_active:
                break
            if mission.home:
                if last and last[0] != mission.leg_index:
                    reached[last[2]] = math.dist(last[1], world.pose[:2])
                last = mission.leg_index, mission.goal, mission.leg
        print('tour after automatic calibration:', world.control.camera_notice, reached,
              f'worst position error {world.worst_error:.2f} m')
        self.assertEqual(world.control.camera_notice, 'ROUTE_COMPLETE')
        self.assertLess(reached['excavation'], .3)
        self.assertLess(reached['dump'], .3)

    def test_wrong_tag_position_saves_nothing(self):
        world = Drive(self, survey_error=.3)
        before = world.path.read_text()
        calibration = world.calibrate()
        self.assertIsNone(calibration.result)
        self.assertRegex(calibration.error, 'Tag 1 appears|pixels|match')
        self.assertEqual(world.path.read_text(), before)

    def test_driving_without_turning_is_not_enough(self):
        world = Drive(self)
        before = world.path.read_text()
        calibration = world.calibrate([('w', 8), ('s', 8)] * 6)
        self.assertIsNone(calibration.result)
        self.assertIn('Turn both', calibration.hint)
        self.assertEqual(world.path.read_text(), before)

    def test_mission_cannot_start_during_calibration_and_cancel_ends_it(self):
        world = Drive(self)
        calibration = world.calibrate([])
        with self.assertRaisesRegex(ValueError, 'calibration first'):
            world.send('camera_start')
        world.send('camera_calibrate_stop')
        self.assertTrue(calibration.done.is_set())


if __name__ == '__main__':
    unittest.main()
