"""Camera calibration with the LiDAR as mounted: its own rover blocks the view to the rear."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
import test_static_landmarks as landmarks
from camera_autocal import solve
from config import load_config
from test_camera_autocal import Drive
from test_dig_mission import BODY_MASK, scan_past_body
import test_wheel_board_only as wheel_board
from test_wheel_board_only import PushedWorld, cast_room

MOVES = ((0., .35), (0., -.7), (-.35, 0.), (0., .5), (0., .3), (.3, 0.), (0., -.4), (0., -.35),
         (-.2, .4), (0., .35), (.35, 0.), (0., -.5))


class RealLidarCalibrationTests(unittest.TestCase):
    check_calibration = wheel_board.WheelBoardOnlyTests.check_calibration
    wait_recorded = wheel_board.WheelBoardOnlyTests.wait_recorded

    def test_push_calibration_survives_an_unplugged_lidar(self):
        for target in (patch.object(landmarks, 'convert_scan', scan_past_body),
                       patch.dict(scan_past_body.__kwdefaults__, thin=np.random.default_rng(3))):
            target.start()
            self.addCleanup(target.stop)
        world = type('Pushed', (PushedWorld, Drive), {})(self)
        reach = patch.object(landmarks, 'cast', lambda *args: cast_room(*args, reach=8.))
        reach.start()
        self.addCleanup(reach.stop)
        raw = json.loads(world.path.read_text())
        raw.update(lidar_self_mask_enabled=True, lidar_frame_masks=[BODY_MASK], lidar_min_points=80, lidar_max_m=8.)
        world.path.write_text(json.dumps(raw))
        world.cfg = load_config(world.path)
        open_map = SimpleNamespace(closed=0)
        open_map.close = lambda: setattr(open_map, 'closed', open_map.closed + 1)
        with patch('camera_autocal.threading.Thread'):
            world.step()
            world.control.worker = open_map
            tags = {k: list(t['xyz']) for k, t in world.control.camera_setup['survey']['tags'].items()}
            world.send('camera_calibrate', arena_survey={'tags': tags, 'tag_size_m': .2, 'verified': True})
        self.assertEqual((open_map.closed, world.control.worker), (1, None), 'an open LiDAR map gives way')
        calibration = world.control.calibration
        calibration.solver = lambda data: solve(json.loads(json.dumps(data)))
        still = []
        for _ in range(100):
            world.step()
            still.append(abs(calibration.motion.odom.v))
        self.assertLess(max(still[40:]), .12, 'a parked rover must not measure its own noise as speed')
        unplugged = False
        for v, w in (MOVES + tuple((-v, -w) for v, w in reversed(MOVES))) * 2:
            world.push = v, w
            for _ in range(18):
                world.step()
            world.push = 0., 0.
            for _ in range(10):
                world.step()
            self.wait_recorded(world, calibration)
            if calibration.done.is_set():
                break
            if not unplugged and len(calibration.recorder.stops) >= 5:
                unplugged, stops = True, len(calibration.recorder.stops)
                lidar = calibration.lidar
                calibration.lidar = type('Gone', (), {'get': lambda self: (_ for _ in ()).throw(RuntimeError('unplugged')),
                                                      'close': lambda self: None})()
                calibration._reopen_lidar = lambda: None
                for _ in range(60):
                    world.step()
                self.assertFalse(calibration.done.is_set())
                self.assertIn('Push its cable in', calibration.status(0)['message'])
                self.assertGreaterEqual(len(calibration.recorder.stops), stops)
                calibration.lidar = lidar
        self.assertTrue(unplugged)
        self.check_calibration(world, calibration)


if __name__ == '__main__':
    unittest.main()
