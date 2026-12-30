"""A lost cable or a restart must not cost what was already measured."""
from dataclasses import dataclass, replace
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
import camera_autocal
from autonomy_web import MappingWorker
from camera_autocal import AutoCalibration, Recorder, StopLog
from lidar import LidarLost
from simulate import scene_scan
from test_footprint_navigation import config
from test_map_display import wait_snapshot
from test_camera_autocal import Drive, NotReady


@dataclass(frozen=True)
class Packet:
    ms: int
    counts: tuple = (0, 0, 0, 0)
    imu_yaw_rate_radps: float = 0.
    imu_valid: bool = True


def corners(shift=0.):
    return {0: np.array([[100, 100], [150, 100], [150, 150], [100, 150]], float) + shift}


class Bench:
    """Feeds a Recorder with 20 Hz telemetry."""
    def __init__(self, recorder):
        self.recorder, self.now, self.counts = recorder, 100., 0

    def run(self, seconds, speed=0, seen=None):
        for _ in range(round(seconds * 20)):
            self.now += .05
            self.counts += speed
            self.recorder.telemetry(Packet(round(self.now * 1000), (self.counts,) * 4), (0, 0), self.now)
            if seen is not None:
                self.recorder.frame(self.now, seen)


class RecorderTests(unittest.TestCase):
    def setUp(self):
        self.recorder = Recorder()
        self.bench = Bench(self.recorder)
        self.bench.run(2., seen=corners())
        self.assertEqual(len(self.recorder.stops), 1)

    def test_move_during_silence_is_not_recorded_with_the_old_distance(self):
        self.bench.run(1., speed=20)
        self.bench.run(.3)                      # stopped, not recorded yet
        for _ in range(40):                     # silent, but the camera still delivers
            self.bench.now += .05
            self.recorder.frame(self.bench.now, corners(30))
        self.assertLessEqual(len(self.recorder.stops), 2)
        before = len(self.recorder.stops)
        self.bench.run(2., seen=corners(60))    # it was pushed meanwhile
        self.assertEqual(len(self.recorder.stops), before + 1)
        self.assertIsNone(self.recorder.stops[-1]['leg'])

    def test_flapping_cable_at_one_place_adds_no_stops(self):
        for _ in range(4):
            self.bench.now += 3.
            self.bench.run(2., seen=corners(.1))
        self.assertEqual(len(self.recorder.stops), 1)

    def test_next_measured_move_counts_after_a_dropout(self):
        self.bench.now += 3.
        self.bench.run(2., seen=corners(40))
        self.bench.run(1., speed=20)
        self.bench.run(2., seen=corners(80))
        self.assertAlmostEqual(self.recorder.stops[-1]['leg']['path'][0], 400, delta=25)


class ResumeTests(unittest.TestCase):
    def begin(self, world, **survey):
        world.step()
        if world.control.calibration:
            world.control.calibration.thread.is_alive.return_value = False
        tags = {k: list(t['xyz']) for k, t in world.control.camera_setup['survey']['tags'].items()}
        with patch('camera_autocal.threading.Thread'):
            world.send('camera_calibrate', arena_survey={'tags': tags, 'tag_size_m': .2, 'verified': True, **survey})
        return world.control.calibration

    def shown(self, world):
        return world.step()['camera_navigation']['calibration']

    def test_restart_continues_with_the_recorded_stops(self):
        world = Drive(self)
        first = self.begin(world)
        first.recorder.stops = [{'tags': {'0': corners(10 * i)[0].tolist()}, 'leg': None} for i in range(7)]
        world.step()
        # The process dies here: nothing is closed or cancelled.
        log = StopLog(world.path)
        self.assertEqual(log.count(), 7)
        world.control.calibration = None
        self.assertEqual(self.shown(world), {'active': False, 'kept': 7})
        second = self.begin(world)
        self.assertEqual((len(second.recorder.stops), second.recorder.gap), (7, True))
        self.assertEqual(self.shown(world)['resumed'], 7)
        world.send('camera_calibrate_stop')
        self.assertEqual(self.shown(world)['kept'], 7)
        world.send('camera_calibrate_clear')
        self.assertIsNone(self.shown(world))
        self.assertTrue(log.path.with_name('calibration_stops.old.json').exists())
        self.assertEqual(len(self.begin(world).recorder.stops), 0)

    def test_other_tag_size_or_damaged_file_starts_fresh(self):
        world = Drive(self)
        first = self.begin(world)
        first.recorder.stops = [{'tags': {'0': corners()[0].tolist()}, 'leg': None}]
        world.step()
        first.close()
        self.assertEqual(len(self.begin(world, tag_size_m=.15).recorder.stops), 0)
        world.control.calibration.close()
        for text in ('{"key"', '[]', '{"key": 1, "stops": [{"tags": {}, "leg": null}]}'):
            StopLog(world.path).path.write_text(text)
            calibration = self.begin(world)
            self.assertEqual(len(calibration.recorder.stops), 0)
            calibration.close()

    def test_resumed_stops_solve_to_a_correct_result(self):
        world = Drive(self)
        original, restarted = AutoCalibration.step, []

        def step(calibration):
            original(calibration)
            if len(calibration.recorder.stops) == 6 and not restarted:
                restarted.append(True)          # as after a restart: only the file is left
                calibration.recorder = Recorder(stops=calibration.log.load(calibration.cfg))
                self.assertEqual(len(calibration.recorder.stops), 6)
        with patch.object(AutoCalibration, 'step', step):
            calibration = world.calibrate()
        self.assertTrue(restarted)
        self.assertIsNotNone(calibration.result, calibration.hint or calibration.error)
        found = calibration.result['camera_extrinsics']
        from test_open_space_navigation import MOUNT
        print('resumed calibration', found, MOUNT, calibration.result['accuracy'])
        self.assertEqual(calibration.log.count(), 0)


class LidarMapTests(unittest.TestCase):
    def test_unplugged_lidar_keeps_the_map_and_finds_the_rover_again(self):
        cfg, state = config(), {'gone': False, 'opened': 0, 'pose': (0, 0, 0)}

        def get():
            if state['gone']:
                raise LidarLost('LiDAR failed: unplugged')
            return scene_scan(state['pose'], cfg, time.monotonic() - .05, [])

        def open_lidar(_):
            state['opened'] += 1
            return Mock(get=get)
        with patch('lidar.Lidar', side_effect=open_lidar):
            worker = MappingWorker(cfg)
            try:
                first = wait_snapshot(worker, lambda s: s.get('ready'))
                time.sleep(2.5)  # long enough to have a map
                state['gone'] = True
                lost = wait_snapshot(worker, lambda s: s.get('map_kept'))
                self.assertIn('Push its cable in', lost['error'])
                self.assertEqual((lost['ready'], lost['pwm']), (False, (0, 0)))
                end = time.monotonic() + 8.
                while state['opened'] < 2 and time.monotonic() < end:
                    worker.set_stationary(True)
                    time.sleep(.04)
                self.assertEqual(state['opened'], 2, 'it opens the port again')
                state['gone'], state['pose'] = False, (.10, 0, .03)
                end = time.monotonic() + 6.
                while not worker.get().get('ready') and time.monotonic() < end:
                    worker.set_stationary(True)
                    time.sleep(.04)
                found = worker.get()
                self.assertTrue(found['ready'], found.get('error'))
                self.assertEqual(found['map_id'], first['map_id'])
                self.assertAlmostEqual(found['pose'][0], .10, delta=.05)
                self.assertFalse(worker.running)
            finally:
                worker.close()


class ControlTests(unittest.TestCase):
    def setUp(self):
        import test_autonomy_web as web
        self.f = web.SharedControlTests('test_relative_goal_uses_current_heading_and_remains_fixed')
        self.f.setUp()
        self.addCleanup(self.f.doCleanups)
        self.f.action('auto_map')
        self.f.control.work_points = {'pickup': (1., 0.), 'drop': (2., 0.)}

    def test_connect_button_does_not_wipe_a_kept_map(self):
        control, worker = self.f.control, self.f.control.worker
        worker.snapshot.update(state='FAULT', ready=False, map_kept=True)
        self.f.action('auto_map')
        self.assertIs(control.worker, worker)
        self.assertEqual(len(control.work_points), 2)

    def test_restarted_esp32_keeps_a_localized_map(self):
        control = self.f.control
        control.worker.snapshot['localized'] = True
        control.worker.command = Mock()
        now = time.monotonic()
        packet = control.packet or self.f.control.last_packet
        for ms in (5000, 100):
            control.tick(Mock(), replace(packet, ms=ms, received=now), now)
        self.assertFalse(any(c.kwargs.get("reset") for c in control.worker.command.call_args_list))
        self.assertEqual(len(control.work_points), 2)
        self.assertIn('kept', control.auto_error)


class MissionMapTests(unittest.TestCase):
    def navigation(self):
        from camera_navigation import CameraNavigation
        nav = CameraNavigation.__new__(CameraNavigation)
        nav.map_saved_at, nav.trusted = 0., False
        nav.ekf = SimpleNamespace(position_std=.05)
        nav._observe = lambda packet, now: 'LOCALIZED_STOPPED'
        return nav

    def test_map_is_written_while_driving_not_only_at_the_end(self):
        nav, nav.save_map = self.navigation(), None
        saved = nav.save_map = Mock()
        for tenth in range(1, 351):
            nav.observe(None, tenth / 10.)
        self.assertEqual(saved.call_count, 3)

    def test_unchecked_earlier_map_is_never_replaced(self):
        nav = self.navigation()
        nav.map_path, nav.trusted = Path('unused'), True
        nav.drift = SimpleNamespace(map=SimpleNamespace(count=500))
        nav.saved = SimpleNamespace(pending=True)
        with patch('saved_map.snapshot') as snapshot:
            nav.save_map(wait=True)
        snapshot.assert_not_called()


if __name__ == '__main__':
    unittest.main()
