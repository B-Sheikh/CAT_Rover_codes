"""Competition dashboard permits one start request and an unconditional stop."""
import queue
import sys
import threading
import time
import json
import tempfile
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from dashboard import Dashboard
from camera_capture import NewestCamera, load_calibration
from competition_drive import _telemetry_record
from protocol import Telemetry


class CompetitionDashboardTests(unittest.TestCase):
    def setUp(self):
        # Avoid opening a listening socket; exercise the command gate used by
        # the HTTP handler directly.
        self.dashboard = Dashboard.__new__(Dashboard)
        self.dashboard.allowed_commands = frozenset(('start', 'stop'))
        self.dashboard.commands = queue.Queue(maxsize=2)
        self.dashboard.command_lock = threading.Lock()

    def test_stop_preempts_pending_start(self):
        self.assertTrue(self.dashboard.enqueue_command('start'))
        self.assertTrue(self.dashboard.enqueue_command('stop'))
        self.assertEqual(self.dashboard.poll(), 'stop')
        self.assertIsNone(self.dashboard.poll())

    def test_competition_dashboard_rejects_all_other_controls(self):
        for action in ('manual', 'auto', 'continue', 'reset', 'drive'):
            with self.subTest(action=action):
                self.assertFalse(self.dashboard.enqueue_command(action))
        self.assertIsNone(self.dashboard.poll())

    def test_stop_replaces_pending_actions_when_queue_is_full(self):
        self.dashboard.enqueue_command('start')
        self.dashboard.enqueue_command('start')
        self.assertTrue(self.dashboard.enqueue_command('stop'))
        self.assertEqual(self.dashboard.poll(), 'stop')
        self.assertIsNone(self.dashboard.poll())

    def test_non_string_action_is_rejected(self):
        for action in (None, [], {}, 1):
            with self.subTest(action=action):
                self.assertFalse(self.dashboard.enqueue_command(action))

    def test_camera_preview_expires_after_capture_stalls(self):
        camera = NewestCamera.__new__(NewestCamera)
        camera.lock = threading.Lock()
        camera.latest_jpeg = b'jpeg'
        camera.preview_capture_at = time.monotonic() - 2.0
        self.assertIsNone(camera.get_jpeg())
        camera.preview_capture_at = time.monotonic()
        self.assertEqual(camera.get_jpeg(), b'jpeg')

    def test_camera_calibration_rejects_malformed_matrix_and_distortion(self):
        calibration = {'resolution':[640,480],
                       'camera_matrix':[[500,0,320],[0,500,240],[0,0,1]],
                       'distortion':[0,0,0,0,0]}
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'camera.json'
            path.write_text(json.dumps(calibration))
            self.assertEqual(load_calibration(path,(640,480))['resolution'],[640,480])
            for field,value in (('camera_matrix',[[0]]),('distortion',[0,float('nan')])):
                invalid=dict(calibration);invalid[field]=value;path.write_text(json.dumps(invalid))
                with self.subTest(field=field), self.assertRaises(ValueError):
                    load_calibration(path,(640,480))

    def test_sensor_snapshot_includes_encoder_imu_and_scale_fields(self):
        packet=Telemetry(100,1,2,0,(1,2,3,4),(1500,)*4,10.,
                         controller_role=1,imu_yaw_rate_radps=.1,imu_valid=True,imu_age_ms=5,
                         hx711_raw=1234,hx711_valid=True,hx711_samples=5,
                         hx711_noise_raw=20,hx711_age_ms=30)
        record=_telemetry_record(packet)
        self.assertEqual(record['encoder_counts'],(1,2,3,4))
        self.assertEqual(record['imu_yaw_rate_radps'],.1)
        self.assertEqual(record['hx711_raw'],1234)
        self.assertEqual(record['hx711_noise_raw'],20)


if __name__ == '__main__':
    unittest.main()
