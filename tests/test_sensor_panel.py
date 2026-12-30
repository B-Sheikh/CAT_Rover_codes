"""Sensor values next to the camera, in a mission and in telerobotic control."""
from dataclasses import replace
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
from protocol import Telemetry
from sensor_panel import SensorReadings, clearances

BODY = {'body_length_m': .6, 'body_width_m': .5}


def packet(ms, rate=0., counts=(0,) * 4, pwm=(0,) * 4, **more):
    return Telemetry(ms, 1, 0, 0, counts, (0,) * 4, ms / 1000., wheel_output_pwm=pwm, imu_yaw_rate_radps=rate,
                     imu_valid=True, imu_age_ms=1, **more)


class ReadingTests(unittest.TestCase):
    def test_offset_is_removed_and_a_quarter_turn_adds_up(self):
        readings, ms = SensorReadings(), 0
        for i in range(60):         # at rest with a 3 deg/s offset
            ms += 50
            out = readings.read(packet(ms, math.radians(3) + (-1)**i * .001), ms / 1000.)
        self.assertAlmostEqual(out['imu']['offset_dps'], 3., delta=.1)
        self.assertAlmostEqual(out['imu']['turned_deg'], 0., delta=.2)
        for _ in range(40):         # 2 s at 45 deg/s
            ms += 50
            out = readings.read(packet(ms, math.radians(48), pwm=(-90, -90, 90, 90)), ms / 1000.)
        self.assertAlmostEqual(out['imu']['turned_deg'], 90., delta=1.)
        self.assertAlmostEqual(out['imu']['yaw_rate_dps'], 45., delta=.2)

    def test_encoder_speed_sign_and_restart(self):
        readings = SensorReadings()
        for i in range(30):
            out = readings.read(packet(50 * (i + 1), counts=((-5 * i) & 0xffffffff, 0, 10 * i, 0)), .05 * (i + 1))
        self.assertEqual(out['encoder_rate'], [-100, 0, 200, 0])
        self.assertEqual(out['encoders'][0], -145)
        out = readings.read(packet(20, counts=(0,) * 4), .02)
        self.assertEqual(out['encoder_rate'], [0] * 4)

    def test_stale_or_missing_data_is_never_shown_as_live(self):
        readings = SensorReadings()
        out = readings.read(packet(1000), 9.)
        self.assertEqual((out['fresh'], out['imu']['ok'], out['encoders'], out['wheel_pwm']), (False, False, None, None))
        self.assertFalse(readings.read(None, 9.)['fresh'])
        self.assertFalse(readings.read(None, 9., cfg=BODY, scan_stamp=2., points=[(1, 0)])['lidar']['ok'])

    def test_clearances_are_from_the_rover_edge(self):
        found = clearances([(1.3, .1), (0, .75), (.1, -.45), (3., 3.)], BODY)
        self.assertEqual((found['front'], found['left'], found['right'], found['back'], found['nearest']), (1., .5, .2, None, .2))


class LidarViewTests(unittest.TestCase):
    def setUp(self):
        import test_autonomy_web as web
        self.f = web.SharedControlTests('test_relative_goal_uses_current_heading_and_remains_fixed')
        self.f.setUp()
        self.addCleanup(self.f.doCleanups)
        self.control, self.clock = self.f.control, time.monotonic()
        self.opened = []

        def lidar(cfg):
            device = Mock(error=None)
            device.thread.is_alive.return_value = False
            device.get.return_value = SimpleNamespace(received=time.monotonic(), points=((1.3, 0.),))
            self.opened.append(device)
            return device
        for target in (patch('lidar.Lidar', side_effect=lidar), patch('config.load_config', return_value=dict(BODY, lidar_max_age_s=.35, hardware_confirmed=False))):
            target.start()
            self.addCleanup(target.stop)

    def tick(self, now=None):
        now = now or time.monotonic()
        return self.control.tick(Mock(), packet(int(now * 1000) & 0x7fffffff, ), now)['sensors']

    def test_opens_only_on_request_and_closes_when_the_page_is_gone(self):
        self.tick()
        self.assertEqual(self.opened, [])
        self.control.want_lidar_view()
        self.tick()
        shown = self.tick()
        self.assertEqual((shown['lidar']['source'], shown['lidar']['front'], shown['lidar_busy']), ('view', 1., True))
        self.control.view_wanted_at -= 4.
        self.tick()
        self.control.closing.join(2.)
        self.opened[0].close.assert_called_once()
        self.assertIsNone(self.control.view)

    def test_gives_the_lidar_up_for_the_map(self):
        self.control.want_lidar_view()
        self.tick()
        self.opened[0].thread.join.side_effect = lambda timeout: time.sleep(.3)
        with self.assertRaisesRegex(ValueError, 'still shutting down'):
            self.f.action('auto_map')
        self.control.closing.join(2.)
        self.f.action('auto_map')
        self.control.want_lidar_view()
        shown = self.tick()
        self.assertEqual((len(self.opened), shown['lidar']['source']), (1, 'map'))

    def test_unplugged_lidar_is_reported_and_retried_later(self):
        self.control.want_lidar_view()
        self.tick()
        self.opened[0].error = OSError('gone')
        self.tick()
        self.control.closing.join(2.)
        self.assertEqual(self.tick()['lidar']['source'], 'lost')
        self.assertEqual(len(self.opened), 1)
        self.control.view_failed_at -= 5.
        self.control.want_lidar_view()
        self.tick()
        self.assertEqual(len(self.opened), 2)

    def test_a_display_error_never_reaches_the_control_loop(self):
        with patch.object(self.control.sensors, 'read', side_effect=ZeroDivisionError('bug')):
            self.assertEqual(self.tick(), {'error': 'bug'})


class ExcavatorKeyLogTests(unittest.TestCase):
    def test_log_tells_software_from_wiring(self):
        from keyboard_drive import KeyLog
        lines = []
        log = KeyLog(lines.append)
        base = dict(ready=True, implements_ready=True, boom_command=0, boom_output_pwm=0)
        log.update(dict(base, keys=['j'], bucket_command=255, bucket_output_pwm=0), 1.)
        log.update(dict(base, keys=['j'], bucket_command=255, bucket_output_pwm=255), 1.5)
        log.update(dict(base, keys=[]), 2.)
        log.update(dict(base, keys=['j'], implements_ready=False), 3.)
        log.update(dict(base, keys=[]), 4.)
        self.assertIn('Key J 1.0 s: sent boom/bucket [0, 255], ESP32 output [0, 255]', lines[0])
        self.assertIn('NOT ARMED', lines[1])


if __name__ == '__main__':
    unittest.main()
