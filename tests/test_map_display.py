"""Real scan display remains useful when navigation or the controller is unavailable."""
import json
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
from autonomy_web import MappingWorker
from lidar import Scan, Lidar
import keyboard_drive


def cfg():
    result = json.loads((Path(__file__).resolve().parents[1]/'raspberry_pi/config.example.json').read_text())
    result['lidar_angle_sign'] = 1
    return result


def wait_snapshot(worker, predicate):
    end = time.monotonic()+3
    while time.monotonic() < end:
        snapshot = worker.get()
        if predicate(snapshot):
            return snapshot
        time.sleep(.02)
    raise AssertionError(worker.get())


def driver_device():
    try:
        from rplidar import RPLidar
        specification=RPLidar
    except ImportError:
        # Keep non-hardware unit runs usable without optional serial packages.
        specification=('stop','stop_motor','disconnect','get_health','iter_measurments')
    device=Mock(spec=specification)
    device._serial_port=Mock()
    return device


class DisplayTests(unittest.TestCase):
    def test_insufficient_tracking_points_are_visible_without_enabling_navigation(self):
        points = tuple((2., i*.01) for i in range(100))
        sensor = Mock()
        sensor.get.side_effect = lambda: Scan(points, time.monotonic()-.08, 126.)
        with patch('lidar.Lidar', return_value=sensor):
            worker = MappingWorker(cfg())
            try:
                snapshot = wait_snapshot(worker, lambda s: s.get('scan_preview'))
                self.assertEqual(snapshot['state'], 'WAIT_FEATURES')
                self.assertFalse(snapshot['ready'])
                self.assertEqual(snapshot['scan_preview'], points)
                self.assertEqual(snapshot['scan_max_gap_deg'], 126.)
                self.assertFalse(snapshot['coverage_check_enabled'])
                self.assertEqual(snapshot['scan_points'], 100)
                self.assertTrue(all(v==0 for v in snapshot['map']['cells']))
                self.assertEqual(snapshot['pwm'], (0, 0))
            finally:
                worker.close()
        sensor.close.assert_called_once()

    def test_tracking_failure_preserves_last_map_and_stops_output(self):
        from simulate import scene_scan
        config = cfg()
        failed = threading.Event()
        sensor = Mock()
        def read():
            if failed.is_set():
                raise RuntimeError('USB disconnected')
            return scene_scan((0., 0., 0.), config, time.monotonic()-.08, [])
        sensor.get.side_effect = read
        with patch('lidar.Lidar', return_value=sensor):
            worker = MappingWorker(config)
            try:
                first = wait_snapshot(worker, lambda s: s.get('ready'))
                failed.set()
                snapshot = wait_snapshot(worker, lambda s: s.get('state') == 'FAULT')
                self.assertEqual(snapshot['map'], first['map'])
                self.assertFalse(snapshot['ready'])
                self.assertFalse(snapshot['reachable'])
                self.assertEqual(snapshot['pwm'], (0, 0))
                self.assertEqual(snapshot['error'], 'USB disconnected')
            finally:
                worker.close()


    def test_one_rejected_scan_holds_output_and_recovers_without_moving_origin(self):
        from simulate import scene_scan
        import lidar_navigation
        config=cfg()
        reject=threading.Event()
        sensor=Mock()
        sensor.get.side_effect=lambda: scene_scan((0,0,0),config,time.monotonic()-.08,[])
        original=lidar_navigation.match_scan
        def match(*args):
            if reject.is_set():
                reject.clear()
                raise RuntimeError('Noisy registration rejected')
            return original(*args)
        with patch('lidar.Lidar',return_value=sensor), patch('lidar_navigation.match_scan',side_effect=match), \
                patch('static_map.StaticMap.match',return_value=None):  # neither tracker accepts the scan
            worker=MappingWorker(config)
            try:
                first=wait_snapshot(worker,lambda s:s.get('ready'))
                reject.set()
                held=wait_snapshot(worker,lambda s:s.get('state')=='TRACKING_HOLD')
                self.assertFalse(held['ready'])
                self.assertEqual(held['pwm'],(0,0))
                self.assertEqual(held['map_id'],first['map_id'])
                recovered=wait_snapshot(worker,lambda s:s.get('ready'))
                self.assertEqual(recovered['map_id'],first['map_id'])
                self.assertLess(abs(recovered['pose'][0]),.002)
            finally:worker.close()

    def test_driver_stops_and_flushes_old_stream_before_health_request(self):
        import types
        events = []
        device = driver_device()
        device.stop.side_effect = lambda: events.append('stop')
        device._serial_port.reset_input_buffer.side_effect = lambda: events.append('flush')
        device.get_health.side_effect = lambda: (events.append('health') or ('Good', 0))
        device.iter_measurments.return_value = iter(())
        module = types.SimpleNamespace(RPLidar=Mock(return_value=device))
        with patch.dict(sys.modules, rplidar=module):
            sensor = Lidar(cfg())
            sensor.thread.join(timeout=2)
            sensor.close()
        self.assertEqual(events[:3], ['stop', 'flush', 'health'])
        self.assertIsNone(sensor.error)
        device.disconnect.assert_called_once()

    def test_configured_controller_port_and_explicit_override(self):
        with patch.object(Path, 'read_text', return_value='{"controller_port":"/dev/serial/by-id/ESP32"}'):
            self.assertEqual(keyboard_drive.controller_port(None, 'config.json'), '/dev/serial/by-id/ESP32')
            self.assertEqual(keyboard_drive.controller_port('/dev/ttyACM2', 'config.json'), '/dev/ttyACM2')

    def test_missing_esp32_keeps_browser_available_for_mapping(self):
        dashboard = Mock()
        statuses = []
        def publish(status):
            statuses.append(status)
            raise KeyboardInterrupt()
        dashboard.publish.side_effect = publish
        with patch('sys.argv', ['keyboard_drive.py', '--device', '/dev/missing', '--config', str(Path(__file__).resolve().parents[1] / 'raspberry_pi/config.example.json')]), \
                patch.object(keyboard_drive, 'SerialLink', side_effect=OSError('No such device')), \
                patch.object(keyboard_drive, 'Dashboard', return_value=dashboard), \
                patch.object(keyboard_drive.signal, 'signal'):
            with self.assertRaises(KeyboardInterrupt):
                keyboard_drive.main()
        self.assertEqual(len(statuses), 1)
        self.assertFalse(statuses[0]['telemetry_fresh'])
        self.assertFalse(statuses[0]['armed'])
        self.assertIn('Mapping remains available', statuses[0]['controller_error'])
        self.assertIn('autonomy', statuses[0])
        dashboard.close.assert_called_once()
