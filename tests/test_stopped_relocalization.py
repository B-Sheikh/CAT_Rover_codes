"""Lost tracking may recover availability while STOP; never resumes a trip."""
import threading
import time
import unittest
from unittest.mock import Mock,patch
from test_footprint_navigation import config
from test_map_display import wait_snapshot
from autonomy_web import MappingWorker
from simulate import scene_scan

class StoppedRecoveryTests(unittest.TestCase):
    def test_worker_requires_verified_stop_and_keeps_map_after_gap(self):
        c=config();blocked=threading.Event();sensor=Mock()
        sensor.get.side_effect=lambda:None if blocked.is_set() else scene_scan((0,0,0),c,time.monotonic()-.05,[])
        with patch('lidar.Lidar',return_value=sensor):
            w=MappingWorker(c)
            try:
                first=wait_snapshot(w,lambda s:s.get('ready'));map_id=first['map_id']
                blocked.set();time.sleep(.85);blocked.clear()
                failed=wait_snapshot(w,lambda s:s.get('state')=='FAULT')
                self.assertFalse(failed['ready'])
                self.assertEqual(failed['map_id'],map_id)
                end=time.monotonic()+4
                while time.monotonic()<end:
                    w.set_stationary(True)
                    s=w.get()
                    if s.get('ready'):break
                    time.sleep(.04)
                self.assertTrue(s.get('ready'),s.get('error'))
                self.assertEqual(s['map_id'],map_id)
                self.assertEqual(s['pwm'],(0,0))
                self.assertFalse(w.running)
            finally:w.close()
