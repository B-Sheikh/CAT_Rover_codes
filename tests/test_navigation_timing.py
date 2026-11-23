"""Freshness comes from real measurements; repeated scans and display work stay bounded."""
import json
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import Mock, patch
from urllib.request import urlopen

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
from autonomy_web import MappingWorker
from dashboard import Dashboard
from lidar_navigation import LidarMission
from simulate import scene_scan
from config import validate


def config():
    c=json.loads((Path(__file__).resolve().parents[1]/'raspberry_pi/config.example.json').read_text())
    c['lidar_angle_sign']=1
    return c


def until(worker, predicate):
    end=time.monotonic()+3
    while time.monotonic()<end:
        snapshot=worker.get()
        if predicate(snapshot):return snapshot
        time.sleep(.005)
    raise AssertionError({k:v for k,v in worker.get().items() if k not in ('map','scan_preview')})


class TimingTests(unittest.TestCase):
    def test_duplicate_scan_does_not_rerun_mapping_or_refresh_measurement_age(self):
        cfg=config()
        sensor=Mock()
        scan=scene_scan((0,0,0),cfg,time.monotonic(),[])
        sensor.get.return_value=scan
        calls=[]
        original=LidarMission.step
        def step(mission,*args,**kwargs):
            calls.append(args[0].received)
            return original(mission,*args,**kwargs)
        with patch('lidar.Lidar',return_value=sensor),patch.object(LidarMission,'step',step):
            worker=MappingWorker(cfg)
            try:
                first=until(worker,lambda s:s.get('ready'))
                time.sleep(.07)
                second=worker.get()
                self.assertEqual(len(calls),1)
                self.assertEqual(first['computed'],second['computed'])
                self.assertEqual(second['scan_received'],scan.received)
                revision=worker.command(goal=(.5,0))
                until(worker,lambda s:s.get('revision')==revision)
                self.assertEqual(len(calls),2)
            finally:worker.close()

    def run_delayed_processing(self,delay):
        cfg=config()
        sensor=Mock()
        sensor.get.side_effect=lambda:scene_scan((0,0,0),cfg,time.monotonic()-.08,[])
        original=LidarMission.step
        def step(mission,*args,**kwargs):
            time.sleep(delay)
            return original(mission,*args,**kwargs)
        with patch('lidar.Lidar',return_value=sensor),patch.object(LidarMission,'step',step):
            worker=MappingWorker(cfg)
            try:
                return until(worker,lambda s:s.get('ready') or s.get('state') in ('TRACKING_HOLD','FAULT'))
            finally:worker.close()

    def test_processing_over_200ms_can_be_used_if_scan_is_still_fresh(self):
        snapshot=self.run_delayed_processing(.21)
        self.assertTrue(snapshot['ready'],snapshot.get('error'))
        self.assertGreaterEqual(snapshot['processing_s'],.21)

    def test_scan_that_expires_during_processing_never_authorizes_motion(self):
        snapshot=self.run_delayed_processing(.32)
        self.assertFalse(snapshot['ready'])
        self.assertEqual(snapshot['pwm'],(0,0))
        self.assertEqual(snapshot['state'],'TRACKING_HOLD')

    def test_display_map_version_omits_repeated_arrays_without_mutating_status(self):
        dashboard=Dashboard(0)
        self.addCleanup(dashboard.close)
        base=f'http://127.0.0.1:{dashboard.server.server_port}'
        data={'state':'MONITOR','autonomy':{'map_id':'a','map_version':'a:1','map':{'cells':[1,2]},'pose':[0,0,0]}}
        dashboard.publish(data)
        def get(path):
            with urlopen(base+path) as r:return json.load(r)
        self.assertIn('map',get('/status')['autonomy'])
        self.assertNotIn('map',get('/status?map_version=a%3A1')['autonomy'])
        self.assertIn('map',dashboard.status['autonomy'])
        dashboard.publish({'autonomy':dict(data['autonomy'],map_version='a:2')})
        self.assertIn('map',get('/status?map_version=a%3A1')['autonomy'])
        self.assertIn('map',get('/status?map_version=old')['autonomy'])

    def test_larger_measurement_budget_requires_matching_stopping_budget(self):
        cfg=config()
        cfg['lidar_max_age_s']=.45
        with self.assertRaisesRegex(ValueError,'Reaction budget'):
            validate(cfg)
        cfg['reaction_s']=.85
        validate(cfg)
