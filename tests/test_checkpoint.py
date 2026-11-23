import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
from urllib.request import Request, urlopen
from urllib.error import HTTPError
import re
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
from checkpoint_mapping import match_scan,save_checkpoint
from checkpoint_drive import CheckpointMission
from dashboard import Dashboard
from lidar import Scan
from navigation import Grid
from odometry import Odometry
from protocol import Telemetry
from simulate import scene_scan
import checkpoint_drive


def config():
    c=json.loads((Path(__file__).resolve().parents[1]/'raspberry_pi/config.example.json').read_text())
    c['lidar_angle_sign']=1
    return c


class CheckpointTests(unittest.TestCase):
    def test_corrects_translation_and_rotation(self):
        c=config();a=scene_scan((0,0,0),c,0,[(1.2,.8,.2)])
        true=(.08,.02,.04);b=scene_scan(true,c,1,[(1.2,.8,.2)])
        pose,quality=match_scan(a,b,(0,0,0),(.12,-.01,.065))
        self.assertLess(math.dist(pose[:2],true[:2]),.018)
        self.assertLess(abs(pose[2]-true[2]),.012)
        self.assertLess(quality['rmse_m'],.055)

    def test_rejects_single_wall_and_no_overlap(self):
        wall=Scan(tuple((i/100,1) for i in range(200)),0,0)
        with self.assertRaises(RuntimeError):match_scan(wall,wall,(0,0,0),(0,0,0))
        c=config();a=scene_scan((0,0,0),c,0,[])
        with self.assertRaises(RuntimeError):match_scan(a,a,(0,0,0),(8,8,0))

    def test_rejects_rotationally_ambiguous_circular_room(self):
        circle=Scan(tuple((2*math.cos(a),2*math.sin(a)) for a in np.linspace(0,2*math.pi,360,endpoint=False)),0,0)
        with self.assertRaises(RuntimeError):match_scan(circle,circle,(0,0,0),(0,0,0))

    def test_saved_map_and_path(self):
        c=config();s=scene_scan((0,0,0),c,0,[]);g=Grid(c);g.update((0,0,0),s)
        with tempfile.TemporaryDirectory() as d:
            path=g.plan((0,0,0),(1,0));save_checkpoint(d,1,g,(0,0,0),(0,0,0),s,path,None)
            self.assertEqual(len(list(Path(d).iterdir())),4)
            data=json.loads((Path(d)/'checkpoint_0001.json').read_text())
            self.assertEqual(len(data['path']),len(path))
            with np.load(Path(d)/'checkpoint_0001.npz') as saved:
                np.testing.assert_array_equal(saved['occupied'],g.occupied)

    def test_stopped_processing_step_limit_and_manual_invalidation(self):
        c=config();od=Odometry(c)
        with tempfile.TemporaryDirectory() as d:
            m=CheckpointMission(c,d)
            try:
                m.action('auto',0)
                def p(t,n=0,mode=2):return Telemetry(int(t*1000),1,mode,0,(n,)*4,(1500,)*4,t)
                self.assertEqual(m.tick(p(.1),scene_scan((0,0,0),c,.1,[]),od,.1),(0,0))
                self.assertEqual(m.tick(p(.8),scene_scan((0,0,0),c,.8,[]),od,.8),(0,0))
                self.assertEqual(m.state,'MATCH_AND_PLAN')
                m.future.result(timeout=8)
                self.assertEqual(m.tick(p(.9),scene_scan((0,0,0),c,.9,[]),od,.9),(0,0))
                self.assertEqual(m.state,'MOVE')
                self.assertGreater(max(m.tick(p(1),scene_scan((0,0,0),c,1,[]),od,1)),0)
                self.assertEqual(m.tick(p(2),scene_scan((0,0,0),c,2,[]),od,2),(0,0))
                self.assertEqual(m.state,'SETTLE')
                m.action('manual',2);m.tick(p(2.1,1,1),None,od,2.1)
                self.assertEqual(m.state,'FAULT')
                m.action('auto',3);self.assertFalse(m.enabled)
            finally:m.close()

    def test_stale_scan_and_movement_during_processing_rejected(self):
        c=config();od=Odometry(c)
        with tempfile.TemporaryDirectory() as d:
            m=CheckpointMission(c,d)
            try:
                m.action('auto',0)
                p=Telemetry(1000,1,2,0,(0,)*4,(1500,)*4,1)
                with self.assertRaises(RuntimeError):m.tick(p,None,od,1)
                m.tick(p,scene_scan((0,0,0),c,1,[]),od,1)
                p=Telemetry(1800,1,2,0,(0,)*4,(1500,)*4,1.8)
                m.tick(p,scene_scan((0,0,0),c,1.8,[]),od,1.8)
                p=Telemetry(1900,1,2,0,(1,)*4,(1500,)*4,1.9)
                with self.assertRaises(RuntimeError):m.tick(p,scene_scan((0,0,0),c,1.9,[]),od,1.9)
            finally:m.close()

    def test_dashboard_requires_token_and_queues_manual(self):
        d=Dashboard(0)
        try:
            url=f'http://127.0.0.1:{d.server.server_port}'
            with urlopen(url) as r:page=r.read().decode()
            token=re.search("const token='([^']+)'",page)[1]
            try:urlopen(Request(url+'/command',data=b'{"action":"manual"}'))
            except HTTPError as exc:self.assertEqual(exc.code,403);exc.close()
            else:self.fail('Unauthenticated command accepted')
            req=Request(url+'/command',data=b'{"action":"manual"}',headers={'X-Rover-Token':token})
            with urlopen(req) as r:self.assertEqual(r.status,202)
            self.assertEqual(d.poll(),'manual')
            self.assertIsNone(d.poll())
        finally:d.close()

    def test_manual_dashboard_works_with_failed_lidar(self):
        clock=[1.0];requests=[];statuses=[];mode=[0];commands=['manual']
        class Link:
            def __init__(self,*args):pass
            def get(self):return Telemetry(round(clock[0]*1000),1,mode[0],0,(0,)*4,(1500,)*4,clock[0])
            def request_mode(self,pkt,value):requests.append(value);mode[0]=value
            def send(self,pkt,l=0,r=0):self_assert.assertEqual((l,r),(0,0))
            def close(self):pass
        class BrokenLidar:
            def __init__(self,*args):pass
            def get(self):raise RuntimeError('disconnected')
            def close(self):pass
        class Dash:
            def __init__(self,*args):pass
            def poll(self):return commands.pop(0) if commands else None
            def publish(self,s):statuses.append(s)
            def close(self):pass
        def sleep(_):
            clock[0]+=.05
            if clock[0]>2:raise KeyboardInterrupt()
        self_assert=self
        with tempfile.TemporaryDirectory() as d, patch.object(sys,'argv',['checkpoint_drive','--maps',d]), \
             patch.object(checkpoint_drive,'load_config',return_value=config()), \
             patch.object(checkpoint_drive,'SerialLink',Link),patch.object(checkpoint_drive,'Lidar',BrokenLidar), \
             patch.object(checkpoint_drive,'Dashboard',Dash),patch.object(checkpoint_drive.signal,'signal'), \
             patch.object(checkpoint_drive.time,'monotonic',side_effect=lambda:clock[0]), \
             patch.object(checkpoint_drive.time,'sleep',side_effect=sleep):
            with self.assertRaises(KeyboardInterrupt):checkpoint_drive.main()
        self.assertIn(1,requests)
        self.assertTrue(any(s['mode_name']=='MANUAL' and not s['request_pending'] for s in statuses))


if __name__=='__main__':unittest.main()
