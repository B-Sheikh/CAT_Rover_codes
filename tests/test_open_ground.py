"""Destinations are coordinates, not a requirement for nearby LiDAR obstacles."""
import threading
import time
import types
import unittest
from unittest.mock import Mock, patch

import test_autonomy_web as control_tests
from test_map_display import cfg, wait_snapshot, driver_device
from autonomy_web import MappingWorker
from lidar import Lidar, Scan
from simulate import scene_scan


class OpenGroundGoalTests(unittest.TestCase):
    def setUp(self):
        self.f=control_tests.SharedControlTests()
        self.f.setUp()
        self.addCleanup(self.f.doCleanups)
        self.f.action('auto_map')
        s=self.f.control.worker.snapshot
        s.update(state='WAIT_FEATURES',ready=False,localized=False,error='Waiting for positioning features')
        s['map']['cells']=[0]*400
        s['map']['allowed']=[0]*400

    def test_relative_waypoint_initializes_at_stopped_origin_with_no_landmarks(self):
        self.f.action('auto_goal',map_id='map1',frame='relative',x=2.,y=.5)
        self.assertEqual(self.f.control.goal,(2.,.5))
        for _ in range(5):
            self.f.clock+=.2
            status=self.f.tick()
            self.assertEqual(status['autonomy']['goal_status'],'WAIT_LOCALIZATION')
            self.assertTrue(status['autonomy']['can_set_relative'])
            self.assertEqual(status['autonomy']['selected_goal'],(2.,.5))
            self.assertFalse(self.f.control.active)
        with self.assertRaisesRegex(ValueError,'positioning features'):
            self.f.action('auto_start',map_id='map1')
        self.f.link.send_keyboard.assert_not_called()

    def test_map_point_in_grey_space_is_saved_and_can_be_edited_before_ack(self):
        self.f.control.worker.snapshot['revision']=-1
        self.f.action('auto_goal',map_id='map1',frame='map',x=3.,y=1.)
        self.assertEqual(self.f.control.goal,(3.,1.))
        self.f.action('auto_goal',map_id='map1',frame='map',x=2.,y=1.)
        self.assertEqual(self.f.control.goal,(2.,1.))

    def test_known_position_can_start_and_wait_for_a_route(self):
        s=self.f.control.worker.snapshot
        s.update(ready=True,localized=True,computed=self.f.clock,scan_received=self.f.clock)
        self.f.action('auto_goal',map_id='map1',frame='map',x=2.,y=1.)
        self.assertEqual(self.f.control.goal,(2.,1.))
        s['reachable']=False
        self.f.clock+=1.1
        self.f.tick()
        s.update(ready=True,localized=True,computed=self.f.clock,scan_received=self.f.clock)
        self.f.action('auto_start',map_id='map1')
        self.assertTrue(self.f.control.active)

    def test_untracked_manual_motion_requires_a_new_stopped_origin(self):
        self.f.tick(mode=1)
        self.f.tick(mode=0)
        self.f.tick(mode=0)
        with self.assertRaisesRegex(ValueError,'position is unverified'):
            self.f.action('auto_goal',map_id='map1',frame='relative',x=1.,y=0.)
        self.f.clock+=1.1
        self.f.tick(mode=0)
        self.f.action('auto_reset')
        self.f.action('auto_goal',map_id='map2',frame='relative',x=1.,y=0.)
        self.assertEqual(self.f.control.goal,(1.,0.))

    def test_reconnect_after_a_hard_fault_creates_a_new_stopped_reference(self):
        old=self.f.control.worker
        old.snapshot.update(state='FAULT',error='USB disconnected')
        self.f.clock+=1.1;self.f.tick()
        self.f.action('auto_map')
        self.assertTrue(old.closed)
        self.assertIsNot(self.f.control.worker,old)
        self.assertTrue(self.f.control.origin_reference_valid)

    def test_obstacles_bounds_and_old_map_ids_still_reject_bad_targets(self):
        self.f.control.worker.snapshot['map']['cells'][10*20+10]=2
        for extra in (dict(map_id='map1',frame='map',x=0.,y=0.),
                      dict(map_id='map1',frame='map',x=50.,y=0.),
                      dict(map_id='old',frame='map',x=1.,y=0.)):
            with self.assertRaises(ValueError):self.f.action('auto_goal',**extra)


class OpenGroundWorkerTests(unittest.TestCase):
    def test_empty_or_unobservable_ground_keeps_goal_until_landmarks_arrive(self):
        for unobservable in (False,True):
            with self.subTest(unobservable=unobservable):
                config=cfg();landmarks=threading.Event();sensor=Mock()
                def get():
                    now=time.monotonic()-.05
                    if landmarks.is_set():return scene_scan((0,0,0),config,now,[])
                    points=tuple((i*.01,1.) for i in range(180)) if unobservable else ()
                    return Scan(points,now,360.)
                sensor.get.side_effect=get
                with patch('lidar.Lidar',return_value=sensor):
                    worker=MappingWorker(config)
                    try:
                        waiting=wait_snapshot(worker,lambda s:s.get('state')==('WAIT_LOCALIZATION' if unobservable else 'WAIT_FEATURES'))
                        identity=waiting['map_id']
                        self.assertFalse(waiting['ready'])
                        self.assertTrue(all(v==0 for v in waiting['map']['cells']))
                        revision=worker.command(goal=(1.,0.))
                        wait_snapshot(worker,lambda s:s.get('revision')==revision)
                        landmarks.set()
                        ready=wait_snapshot(worker,lambda s:s.get('ready') and s.get('goal')==(1.,0.))
                        self.assertEqual(ready['map_id'],identity)
                        self.assertTrue(ready['reachable'])
                        self.assertEqual(ready['pwm'],(0,0))
                    finally:worker.close()

    def test_missing_driver_still_preserves_a_coordinate_canvas(self):
        with patch('lidar.Lidar',side_effect=RuntimeError('sensor unavailable')):
            worker=MappingWorker(cfg())
            try:
                snapshot=wait_snapshot(worker,lambda s:s.get('state')=='FAULT')
                self.assertIn('map',snapshot)
                self.assertIn('map_id',snapshot)
                self.assertEqual(snapshot['pose'],(0.,0.,0.))
                self.assertFalse(snapshot['ready'])
            finally:worker.close()

    def test_driver_reports_empty_revolutions_without_inventing_free_rays(self):
        device=driver_device()
        device.get_health.return_value=('Good',0)
        device._serial_port.in_waiting=0
        device.iter_measurments.return_value=iter(((True,0,0.,0.),(False,0,90.,0.),(True,0,0.,0.)))
        with patch.dict('sys.modules',rplidar=types.SimpleNamespace(RPLidar=Mock(return_value=device))):
            sensor=Lidar(cfg())
            sensor.thread.join(timeout=2)
            try:
                scan=sensor.get()
                self.assertIsNotNone(scan)
                self.assertEqual(scan.points,())
                self.assertEqual(scan.max_gap_deg,360.)
                self.assertLess(time.monotonic()-scan.received,.5)
                device.iter_measurments.assert_called_once_with(max_buf_meas=0)
            finally:sensor.close()
