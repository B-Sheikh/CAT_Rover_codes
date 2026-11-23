"""A temporary missing route is distinct from invalid localization."""
import time
import unittest
from unittest.mock import Mock, patch

import test_autonomy_web as fixtures
from test_footprint_navigation import config
from test_map_display import wait_snapshot
from autonomy_web import MappingWorker
from lidar_navigation import LidarMission
from footprint_navigation import FootprintGrid
from motion_control import observed_path_clear, soften_path
from simulate import scene_scan


class RouteControlTests(unittest.TestCase):
    def setUp(self):
        self.f=fixtures.SharedControlTests();self.f.setUp()
        self.addCleanup(self.f.doCleanups)
        self.f.prepare();self.f.tick()
        self.f.clock+=.1;self.f.tick(mode=3,epoch=2)
        self.f.clock+=.25;self.update()

    def update(self,**values):
        self.f.action('auto_heartbeat')
        self.f.control.worker.snapshot.update(computed=self.f.clock,scan_received=self.f.clock,**values)
        return self.f.tick(mode=3,epoch=2)

    def wait_route(self):
        return self.update(state='WAIT_ROUTE',ready=True,reachable=False,pwm=(0,0),
                           route_reason='SEARCH_BUDGET_NO_PROGRESS',error='Waiting for an observed route')

    def test_no_route_with_fresh_pose_waits_longer_than_tracking_recovery(self):
        self.wait_route()
        for _ in range(8):
            self.f.clock+=.2
            status=self.wait_route()
            self.assertTrue(self.f.control.active)
            self.assertTrue(status['autonomy']['waiting_for_route'])
            self.assertIsNone(self.f.control.hold_since)
            self.assertEqual(self.f.link.send_keyboard.call_args.args[1:],(0,0))
        self.f.clock+=.1
        status=self.update(state='FOLLOW',ready=True,reachable=True,error='',pwm=(32,32))
        self.assertTrue(self.f.control.active)
        self.assertFalse(status['autonomy']['waiting_for_route'])
        self.assertEqual(self.f.link.send_keyboard.call_args.args[1:],(32,32))

    def test_route_timeout_retains_destination_and_reports_route_not_sensor_age(self):
        self.wait_route();goal=self.f.control.goal
        self.f.clock+=10.1
        self.wait_route()
        self.assertFalse(self.f.control.active)
        self.assertEqual(self.f.control.goal,goal)
        self.assertIn('No observed route after 10s',self.f.control.auto_error)
        self.assertNotIn('trusted scan',self.f.control.auto_error)
        self.assertEqual(self.f.link.request_mode.call_args.args[1],0)

    def test_real_scan_expiry_during_route_wait_still_uses_short_tracking_timeout(self):
        self.wait_route()
        self.f.control.worker.snapshot.update(scan_received=self.f.clock-1)
        self.f.tick(mode=3,epoch=2)
        self.assertIn('fresh LiDAR pose',self.f.control.hold_reason)
        self.f.clock+=.61;self.f.action('auto_heartbeat')
        self.f.tick(mode=3,epoch=2)
        self.assertFalse(self.f.control.active)
        self.assertIn('trusted scan',self.f.control.auto_error)

    def test_operator_stop_and_receiver_takeover_win_during_route_wait(self):
        self.wait_route();self.f.action('stop')
        self.f.tick(mode=3,epoch=2)
        self.assertFalse(self.f.control.active)
        self.assertEqual(self.f.link.request_mode.call_args.args[1],0)


class CheckedPathReuseTests(unittest.TestCase):
    def setUp(self):
        self.cfg=config();self.mission=LidarMission(self.cfg)
        self.mission.grid.free[:]=True;self.mission.grid.inflate()
        self.mission.plan_to_goal((1,0))
        self.mission.odom.pose=(.2,0,0)

    def test_search_failure_can_reuse_only_the_checked_remaining_path(self):
        with patch.object(self.mission.grid,'plan',return_value=[]):
            path=self.mission.plan_to_goal((1,0))
        self.assertEqual(path[0],(.2,0))
        self.assertEqual(path[-1],(1,0))
        self.assertEqual(self.mission.route_reason,'VALIDATED_PREVIOUS_ROUTE')

    def test_new_obstacles_unknown_space_and_changed_goals_reject_cached_route(self):
        for cause in ('obstacle','unknown','changed_goal'):
            self.setUp()
            x,y=self.mission.grid.cell(.6,0)
            if cause=='obstacle':self.mission.grid.occupied[y,x]=True
            if cause=='unknown':self.mission.grid.free[y,x]=False
            with patch.object(self.mission.grid,'plan',return_value=[]):
                path=self.mission.plan_to_goal((0,1) if cause=='changed_goal' else (1,0))
            self.assertEqual(path,[],cause)

    def test_cached_corner_requires_the_full_pivot_sweep_to_be_clear(self):
        g=FootprintGrid(self.cfg);g.free[:]=True
        x,y=g.cell(.36,0);g.occupied[y,x]=True
        self.assertTrue(g.pose_clear((0,0,0)))
        self.assertFalse(observed_path_clear((0,0,0),[(0,0),(0,1)],g))

    def test_small_lateral_miss_rejoins_recent_route_without_visiting_old_root(self):
        self.mission.odom.pose=(.3,.16,0)
        with patch.object(self.mission.grid,'plan',return_value=[]):
            path=self.mission.plan_to_goal((1,0))
        self.assertEqual(path,[(.3,.16),(1,0)])

    def test_larger_deviation_requires_a_new_plan(self):
        self.mission.odom.pose=(.3,.5,0)
        with patch.object(self.mission.grid,'plan',return_value=[]):
            self.assertEqual(self.mission.plan_to_goal((1,0)),[])

    def test_temporary_block_does_not_erase_route_history(self):
        x,y=self.mission.grid.cell(.6,0)
        with patch.object(self.mission.grid,'plan',return_value=[]):
            self.mission.grid.occupied[y,x]=True
            self.assertEqual(self.mission.plan_to_goal((1,0)),[])
            self.mission.grid.occupied[y,x]=False
            self.assertTrue(self.mission.plan_to_goal((1,0)))

    def test_safe_previous_route_resists_small_replan_jitter(self):
        jitter=[(.2,0),(.5,.08),(1,0)]
        with patch.object(self.mission.grid,'plan',return_value=jitter):
            path=self.mission.plan_to_goal((1,0))
        self.assertEqual(path,[(.2,0),(1,0)])
        self.assertEqual(self.mission.route_reason,'VALIDATED_PREVIOUS_ROUTE')

    def test_corner_shortcut_requires_observed_clearance(self):
        g=self.mission.grid;pose=(0,0,0)
        path=[(0,0),(.25,0),(.25,.25),(1,1)]
        self.assertEqual(soften_path(pose,path,g,.35),[(0,0),(.25,.25),(1,1)])
        x,y=g.cell(.4,.4);g.free[y,x]=False
        self.assertEqual(soften_path(pose,path,g,.35),path)


class WorkerRouteStateTests(unittest.TestCase):
    def test_missing_route_keeps_a_fresh_localization_ready_and_zero_output(self):
        cfg=config();sensor=Mock()
        sensor.get.side_effect=lambda:scene_scan((0,0,0),cfg,time.monotonic()-.05,[])
        def no_route(mission,goal):
            mission.path=[];mission.route_reason='NO_CONNECTED_OBSERVED_ROUTE'
            return []
        with patch('lidar.Lidar',return_value=sensor),patch.object(LidarMission,'plan_to_goal',no_route):
            w=MappingWorker(cfg)
            try:
                wait_snapshot(w,lambda s:s.get('ready'))
                revision=w.command(goal=(1,0),running=True)
                s=wait_snapshot(w,lambda s:s.get('revision')==revision and s.get('state')=='WAIT_ROUTE')
                self.assertTrue(s['ready'])
                self.assertTrue(s['localized'])
                self.assertFalse(s['reachable'])
                self.assertEqual(s['pwm'],(0,0))
            finally:w.close()
