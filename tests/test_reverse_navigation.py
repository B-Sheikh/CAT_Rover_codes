"""Reverse manoeuvres and rear collision vetoes without hardware motion."""
import math
import unittest
from unittest.mock import patch
import numpy as np
from test_footprint_navigation import config
from footprint_navigation import FootprintGrid
from lidar_navigation import LidarMission
from motion_control import observed_path_clear
from simulate import scene_scan
from lidar import Scan
from navigation import collision_free

class ReverseTests(unittest.TestCase):
    def test_recorded_return_route_survives_search_timeout_but_not_new_obstacle(self):
        c=config();m=LidarMission(c);m.grid.free[:]=True
        m.travelled_poses.extend((i*.1,0.,0.) for i in range(11))
        m.odom.pose=(1.,0.,0.)
        with patch.object(m.grid,'plan',return_value=[]):
            path=m.plan_to_goal((0.,0.))
            self.assertTrue(path)
            self.assertEqual(path[-1],(0.,0.))
            self.assertEqual(m.route_reason,'VALIDATED_TRAVELLED_ROUTE')
            x,y=m.grid.cell(.5,0);m.grid.occupied[y,x]=True
            self.assertEqual(m.plan_to_goal((0.,0.)),[])
            m.grid.occupied[y,x]=False;m.grid.free[y,x]=False
            self.assertEqual(m.plan_to_goal((0.,0.)),[])

    def test_observed_free_space_is_retained_when_rear_scan_has_no_returns(self):
        c=config();g=FootprintGrid(c)
        g.update((0,0,0),scene_scan((0,0,0),c,0,[]))
        observed=g.free.copy()
        g.update((.4,0,0),Scan((),.1,360))
        self.assertTrue(g.free[observed].all())

    def test_reverse_goal_keeps_orientation_and_checks_rear_obstacles(self):
        c=config();c.update(waypoints=[[-1,0]],waypoint_names=['Behind'],operator_confirm_stations=False)
        m=LidarMission(c);scan=scene_scan((0,0,0),c,0,[])
        left,right=m.step(scan,0,True)
        self.assertLess(left,0);self.assertLess(right,0)
        m.grid.free[:]=True
        self.assertTrue(observed_path_clear((0,0,0),[(0,0),(-1,0)],m.grid))
        self.assertFalse(collision_free((0,0,0),-.1,-.1,Scan(((-.33,0),),0,360),m.grid,c))
        # Explicitly blocked rear sweep must veto the reverse request.
        with patch('lidar_navigation.collision_free',return_value=False):
            self.assertEqual(m.step(scan,.1,True),(0,0))

    def test_exit_pickup_alcove_in_reverse_then_reach_ninety_degree_drop(self):
        c=config();c.update(waypoints=[[-.8,1]],waypoint_names=['Drop'],operator_confirm_stations=False,
                            navigation_min_inner_ratio=.3,no_progress_timeout_s=60,mission_timeout_s=120)
        m=LidarMission(c);g=m.grid;g.free[:]=True
        yy,xx=np.mgrid[:g.n,:g.n];wx=g.origin+(xx+.5)*g.res;wy=g.origin+(yy+.5)*g.res
        # Open room behind a narrow pickup slot; front and side walls prevent
        # turning at the pickup position. A reverse exit is necessary.
        g.occupied[:]=((wx>-.1)&(wx<.42)&(abs(abs(wy)-.325)<g.res)) | ((abs(wx-.4)<g.res)&(abs(wy)<.34))
        g.inflate();truth=(0.,0.,0.);reversed_once=False
        with patch.object(m.odom,'update',return_value=True),patch.object(g,'update'):
            for i in range(240):
                now=i*.1;m.odom.pose=truth
                scan=scene_scan(truth,c,now,[])
                l,r=m.step(scan,now,True)
                if m.complete:break
                lv=l/c['lidar_drive_max_pwm']*c['max_wheel_mps'];rv=r/c['lidar_drive_max_pwm']*c['max_wheel_mps']
                v,w=(lv+rv)/2,(rv-lv)/c['track_width_m'];reversed_once|=v<-.001
                x,y,a=truth;truth=(x+v*math.cos(a+w*.05)*.1,y+v*math.sin(a+w*.05)*.1,a+w*.1)
                self.assertTrue(g.pose_clear(truth),truth)
                m.odom.v=v;m.odom.w=w
        self.assertTrue(reversed_once)
        self.assertTrue(m.complete,(m.state,m.route_reason,truth))
