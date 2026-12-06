"""Speed targets, smooth steering, pivot hysteresis and immediate safety stops."""
import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
from motion_control import SmoothFollower
from lidar_navigation import LidarMission, wheel_pwm
from simulate import scene_scan


def config():
    c=json.loads((Path(__file__).resolve().parents[1]/'raspberry_pi/config.example.json').read_text())
    c.update(cruise_mps=.234,navigation_accel_mps2=.3,lidar_angle_sign=1)
    return c


class MotionControlTests(unittest.TestCase):
    def test_minimum_pivot_is_checked_at_100_pwm_and_collision_still_stops(self):
        c=config();c.update(lidar_drive_max_pwm=200,navigation_min_pivot_pwm=100,max_yaw_radps=.65,
                            lidar_rectangular_footprint=True,waypoints=[[0,1]],waypoint_names=['Side'])
        for safe in (True,False):
            m=LidarMission(c);scan=scene_scan((0,0,0),c,0,[])
            with patch('lidar_navigation.collision_free',return_value=safe) as check:
                pwm=m.step(scan,0,True)
            if safe:
                self.assertEqual(pwm,(-100,100))
                self.assertAlmostEqual(check.call_args.args[1],-.125)
                self.assertAlmostEqual(check.call_args.args[2],.125)
            else:self.assertEqual(pwm,(0,0))

    def test_autonomous_ninety_degree_alignment_has_zero_translation(self):
        c=config();m=SmoothFollower()
        for i in range(40):
            l,r=m.command((0,0,0),[(0,0),(0,1)],c,i*.05,1.)
            m.commit(l,r,c)
            self.assertAlmostEqual(l+r,0)
        self.assertTrue(m.aligning)
        self.assertLess(l,0);self.assertGreater(r,0)

    def test_obstacle_avoidance_selects_only_the_checked_rolling_side(self):
        for direction in (1,-1):
            c=config();c.update(lidar_rectangular_footprint=True,waypoints=[[1,0]],waypoint_names=['Goal'],navigation_min_inner_ratio=.3)
            m=LidarMission(c);m.motion.commit(.12,.12,c);m.motion.last=0
            scan=scene_scan((0,0,0),c,.1,[])
            def clear(pose,l,r,*args):return direction*(r-l)>.001 and l>0 and r>0
            with patch('lidar_navigation.collision_free',side_effect=clear):
                left,right=m.step(scan,.1,True)
            self.assertEqual(m.state,'AVOID_OBSTACLE')
            self.assertGreater(direction*(right-left),0)
            self.assertGreaterEqual(min(left,right),.3*max(left,right)-1)
            self.assertLessEqual(abs(m.motion.w),c['navigation_yaw_accel_radps2']*.1+1e-9)
            # No candidate bypasses a complete live-obstacle veto.
            with patch('lidar_navigation.collision_free',return_value=False):
                self.assertEqual(m.step(scan,.11,True),(0,0))
            self.assertEqual(m.state,'BLOCKED')

    def command(self, motion, cfg, now, angle=0):
        path=[(0.,0.),(2*math.cos(angle),2*math.sin(angle))]
        wheels=motion.command((0.,0.,0.),path,cfg,now,2.)
        motion.commit(*wheels,cfg)
        return wheels

    def settle(self, angle):
        c=config();m=SmoothFollower()
        for i in range(80):self.command(m,c,i*.05,angle)
        return m

    def test_straight_cruise_is_50_percent_higher_without_raising_wheel_cap(self):
        cfg=config();m=self.settle(0)
        self.assertAlmostEqual(m.v/.156,1.5)
        self.assertAlmostEqual(m.w,0)
        self.assertEqual(wheel_pwm(m.v,m.v,cfg),(60,60))
        self.assertEqual(cfg['lidar_drive_max_pwm'],64)
        self.assertEqual(cfg['max_wheel_mps'],.25)

    def test_no_forward_pivot_jump_at_old_steering_threshold(self):
        before,after=self.settle(.54),self.settle(.56)
        self.assertGreater(before.v,.09)
        self.assertGreater(after.v,.09)
        self.assertLess(abs(before.v-after.v),.01)
        self.assertGreater(after.v-after.w*.2,0)

    def test_acceleration_and_turn_changes_are_bounded(self):
        c=config();m=SmoothFollower()
        for i in range(60):
            old_v,old_w=m.v,m.w
            angle=1.4 if 10<=i<35 else -.4
            left,right=self.command(m,c,i*.1,angle)
            dt=.05 if i==0 else .1
            self.assertLessEqual(abs(m.v-old_v),c['navigation_accel_mps2']*dt+1e-9)
            self.assertLessEqual(abs(m.w-old_w),c['navigation_yaw_accel_radps2']*dt+1e-9)
            self.assertLessEqual(max(abs(left),abs(right)),c['max_wheel_mps'])

    def test_small_heading_noise_does_not_reverse_wheels(self):
        c=config();m=SmoothFollower();yaw=[]
        for i in range(80):
            left,right=self.command(m,c,i*.1,.03 if i%2 else -.03)
            self.assertGreaterEqual(left,0)
            self.assertGreaterEqual(right,0)
            if i>10:yaw.append(m.w)
        self.assertLess(max(map(abs,yaw)),.015)

    def test_pivot_hysteresis_and_long_pause_restart_from_zero(self):
        c=config();m=SmoothFollower()
        self.command(m,c,0,math.radians(80));self.assertTrue(m.aligning)
        self.command(m,c,.1,math.radians(65));self.assertTrue(m.aligning)
        self.command(m,c,.2,math.radians(39));self.assertFalse(m.aligning)
        self.command(m,c,1.,0)
        self.assertLessEqual(m.v,c['navigation_accel_mps2']*.05+1e-9)
        self.assertLessEqual(abs(m.w),c['navigation_yaw_accel_radps2']*.05+1e-9)

    def test_collision_and_arrival_bypass_ramps_and_stop_immediately(self):
        c=config();c.update(waypoints=[[1,0]],waypoint_names=['Goal'],operator_confirm_stations=False)
        m=LidarMission(c);m.motion.commit(c['cruise_mps'],c['cruise_mps'],c)
        scan=scene_scan((0,0,0),c,0,[])
        with patch('lidar_navigation.collision_free',return_value=False):
            self.assertEqual(m.step(scan,0,True),(0,0))
        self.assertEqual(m.motion.v,0)
        self.assertEqual(m.motion.w,0)
        m.motion.commit(c['cruise_mps'],c['cruise_mps'],c);m.cfg['waypoints']=[[0,0]]
        self.assertEqual(m.step(scan,.1,True),(0,0))
        self.assertTrue(m.complete)
        self.assertEqual(m.motion.v,0)

    def test_checked_pivot_keeps_turning_when_forward_arc_does_not_fit(self):
        c=config();c.update(lidar_rectangular_footprint=True,waypoints=[[1,1]],waypoint_names=['Goal'])
        m=LidarMission(c);scan=scene_scan((0,0,0),c,0,[])
        def only_pivot(pose,left,right,*args):
            return abs(left+right)<1e-9
        with patch('lidar_navigation.collision_free',side_effect=only_pivot):
            left,right=m.step(scan,0,True)
        self.assertLess(left,0)
        self.assertGreater(right,0)
        self.assertEqual(m.state,'TURN_IN_PLACE')
        self.assertAlmostEqual(m.motion.v,0)
        self.assertGreater(m.motion.w,0)

    def test_corner_target_is_not_skipped_by_long_lookahead(self):
        c=config();m=SmoothFollower()
        path=[(0.,0.),(.1,0.),(.2,0.),(.2,.1),(.2,.2),(.2,.5)]
        left,right=m.command((0.,0.,0.),path,c,0,1.)
        self.assertAlmostEqual(left,right)

    def test_slower_checked_arc_continues_instead_of_stopping(self):
        c=config();c.update(lidar_rectangular_footprint=True,waypoints=[[1,1]],waypoint_names=['Goal'])
        m=LidarMission(c);m.motion.commit(.16,.20,c)
        m.motion.last=0
        scan=scene_scan((0,0,0),c,.1,[])
        checked=[]
        def clearance(pose,left,right,*args):
            checked.append((left,right))
            return 0<(left+right)/2<.13
        with patch('lidar_navigation.collision_free',side_effect=clearance):
            left,right=m.step(scan,.1,True)
        self.assertGreater(left+right,0)
        self.assertGreater(right-left,0)
        self.assertEqual(m.state,'FOLLOW')
        self.assertLess(m.motion.v,.13)
        self.assertGreater(len(checked),1)
        self.assertAlmostEqual(checked[-1][0]/checked[-1][1],checked[0][0]/checked[0][1])

    def test_turn_reaches_goal_with_unequal_wheel_response(self):
        c=config();c.update(lidar_rectangular_footprint=True,lidar_self_mask_enabled=True,
                            operator_confirm_stations=False,waypoints=[[.2,.8]],waypoint_names=['Goal'])
        m=LidarMission(c);truth=(0.,0.,0.)
        # Powered inside wheels take a wider, slower arc than a pivot.
        for i in range(400):
            now=i*.1
            left,right=m.step(scene_scan(truth,c,now,[]),now,True)
            self.assertNotEqual(m.state,'BLOCKED')
            if m.complete:break
            # Unequal physical responses force continuous LiDAR-based correction.
            l=left/c['lidar_drive_max_pwm']*c['max_wheel_mps']*.92
            r=right/c['lidar_drive_max_pwm']*c['max_wheel_mps']*.98
            v,w=(l+r)/2,(r-l)/c['track_width_m'];x,y,a=truth
            truth=(x+v*math.cos(a+w*.05)*.1,y+v*math.sin(a+w*.05)*.1,a+w*.1)
        self.assertTrue(m.complete,(m.state,truth))
        self.assertLess(math.dist(truth[:2],c['waypoints'][0]),c['goal_tolerance_m'])
