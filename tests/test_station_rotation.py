import math
import unittest
from unittest.mock import Mock,patch
from dataclasses import replace
from test_motion_control import config
import test_autonomy_web as fixtures
from protocol import Telemetry
from station_rotation import FullRotation,PickupDeparture

class RotationTests(unittest.TestCase):
    def test_measured_twelve_cm_reverse_and_settle_precede_left_rotation(self):
        c=config();c.update(lidar_drive_max_pwm=200,navigation_min_pivot_pwm=100)
        grid=Mock();grid.res=.05;grid.pose_clear.return_value=True
        r=PickupDeparture()
        with patch('station_rotation.collision_free',return_value=True):
            self.assertEqual(r.step((0,0,0),None,grid,c,0),(-100,-100))
            self.assertFalse(r.complete)
            self.assertEqual(r.step((-.12,0,0),None,grid,c,1.5),(0,0))
            self.assertEqual(r.step((-.12,0,0),None,grid,c,2.1),(0,0))
            self.assertTrue(r.reverse_done)
            self.assertEqual(r.step((-.12,0,0),None,grid,c,2.2),(-100,100))
            for degree in range(15,361,15):
                yaw=math.atan2(math.sin(math.radians(degree)),math.cos(math.radians(degree)))
                pwm=r.step((-.12,0,yaw),None,grid,c,2.2+degree/36,0,.6)
            self.assertTrue(r.complete);self.assertEqual(pwm,(0,0))

    def test_known_rear_obstacle_blocks_departure_and_distance_is_bounded(self):
        from footprint_navigation import FootprintGrid
        from lidar import Scan
        c=config();grid=FootprintGrid(c);grid.free[:]=True
        x,y=grid.cell(-.4,0);grid.occupied[y,x]=True
        r=PickupDeparture()
        self.assertEqual(r.step((0,0,0),Scan((),0,360),grid,c,0),(0,0))
        self.assertEqual(r.state,'WAIT_REVERSE_CLEARANCE')
        self.assertFalse(r.reverse_done)
        with self.assertRaisesRegex(RuntimeError,'15 cm'):
            r.step((-.16,0,0),Scan((),1,360),grid,c,1)

    def test_measured_full_circle_handles_heading_wrap(self):
        c=config();c.update(lidar_drive_max_pwm=200,navigation_min_pivot_pwm=100)
        grid=Mock();grid.pose_clear.return_value=True
        r=FullRotation()
        with patch('station_rotation.collision_free',return_value=True):
            for degree in range(0,361,15):
                yaw=math.atan2(math.sin(math.radians(degree)),math.cos(math.radians(degree)))
                pwm=r.step((0,0,yaw),None,grid,c,degree/36,0,.6)
                if degree<360:self.assertEqual(pwm,(-100,100));self.assertFalse(r.complete)
            self.assertTrue(r.complete);self.assertEqual(pwm,(0,0))

    def test_full_sweep_and_live_obstacle_veto_rotation(self):
        grid=Mock();grid.pose_clear.return_value=False;r=FullRotation();c=config()
        self.assertEqual(r.step((0,0,0),None,grid,c,0),(0,0))
        self.assertEqual(r.state,'WAIT_ROTATION_CLEARANCE')
        grid.pose_clear.return_value=True
        with patch('station_rotation.collision_free',return_value=False):
            self.assertEqual(r.step((0,0,0),None,grid,c,.1),(0,0))
        with self.assertRaisesRegex(RuntimeError,'timed out'):r.step((0,0,0),None,grid,c,31)

    def test_pickup_hands_directly_to_adaptive_drop_route(self):
        f=fixtures.SharedControlTests();f.setUp()
        try:
            f.action('auto_map');f.action('auto_goal',map_id='map1',frame='map',x=1,y=0)
            f.control.work_points={'pickup':(1,0),'drop':(2,0)};f.control.selected_work_point='pickup'
            f.control.packet=replace(f.control.packet,implements_enabled=True)
            recipe={'verified':True,'lower':{'key':'k','seconds':.1},'close':{'key':'j','seconds':.1},'raise':{'key':'i','seconds':.1}}
            f.action('auto_start',map_id='map1',excavation_recipe=recipe)
            f.tick();f.clock+=.1;f.tick(mode=3,epoch=2)
            f.control.worker.snapshot.update(complete=True)
            p=Telemetry(int(f.clock*1000),2,3,0,(0,)*4,(0,)*4,f.clock,True,False)
            for _ in range(40):
                f.clock+=.1;f.action('auto_heartbeat');f.control.worker.snapshot.update(computed=f.clock,scan_received=f.clock)
                p=replace(p,ms=int(f.clock*1000),received=f.clock,implements_armed=f.control.excavation_cycle is not None)
                f.control.tick(f.link,p,f.clock)
                if f.control.selected_work_point=='drop':break
            self.assertFalse(f.control.post_pickup_spin)
            self.assertEqual(f.control.selected_work_point,'drop')
            self.assertEqual(f.control.goal,(2,0));self.assertTrue(f.control.active)
            self.assertEqual(f.link.send_keyboard.call_args.args[1:],(0,0))
        finally:f.doCleanups()
