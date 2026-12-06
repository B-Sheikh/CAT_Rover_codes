"""Partial scans, chassis masking and rectangular motion through narrow passages."""
import json
import math
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
from config import validate
from footprint_navigation import FootprintGrid
from lidar import Scan, convert_scan, scan_usable
from lidar_navigation import LidarMission
from navigation import collision_free
from simulate import scene_scan


def config():
    cfg=json.loads((Path(__file__).resolve().parents[1]/'raspberry_pi/config.example.json').read_text())
    cfg.update(lidar_angle_sign=1,lidar_self_mask_enabled=True,lidar_rectangular_footprint=True,
               grid_resolution_m=.025,map_size_m=6.,margin_m=.02)
    return cfg


class PartialScanTests(unittest.TestCase):
    def test_confirmed_edge_frame_mask_excludes_only_the_calibrated_patch(self):
        cfg=config();cfg['lidar_frame_masks']=[[-.315,-.05,-.285,0.]]
        validate(cfg)
        points=[(-.305,-.025),(-.325,-.025),(-.305,-.065)]
        raw=[(15,math.degrees(math.atan2(y,x)),math.hypot(x,y)*1000) for x,y in points]
        scan=convert_scan(raw,cfg,0)
        self.assertEqual(len(scan.frame_points),1)
        self.assertEqual(len(scan.points),2)
        cfg['lidar_self_mask_enabled']=False
        self.assertEqual(len(convert_scan(raw,cfg,0).points),3)
        cfg['lidar_frame_masks']=[[-.4,-.05,-.285,0.]]
        with self.assertRaises(ValueError):validate(cfg)

    def test_coverage_never_gates_a_fresh_scan(self):
        cfg=config()
        for legacy_limit in (0, 1, 12, 360):
            cfg['lidar_max_gap_deg']=legacy_limit
            scan=convert_scan([(15,i/2,2000) for i in range(140)],cfg,0)
            self.assertGreater(scan.max_gap_deg,280)
            self.assertTrue(scan_usable(scan,cfg,.1))
        self.assertFalse(scan_usable(scan,cfg,1))
        self.assertFalse(scan_usable(Scan((),0,360),cfg,0))
        validate(cfg)

    def test_frame_returns_only_inside_configured_chassis_are_masked(self):
        cfg=config()
        scan=convert_scan([(15,0,200),(15,90,200),(15,90,260),(15,0,400)],cfg,0)
        self.assertEqual(len(scan.frame_points),2)
        self.assertEqual(len(scan.points),2)
        self.assertAlmostEqual(scan.points[0][1],.26)
        self.assertAlmostEqual(scan.points[1][0],.4)
        cfg['lidar_x_m']=.2
        scan=convert_scan([(15,0,200)],cfg,0)
        self.assertEqual(len(scan.frame_points),0)
        self.assertAlmostEqual(scan.points[0][0],.4)

    def test_masked_points_do_not_mark_the_frame_as_an_obstacle(self):
        cfg=config()
        raw=[(15,i,2000) for i in range(360)] + [(15,0,150),(15,90,150)]
        scan=convert_scan(raw,cfg,0)
        grid=FootprintGrid(cfg)
        grid.update((0,0,0),scan)
        for point in scan.frame_points:
            x,y=grid.cell(*point)
            self.assertFalse(grid.occupied[y,x])

    def test_localization_works_with_a_large_frame_occluded_sector(self):
        cfg=config()
        cfg.update(operator_confirm_stations=False, waypoints=[[.7,0]], waypoint_names=['Goal'])
        mission=LidarMission(cfg)
        for i in range(8):
            truth=(i*.006,0.,i*.002)
            full=scene_scan(truth,cfg,i*.1,[])
            visible=tuple((x,y) for x,y in full.points if abs(math.atan2(y,x))<math.radians(105))
            scan=Scan(visible,i*.1,150.)
            mission.step(scan,i*.1)
        self.assertLess(math.dist(mission.odom.pose[:2],truth[:2]),.015)
        # Blind space beyond the current physical footprint remains unknown.
        x,y=mission.grid.cell(-.8,0)
        self.assertFalse(mission.grid.free[y,x])
        self.assertFalse(mission.grid.occupied[y,x])


    def test_closed_loop_navigation_in_a_frame_occluded_narrow_corridor(self):
        cfg=config()
        cfg.update(operator_confirm_stations=False,waypoints=[[.6,0]],waypoint_names=['Goal'])
        mission=LidarMission(cfg)
        truth=(0.,0.,0.)
        def scan_at(pose,now):
            x,y,yaw=pose
            raw=[]
            for degrees in range(360):
                # Rear frame occludes 120 degrees. These returns are self-masked.
                if 120<=degrees<=240:
                    raw.append((15,degrees,150))
                    continue
                angle=yaw+math.radians(degrees)
                dx,dy=math.cos(angle),math.sin(angle)
                distances=[]
                if abs(dx)>1e-9:
                    for bound in (-2.,2.):
                        t=(bound-x)/dx
                        if t>0 and -.31<=y+t*dy<=.31:distances.append(t)
                if abs(dy)>1e-9:
                    for bound in (-.31,.31):
                        t=(bound-y)/dy
                        if t>0 and -2<=x+t*dx<=2:distances.append(t)
                raw.append((15,degrees,min(distances,default=6)*1000))
            return convert_scan(raw,cfg,now)
        for i in range(160):
            now=i*.1
            scan=scan_at(truth,now)
            left,right=mission.step(scan,now,True)
            if mission.complete:break
            l,r=left/64*cfg['max_wheel_mps']*.94,right/64*cfg['max_wheel_mps']*.97
            v,w=(l+r)/2,(r-l)/cfg['track_width_m']
            x,y,a=truth
            truth=(x+v*math.cos(a+w*.05)*.1,y+v*math.sin(a+w*.05)*.1,a+w*.1)
            lateral_extent=cfg['body_length_m']/2*abs(math.sin(truth[2]))+cfg['body_width_m']/2*abs(math.cos(truth[2]))
            self.assertLess(abs(truth[1])+lateral_extent,.31,'Actual chassis intersects corridor wall')
        self.assertTrue(mission.complete,(mission.state,mission.odom.pose,truth))
        self.assertLess(math.dist(truth[:2],(.6,0)),cfg['goal_tolerance_m']+.025)
        self.assertGreater(scan.max_gap_deg,120)


class RectangularPlanningTests(unittest.TestCase):
    def setUp(self):
        self.cfg=config()
        self.grid=FootprintGrid(self.cfg)
        self.grid.free[:]=True
        self.points=tuple((x,y) for y in (-.31,.31) for x in np.arange(-2.5,2.5,.0125))
        for x,y in self.points:
            cx,cy=self.grid.cell(x,y)
            self.grid.occupied[cy,cx]=True
        self.grid.inflate()
        self.scan=Scan(self.points,0,0)

    def test_follows_corridor_that_fits_width_but_not_circumscribed_circle(self):
        self.assertTrue(self.grid.pose_clear((0,0,0)))
        self.assertFalse(self.grid.pose_clear((0,0,math.pi/2)))
        path=self.grid.plan((0,0,0),(1,0))
        self.assertTrue(path)
        self.assertLess(math.dist(path[-1],(1,0)),.04)
        self.assertTrue(collision_free((0,0,0),.08,.08,self.scan,self.grid,self.cfg))
        self.assertFalse(collision_free((0,0,0),-.08,.08,self.scan,self.grid,self.cfg))

    def test_pivot_checks_intermediate_corner_sweep(self):
        grid=FootprintGrid(self.cfg)
        grid.free[:]=True
        # End headings fit, but a chassis corner sweeps into this point around 45 degrees.
        obstacle=(.36,0.)
        cx,cy=grid.cell(*obstacle)
        grid.occupied[cy,cx]=True
        self.assertTrue(grid.pose_clear((0,0,0)))
        self.assertTrue(grid.pose_clear((0,0,math.pi/2)))
        self.assertFalse(grid.masks_clear(grid.cell(0,0),grid.state_masks(0,1)))

    def test_side_obstacle_and_unknown_ahead_remain_blocked(self):
        self.assertFalse(self.grid.pose_clear((0,.1,0)))
        cx,_=self.grid.cell(.375,0)
        self.grid.free[:,cx:]=False
        self.assertFalse(collision_free((0,0,0),.08,.08,self.scan,self.grid,self.cfg))
        self.assertEqual(self.grid.plan((0,0,0),(1,0)),[])

    def test_front_stopping_envelope_and_moving_away_from_rear_obstacle(self):
        grid=FootprintGrid(self.cfg)
        grid.free[:]=True
        grid.inflate()
        rear=Scan(((-.5,0.),),0,359)
        self.assertTrue(collision_free((0,0,0),.08,.08,rear,grid,self.cfg))
        front=Scan(((.4,0.),),0,359)
        self.assertFalse(collision_free((0,0,0),.08,.08,front,grid,self.cfg))

    def test_in_place_turns_do_not_cut_through_blind_space(self):
        grid=FootprintGrid(self.cfg)
        grid.free[:]=True
        cx,cy=grid.cell(0.,.36)
        grid.free[cy,cx]=False
        self.assertFalse(grid.masks_clear(grid.cell(0,0),grid.state_masks(0,1)))


class ClearanceCacheTests(unittest.TestCase):
    def test_measured_side_hit_does_not_fill_the_entire_occupancy_cell(self):
        cfg=config();cfg.update(grid_resolution_m=.05,margin_m=.03)
        g=FootprintGrid(cfg);g.free[:]=True
        scan=Scan(((0,.285),),0,359)
        g.update((0,0,0),scan)
        self.assertTrue(g.pose_clear((0,0,0)))
        self.assertTrue(g.pose_clear((.15,0,0)))
        self.assertFalse(g.pose_clear((0,0,math.pi/4)))
        self.assertTrue(g.plan((0,0,0),(1,0)))
        close=FootprintGrid(cfg);close.free[:]=True
        close.update((0,0,0),Scan(((0,.27),),0,359))
        self.assertFalse(close.pose_clear((0,0,0)))

    def test_reobserved_hit_bounds_do_not_accumulate_old_scan_noise(self):
        cfg=config();cfg.update(grid_resolution_m=.05,margin_m=.02)
        g=FootprintGrid(cfg);g.free[:]=True
        g.update((0,0,0),Scan(((0,.265),(0,.268)),0,359))
        self.assertFalse(g.pose_clear((0,0,0)))
        # All points share one cell, but the newly observed surface lies outside
        # the configured 2 cm clearance. Old extremes must not thicken it forever.
        self.assertEqual(g.cell(0,.265),g.cell(0,.285))
        g.update((0,0,0),Scan(((0,.285),(0,.288)),.1,359))
        self.assertTrue(g.pose_clear((0,0,0)))
        bounds=g.hit_bounds[g.cell(0,.285)[1],g.cell(0,.285)[0]].copy()
        g.update((0,0,0),Scan((),.2,360))
        self.assertTrue(np.array_equal(bounds,g.hit_bounds[g.cell(0,.285)[1],g.cell(0,.285)[0]]))

    def test_clearance_prefix_can_leave_a_tight_turning_position(self):
        cfg=config();cfg.update(grid_resolution_m=.05,margin_m=.03)
        g=FootprintGrid(cfg);g.free[:]=True
        g.update((0,0,0),Scan(((0,.285),),0,359))
        path=g.plan((0,0,0),(1,1))
        self.assertTrue(path)
        self.assertEqual(g.plan_reason,'STRAIGHT_CLEARANCE_PREFIX')
        self.assertEqual(path[0],(0,0))
        self.assertAlmostEqual(path[-1][1],0)
        self.assertGreater(path[-1][0],.1)

    def test_old_hits_clear_only_after_three_consecutive_observed_free_scans(self):
        g=FootprintGrid(config());cell=g.cell(.6,0);cx,cy=cell
        hit=Scan(((.6,0),),0,359);through=Scan(((1,0),),0,359)
        g.update((0,0,0),hit)
        for _ in range(2):g.update((0,0,0),through)
        self.assertTrue(g.occupied[cy,cx])
        g.update((0,0,0),through)
        self.assertFalse(g.occupied[cy,cx])
        self.assertTrue(g.free[cy,cx])
        self.assertTrue(np.isnan(g.hit_bounds[cy,cx]).all())

    def test_hits_dominate_crossing_rays_and_blind_cells_do_not_clear(self):
        g=FootprintGrid(config());cx,cy=g.cell(.6,0)
        g.update((0,0,0),Scan(((.6,0),),0,359))
        for _ in range(4):
            g.update((0,0,0),Scan(((1,0),)*30+((.6,0),),0,359))
        self.assertTrue(g.occupied[cy,cx])
        for _ in range(6):g.update((0,0,0),Scan((),0,360))
        self.assertTrue(g.occupied[cy,cx])

    def test_unobserved_gap_interrupts_obstacle_clearing(self):
        g=FootprintGrid(config());cx,cy=g.cell(.6,0)
        g.update((0,0,0),Scan(((.6,0),),0,359))
        through=Scan(((1,0),),0,359)
        for _ in range(2):g.update((0,0,0),through)
        g.update((0,0,0),Scan((),0,360))
        g.update((0,0,0),through)
        self.assertTrue(g.occupied[cy,cx])

    def test_vectorized_clearance_matches_individual_swept_rectangles(self):
        cfg=config();g=FootprintGrid(cfg)
        rng=np.random.default_rng(12)
        g.free[:]=True
        for x,y in rng.integers(90,145,size=(20,2)):
            g.occupied[y,x]=True
        g.free[107:109,100:130]=False
        bounds=(90,90,150,150)
        for heading,turn in ((0,0),(1,0),(3,0),(0,1),(6,1)):
            masks=g.state_masks(heading,turn)
            cached=g.allowed_for_masks(masks,bounds)
            for x,y in rng.integers(90,150,size=(30,2)):
                self.assertEqual(bool(cached[y-90,x-90]),g.masks_clear((x,y),masks))

    def test_distant_unknown_goal_can_have_a_checked_reachable_prefix(self):
        g=FootprintGrid(config());g.free[:]=True
        x,_=g.cell(1.,0.)
        g.free[:,x:]=False;g.inflate()
        path=g.plan((0,0,0),(1.5,0))
        self.assertTrue(path)
        self.assertGreater(path[-1][0],.25)
        self.assertLess(path[-1][0],.75)
        self.assertTrue(all(g.pose_clear((x,y,0.)) for x,y in path))


class MotionEnvelopeTests(unittest.TestCase):
    def test_slow_commands_can_approach_while_fast_commands_reserve_braking_space(self):
        cfg=config();g=FootprintGrid(cfg);g.free[:]=True;g.inflate()
        obstacle=Scan(((.5,0.),),0,359)
        self.assertTrue(collision_free((0,0,0),.02,.02,obstacle,g,cfg))
        self.assertFalse(collision_free((0,0,0),.20,.20,obstacle,g,cfg))
        # A lower new command does not erase the previously measured momentum.
        self.assertFalse(collision_free((0,0,0),.02,.02,obstacle,g,cfg,measured_v=.25))

    def test_measured_pivot_momentum_is_checked_during_a_transition_to_forward(self):
        cfg=config();g=FootprintGrid(cfg);g.free[:]=True;g.inflate()
        obstacle=Scan(((.36,0.),),0,359)
        self.assertTrue(collision_free((0,0,0),.005,.005,obstacle,g,cfg))
        self.assertFalse(collision_free((0,0,0),.005,.005,obstacle,g,cfg,measured_w=.8))
