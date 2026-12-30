"""LiDAR-only pose estimation and actual USB command interlocks."""
import math
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

from test_core import config
from lidar import Scan
from lidar_navigation import LidarOdometry, LidarMission, UsbDrive, wheel_pwm
from protocol import Telemetry
from simulate import scene_scan


class LidarNavigationTests(unittest.TestCase):
    def test_gap_recovery_needs_three_stable_strict_stopped_matches(self):
        from lidar_navigation import TrackingGapError
        odom=LidarOdometry(config());odom.cfg['lidar_angle_sign']=1
        anchor=scene_scan((0,0,0),odom.cfg,0,[]);odom.update(anchor,0)
        with self.assertRaises(TrackingGapError):
            odom.update(scene_scan((0,0,0),odom.cfg,1,[]),1)
        for i in range(3):
            stamp=1+i*.1;scan=scene_scan((0,0,0),odom.cfg,stamp,[])
            recovered=odom.recover_stopped(scan,stamp)
            self.assertEqual(recovered,i==2)
            if i<2:self.assertIs(odom.previous,anchor)
        self.assertEqual((odom.v,odom.w,odom.speed),(0,0,0))
        self.assertTrue(odom.update(scene_scan((0,0,0),odom.cfg,1.3,[]),1.3))

    def test_recovery_rejects_changed_position_and_bad_match_quality(self):
        odom=LidarOdometry(config());odom.cfg['lidar_angle_sign']=1
        anchor=scene_scan((0,0,0),odom.cfg,0,[]);odom.update(anchor,0)
        scan=scene_scan((0,0,0),odom.cfg,1,[])
        for pose,match in [((.03,0,0),{'rmse_m':.001,'overlap':1}),((0,0,0),{'rmse_m':.04,'overlap':1}),((0,0,0),{'rmse_m':.001,'overlap':.7})]:
            odom.recovery_stamp=None
            with patch('lidar_navigation.register_scan',return_value=(pose,match)):
                self.assertFalse(odom.recover_stopped(scan,1))
            self.assertIs(odom.previous,anchor)
            self.assertEqual(odom.pose,(0,0,0))

    def test_recovery_finds_the_rover_when_it_rolled_and_somebody_stands_close(self):
        cfg=config();cfg['lidar_angle_sign']=1
        rng=__import__('random').Random(2)
        def view(pose,stamp,person=None):
            scan=scene_scan(pose,cfg,stamp,[(.8,.8,.15)]+([person] if person else []))
            points=[(x+rng.gauss(0,.01),y+rng.gauss(0,.01)) for x,y in scan.points[::3]]
            return Scan(tuple(points),stamp,1.)
        for rolled in ((0,0,0),(.12,.01,.10)):
            odom=LidarOdometry(cfg)
            for i in range(12):
                odom.update(view((0,0,0),i*.13),i*.13)
            for i in range(30):
                stamp=5+i*.13
                person=(rolled[0]-.35+.02*(i%5),rolled[1]+.65,.12)
                if odom.recover_stopped(view(rolled,stamp,person),stamp):break
            else:self.fail(f'never recovered from {rolled}')
            self.assertLess(math.dist(odom.pose[:2],rolled[:2]),.03)
            self.assertLess(abs(odom.pose[2]-rolled[2]),.03)
            self.assertEqual((odom.v,odom.w),(0,0))

    def test_recent_trusted_scan_can_replace_rejected_old_keyframe(self):
        from lidar_navigation import ScanTrackingError
        odom=LidarOdometry(config())
        odom.cfg['lidar_angle_sign']=1
        anchor=scene_scan((0,0,0),odom.cfg,0,[])
        recent=scene_scan((0,0,0),odom.cfg,.1,[])
        odom.update(anchor,0);odom.update(recent,.1)
        current=scene_scan((0,0,0),odom.cfg,.2,[])
        with patch('lidar_navigation.register_scan',side_effect=[ScanTrackingError('old view changed'),((.001,0,0),{'rmse_m':.01})]) as match:
            self.assertTrue(odom.update(current,.2))
        self.assertIs(match.call_args_list[0].args[0],anchor)
        self.assertIs(match.call_args_list[1].args[0],recent)
        self.assertIs(odom.reference_scan,current)
        previous=odom.previous;pose=odom.pose
        failed=scene_scan((0,0,0),odom.cfg,.3,[])
        # Without established landmarks, failed scan registration must stop tracking.
        odom.landmarks=type(odom.landmarks)()
        with patch('lidar_navigation.register_scan',side_effect=ScanTrackingError('no trusted match')):
            with self.assertRaises(ScanTrackingError):odom.update(failed,.3)
        self.assertIs(odom.previous,previous)
        self.assertEqual(odom.pose,pose)
        with patch('lidar_navigation.register_scan') as match:
            with self.assertRaisesRegex(RuntimeError,'tracking gap'):
                odom.update(scene_scan((0,0,0),odom.cfg,1.1,[]),1.1)
            match.assert_not_called()

    def setUp(self):
        self.cfg = config()
        self.cfg['lidar_angle_sign'] = 1

    def test_pose_from_scans_without_encoders(self):
        odom = LidarOdometry(self.cfg)
        truth = (0., 0., 0.)
        for i in range(12):
            truth = (i*.008, i*.002, i*.004)
            self.assertTrue(odom.update(scene_scan(truth, self.cfg, i*.1, []), i*.1))
        self.assertLess(math.dist(truth[:2], odom.pose[:2]), .012)
        self.assertLess(abs(truth[2]-odom.pose[2]), .005)
        self.assertFalse(odom.update(odom.previous, 1.15))

    def test_stationary_scans_keep_anchor_and_motion_refreshes_it(self):
        import numpy as np
        from dataclasses import replace
        odom = LidarOdometry(self.cfg)
        anchor = scene_scan((0, 0, 0), self.cfg, 0, [])
        odom.update(anchor, 0)
        rng = np.random.default_rng(12)
        for i in range(1, 16):
            scan = scene_scan((0, 0, 0), self.cfg, i*.1, [])
            points = np.asarray(scan.points)
            scan = replace(scan, points=tuple(map(tuple, points+rng.normal(0, .002, points.shape))))
            odom.update(scan, i*.1)
            self.assertIs(odom.reference_scan, anchor)
            self.assertLess(math.dist(odom.pose[:2], (0, 0)), .01)
        for i in range(1, 16):
            stamp = 1.5+i*.1
            odom.update(scene_scan((i*.01, 0, 0), self.cfg, stamp, []), stamp)
        self.assertIsNot(odom.reference_scan, anchor)
        self.assertLess(abs(odom.pose[0]-.15), .015)

    def test_tracking_stale_gap_and_motion_jump(self):
        for kind in ('stale', 'gap', 'jump'):
            odom = LidarOdometry(self.cfg)
            odom.update(scene_scan((0, 0, 0), self.cfg, 0, []), 0)
            stamp = .8 if kind == 'gap' else .1
            pose = (.18, 0, 0) if kind == 'jump' else (0, 0, 0)
            scan = scene_scan(pose, self.cfg, stamp, [])
            with self.assertRaises(RuntimeError, msg=kind):
                odom.update(scan, 1 if kind == 'stale' else stamp)

    def test_skipped_revolution_can_register_without_accepting_an_old_input_scan(self):
        odom=LidarOdometry(self.cfg)
        odom.update(scene_scan((0,0,0),self.cfg,0,[]),0)
        self.assertTrue(odom.update(scene_scan((.04,0,0),self.cfg,.5,[]),.55))
        self.assertLess(abs(odom.pose[0]-.04),.015)
        with self.assertRaises(RuntimeError):
            odom.update(scene_scan((.04,0,0),self.cfg,.6,[]),1.1)

    def test_degenerate_geometry_stops_before_arming(self):
        # Two parallel walls cannot establish longitudinal motion.
        points = tuple((i*.02, y) for y in (-1., 1.) for i in range(-100, 101))
        with self.assertRaisesRegex(RuntimeError, 'Unobservable'):
            LidarOdometry(self.cfg).update(Scan(points, 0, 1), 0)

    def test_mission_monitor_obstacle_and_station(self):
        mission = LidarMission(self.cfg)
        scan = scene_scan((0, 0, 0), self.cfg, 0, [])
        self.assertEqual(mission.step(scan, 0), (0, 0))
        self.assertEqual(mission.state, 'MONITOR')
        mission.cfg['waypoints'] = [[0, 0]]
        self.assertEqual(mission.step(scan, .1, True), (0, 0))
        self.assertTrue(mission.waiting)
        mission.confirm()
        self.assertTrue(mission.complete)
        self.assertEqual(mission.step(scan, .15, True), (0, 0))
        mission = LidarMission(self.cfg)
        mission.cfg['waypoints'] = [[2, 0]]
        # A newly available reverse/detour route may start slowly, but its
        # actual requested sweep must still clear the isolated front obstacle.
        scan = scene_scan((0, 0, 0), self.cfg, 0, [(0.6, 0, .1)])
        pwm=mission.step(scan, 0, True)
        if pwm!=(0,0):
            from navigation import collision_free
            self.assertTrue(collision_free(mission.odom.pose,mission.motion.v-mission.motion.w*self.cfg['track_width_m']/2,
                                           mission.motion.v+mission.motion.w*self.cfg['track_width_m']/2,
                                           scan,mission.grid,self.cfg,mission.odom.v,mission.odom.w))
        else:self.assertIn(mission.state, ('BLOCKED', 'NO_PATH'))

    def test_pwm_sign_bound_and_zero(self):
        self.assertEqual(wheel_pwm(0, 0, self.cfg), (0, 0))
        self.assertEqual(wheel_pwm(-1, 1, self.cfg), (-64, 64))
        left, right = wheel_pwm(.05, .1, self.cfg)
        self.assertGreater(right, left)
        self.assertGreater(left, 0)

    def packet(self, ms=100, mode=0, epoch=1, fault=2, received=0):
        return Telemetry(ms, epoch, mode, fault, (0,)*4, (0,)*4, received)

    def ready_drive(self):
        drive, link = UsbDrive(), Mock()
        drive.tick(link, self.packet(), 0, (64, 64))
        link.request_mode.assert_called_once()
        link.send_keyboard.assert_not_called()
        pkt = self.packet(200, 3, 2, 0, .1)
        drive.tick(link, pkt, .1, (64, 64))
        link.send_keyboard.assert_called_with(pkt, 0, 0)
        return drive, link

    def test_usb_zero_handshake_and_motion(self):
        drive, link = self.ready_drive()
        pkt = self.packet(450, 3, 2, 0, .35)
        drive.tick(link, pkt, .35, (-32, 32))
        link.send_keyboard.assert_called_with(pkt, -32, 32)

    def test_usb_receiver_stop_reset_fault_epoch_and_stale(self):
        packets = [self.packet(450, 0, 3, 0, .35),
                   self.packet(450, 1, 3, 0, .35),
                   self.packet(10, 3, 2, 0, .35),
                   self.packet(450, 3, 2, 8, .35),
                   self.packet(450, 3, 3, 0, .35),
                   self.packet(450, 3, 2, 0, 0)]
        for pkt in packets:
            drive, link = self.ready_drive()
            link.reset_mock()
            with self.assertRaises(RuntimeError):
                drive.tick(link, pkt, .35, (64, 64))
            link.send_keyboard.assert_not_called()
            link.request_mode.assert_not_called()

    def test_config_rejects_invalid_pwm(self):
        from config import validate
        for value in (0, 256, True, float('nan')):
            self.cfg['lidar_drive_max_pwm'] = value
            with self.assertRaises(ValueError):
                validate(self.cfg)


class AssignedMissionTests(unittest.TestCase):
    def test_ordered_stops_and_required_station_confirmation(self):
        import json
        import tempfile
        from autonomous_drive import load_mission, step_mission

        stops = [
            dict(name='Approach', kind='waypoint', x=.25, y=0),
            dict(name='Sand pile', kind='pickup', x=.5, y=-.2),
            dict(name='Unload', kind='drop', x=.8, y=-.65),
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'mission.json'
            path.write_text(json.dumps(stops))
            cfg, kinds = load_mission(config(), path)
            self.assertEqual(cfg['waypoints'], [[.25, 0], [.5, -.2], [.8, -.65]])
            self.assertTrue(cfg['operator_confirm_stations'])
            path.write_text(json.dumps(stops[1:2]))
            with self.assertRaisesRegex(ValueError, 'drop stop'):
                load_mission(config(), path)
        mission = Mock(waiting=True, waypoint=0)
        mission.step.return_value = (0, 0)
        self.assertEqual(step_mission(mission, None, 1., True, kinds), (0, 0))
        mission.confirm.assert_called_once()
        for index in (1, 2):
            mission.reset_mock()
            mission.waypoint = index
            self.assertEqual(step_mission(mission, None, 1., True, kinds), (0, 0))
            mission.confirm.assert_not_called()


class RunnerCleanupTests(unittest.TestCase):
    def test_tracking_failure_stops_before_closing_usb(self):
        import tempfile
        import time
        from unittest.mock import patch, call
        import autonomous_drive
        cfg = config()
        cfg['hardware_confirmed'] = True
        pkt = Telemetry(100, 2, 3, 0, (0,)*4, (0,)*4, time.monotonic())
        link = Mock(error=None, latest=pkt)
        link.get.return_value = pkt
        sensor = Mock()
        sensor.get.side_effect = lambda: Scan(tuple((2., 0.) for _ in range(360)), time.monotonic(), 1)
        mission = Mock(complete=False, waiting=False, waypoint=0, state='FOLLOW', path=[])
        mission.odom.pose = (0., 0., 0.)
        mission.odom.match = None
        mission.odom.previous = object()
        mission.step.side_effect = [(32, 32), RuntimeError('Tracking failed')]
        drive = Mock()
        drive.tick.side_effect = lambda transport, p, now, pwm: transport.send_keyboard(p, *pwm)
        with tempfile.TemporaryDirectory() as maps, \
                patch('sys.argv', ['autonomous_drive.py', '--arm', '--maps', maps]), \
                patch.object(autonomous_drive, 'load_config', return_value=cfg), \
                patch.object(autonomous_drive, 'Lidar', return_value=sensor), \
                patch.object(autonomous_drive, 'SerialLink', return_value=link), \
                patch.object(autonomous_drive, 'LidarMission', return_value=mission), \
                patch.object(autonomous_drive, 'UsbDrive', return_value=drive), \
                patch.object(autonomous_drive, 'save_checkpoint'), \
                patch.object(autonomous_drive.signal, 'signal'):
            with self.assertRaisesRegex(RuntimeError, 'Tracking failed'):
                autonomous_drive.main()
        self.assertEqual(link.method_calls, [call.get(), call.send_keyboard(pkt, 32, 32),
                                            call.get(), call.send_keyboard(pkt),
                                            call.request_mode(pkt, 0), call.close()])
        sensor.close.assert_called_once()

    def test_monitor_never_opens_motor_controller(self):
        import tempfile
        import time
        from unittest.mock import patch
        import autonomous_drive
        cfg = config()
        sensor = Mock()
        sensor.get.side_effect = lambda: Scan(tuple((2., 0.) for _ in range(360)), time.monotonic(), 1)
        mission = Mock()
        mission.odom.pose = (0., 0., 0.)
        mission.odom.previous = object()
        mission.step.side_effect = RuntimeError('Tracking failed')
        with tempfile.TemporaryDirectory() as maps, \
                patch('sys.argv', ['autonomous_drive.py', '--monitor', '--maps', maps]), \
                patch.object(autonomous_drive, 'load_config', return_value=cfg), \
                patch.object(autonomous_drive, 'Lidar', return_value=sensor), \
                patch.object(autonomous_drive, 'SerialLink') as serial, \
                patch.object(autonomous_drive, 'LidarMission', return_value=mission), \
                patch.object(autonomous_drive.signal, 'signal'):
            with self.assertRaisesRegex(RuntimeError, 'Tracking failed'):
                autonomous_drive.main()
            serial.assert_not_called()
