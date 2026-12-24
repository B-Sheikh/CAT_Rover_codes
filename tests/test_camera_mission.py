"""Exercise a full mission over the dashboard's controller interface with fake hardware."""
from dataclasses import replace
import json
import math
import tempfile
import threading
import time
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from autonomy_web import RoverControl
from camera_mission import CameraMission, work_points
from camera_navigation import CameraNavigation
from keyboard_drive import KeyboardControl
from config import load_config, camera_navigation_blockers
from competition_navigation import CompetitionNavigator
from competition_arena import TAG_LAYOUT, apply_survey, berm_bounds, validate_zones
from ekf_localization import EncoderGyroEKF
from lidar import Scan, convert_scan
from protocol import Telemetry


def config():
    cfg = load_config(Path(__file__).resolve().parents[1] / 'raspberry_pi/config.dual.example.json')
    cfg = apply_survey(cfg, {
        'tags': {str(tag_id): [x, y, z] for tag_id, _, x, y, z in TAG_LAYOUT},
        'tag_size_m': .16, 'berm_center_xy': [1., 4.25],
        'dump_offset_m': [0., 0.], 'dump_heading_deg': 0.,
        'verified': True})
    tags = cfg['assumed_samples']['tag_map']
    cfg['competition_recipe'] = {'verified': True,
        'lower': {'key': 'i', 'seconds': .1},
        'close': {'key': 'j', 'seconds': .1},
        'raise': {'key': 'k', 'seconds': .1},
        'open': {'key': 'l', 'seconds': .1}, 'drop_heading_clockwise_deg': 0.}
    offsets = {str(tag['id']): {
        name: [x-tag['x_rulebook'], y-tag['y_rulebook']]
        for name, (x, y) in {'excavation': (8., 2.), 'drop': (1., 4.25)}.items()}
        for tag in tags}
    return cfg, offsets


class FakeNavigation:
    def __init__(self):
        self.ekf = SimpleNamespace(state=(1., 3.5, 0.), position_std=.04)
        self.localization = SimpleNamespace(last_tag=None, locked=True)
        self.navigator = self
        self.follower = self
        self.measured_motion = (0., 0.)
        self.scan = object()
        self.stationary = True
        self.observation = 'WAIT_TAG_LOCK'
        self.clear = True
        self.camera = SimpleNamespace(error=None)
        self.closed = False

    def observe(self, packet, now):
        self.scan = SimpleNamespace(received=now)
        return self.observation

    def visible_tag_ids(self, now):
        return []

    def close(self):
        self.closed = True

    def step(self, pose, scan, goal, now, v, w):
        return (.12, .12), 'FOLLOW'

    def reset(self, now):
        pass

    def align(self, pose, scan, heading, v, w):
        self.ekf.state = (*self.ekf.state[:2], math.atan2(math.sin(heading), math.cos(heading)))
        return (0., 0.), 'ALIGNED'

    def station_clear(self, pose, goal):
        return self.clear


class CameraMissionTests(unittest.TestCase):
    def test_full_mission_gate_reports_single_role_and_missing_camera_data(self):
        cfg, _ = config()
        cfg['controller_layout'] = 'single'
        reasons = camera_navigation_blockers(cfg)
        self.assertTrue(any('controller_layout is \'single\'' in reason for reason in reasons))
        self.assertTrue(any('measurement_status' in reason for reason in reasons))
        self.assertTrue(any('camera_calibration_path' in reason for reason in reasons))

    def packet(self, now, armed=False):
        return Telemetry(int(now*1000), 1, 2, 0, (0,)*4, (0,)*4, now,
                         implements_enabled=True, implements_armed=armed)

    def test_two_tags_select_fixed_work_points(self):
        cfg, _ = config()
        self.assertEqual(work_points(cfg), {'excavation': (8., 2.5), 'drop': (1., 1.)})
        cfg['assumed_samples']['tag_map'] = cfg['assumed_samples']['tag_map'][:1]
        with self.assertRaisesRegex(ValueError, 'exactly AprilTags 0 and 1'):
            work_points(cfg)

    def test_competition_zones_and_discharge_target(self):
        cfg, offsets = config()
        validate_zones(cfg)
        self.assertEqual((cfg['arena_width_m'], cfg['arena_height_m']), (9., 5.))
        self.assertEqual(berm_bounds(cfg), {'x_min': .375, 'x_max': 1.625, 'y_min': .30, 'y_max': 1.20})
        cfg['competition_dump_offset_m'] = [1.1, 0.]
        with self.assertRaisesRegex(ValueError, 'outside the berm'):
            CameraMission(cfg, 0.)
        self.assertEqual(work_points(cfg)['excavation'], (8., 2.5))

    def test_survey_rejects_markers_outside_the_two_start_walls(self):
        cfg, _ = config()
        survey = {'tags': {str(tag_id): [x, y, z] for tag_id, _, x, y, z in TAG_LAYOUT},
                  'tag_size_m': .16, 'berm_center_xy': [1., 4.25], 'dump_offset_m': [.4, 0.],
                  'dump_heading_deg': 180., 'verified': True}
        survey['tags']['0'][1] = .5
        with self.assertRaisesRegex(ValueError, 'top starting-zone wall'):
            apply_survey(cfg, survey)
        survey['tags']['0'] = [.50, 0., .55]
        with self.assertRaisesRegex(ValueError, 'below 0.60'):
            apply_survey(cfg, survey)

    def test_two_rounds_finish_exactly_at_round_limit(self):
        cfg, offsets = config()
        mission = CameraMission(cfg, 0., round_limit=2)
        nav = FakeNavigation()
        self.assertEqual(mission.tick(nav, self.packet(0), 0, drive_ready=False).wheels, (0., 0.))
        nav.observation = 'LOCALIZED_STOPPED'
        self.assertEqual(mission.tick(nav, self.packet(.1), .1, drive_ready=False).wheels, (0., 0.))
        self.assertEqual(mission.state, 'ARMING')
        now = .2
        armed = False
        actions = []
        for _ in range(250):
            now += .05
            command = mission.tick(nav, self.packet(now, armed), now, drive_ready=True)
            armed = command.implements
            if command.wheels != (0., 0.):
                self.assertFalse(armed)
                self.assertEqual((command.boom, command.bucket), (0, 0))
                nav.ekf.state = (*mission.goal, 0.)
            if command.boom or command.bucket:
                self.assertTrue(armed)
                pair = (command.boom, command.bucket)
                if not actions or actions[-1] != pair:
                    actions.append(pair)
            if mission.rounds == 2:
                break
        self.assertEqual(mission.rounds, 2)
        self.assertEqual(actions, [(255, 0), (0, 255), (-255, 0), (0, -255)] * 2)
        self.assertTrue(mission.finished)
        self.assertEqual(mission.state, 'ROUNDS_COMPLETE')
        for next_tick in (now + .05, 600.):
            final = mission.tick(nav, self.packet(next_tick), next_tick, drive_ready=True)
            self.assertEqual(final.wheels, (0., 0.))
            self.assertFalse(final.implements)
            self.assertEqual(mission.rounds, 2)
            self.assertEqual(mission.state, 'ROUNDS_COMPLETE')

    def test_timer_stops_before_actuation_and_limits_validate(self):
        cfg, offsets = config()
        for kwargs in ({'round_limit': 0}, {'round_limit': 1.5}, {'duration_s': float('nan')},
                       {'duration_s': cfg['competition_run_limit_s'] + 1}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                CameraMission(cfg, 10., **kwargs)
        mission = CameraMission(cfg, 10., round_limit=3, duration_s=5)
        nav = FakeNavigation()
        nav.observation = 'LOCALIZED_STOPPED'
        mission.tick(nav, self.packet(14.), 14., drive_ready=False)
        self.assertEqual(mission.tick(nav, self.packet(14.9), 14.9, drive_ready=True).wheels, (0., 0.))
        command = mission.tick(nav, self.packet(15.), 15., drive_ready=True)
        self.assertTrue(mission.finished)
        self.assertEqual(mission.state, 'TIME_LIMIT_REACHED')
        self.assertEqual(command.wheels, (0., 0.))
        self.assertFalse(command.implements)
        self.assertEqual(mission.rounds, 0)

    def test_cannot_work_while_moving_or_on_lost_clearance(self):
        cfg, offsets = config()
        mission = CameraMission(cfg, 0.)
        nav = FakeNavigation()
        nav.observation = 'LOCALIZED_STOPPED'
        mission.tick(nav, self.packet(0.), 0., drive_ready=False)
        for i in range(13):
            t = .1 + i*.05
            mission.tick(nav, self.packet(t), t, drive_ready=True)
        self.assertFalse(mission.startup_spin)
        nav.ekf.state = (*mission.goal, 0.)
        nav.stationary = False
        for now in (.2, .8):
            self.assertFalse(mission.tick(nav, self.packet(now), now, drive_ready=True).implements)
        nav.stationary = True
        mission.tick(nav, self.packet(1.), 1., drive_ready=True)
        self.assertTrue(mission.tick(nav, self.packet(1.4), 1.4, drive_ready=True).implements)
        nav.clear = False
        with self.assertRaisesRegex(RuntimeError, 'Lost verified stationary pose'):
            mission.tick(nav, self.packet(1.5, True), 1.5, drive_ready=True)

    def test_sensor_loop_requires_stationary_gyro_calibration_then_tag_lock(self):
        cfg, _ = config()
        cfg.update(competition_mode=True, lidar_mode='pitched', lidar_min_points=30)
        cfg['assumed_samples'].update(tag_size_m=.15, tag_max_range_m=4., camera_mount='fixed_rear',
            camera_exposure=20, camera_latency_s=.03, lidar_mount_height_m=.4, lidar_pitch_deg=15.)
        with patch('camera_capture.load_calibration', return_value={}), patch(
                'camera_capture.NewestCamera') as camera, patch('lidar.Lidar') as lidar, patch(
                'camera_navigation.threading.Thread'):
            nav = CameraNavigation(cfg)
        self.addCleanup(nav.close)
        for index in range(32):
            now = nav.started_at + .10 * index
            received = now - .01
            camera.return_value.get.return_value = (now - .04, None)
            camera.return_value.error = None
            floor_x = .4 / math.sin(math.radians(15))
            lidar.return_value.get.return_value = Scan(
                tuple((floor_x, i / 40) for i in range(-30, 31)), now-.1, 90.)
            nav.last_detection = now-.04
            nav.tags = [{'id': index % 4, 'pose': (1., 3., 0.), 'stamp': nav.last_detection,
                         'distance_m': 1., 'std': (.03, .03, .03)}]
            packet = Telemetry(index * 100, 1, 0, 0, (0,)*4, (0,)*4, received,
                               imu_valid=True, imu_yaw_rate_radps=.04, imu_age_ms=1)
            state = nav.observe(packet, now)
            if index < 19:
                self.assertEqual(state, 'CALIBRATING_IMU')
                self.assertFalse(nav.localization.locked)
        self.assertEqual(state, 'LOCALIZED_STOPPED')
        self.assertTrue(nav.localization.locked)
        self.assertAlmostEqual(nav.ekf.state[3], .04)
        camera.return_value.get.return_value = (now-1., None)
        with self.assertRaisesRegex(RuntimeError, 'Camera frame is missing or stale'):
            nav.observe(packet, now)

    def test_dashboard_stop_sends_stop_before_camera_cleanup(self):
        cfg, offsets = config()
        cfg['competition_tag_offsets'] = offsets
        # This covers firmware AUTO, which has a lower speed limit than USB PWM drive.
        cfg.update(camera_drive='firmware_auto', max_wheel_mps=.25, cruise_mps=.12)
        nav = FakeNavigation()
        nav.observation = 'LOCALIZED_STOPPED'
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'config.json'
            path.write_text(json.dumps(cfg))
            control = RoverControl(KeyboardControl(), path)
            self.addCleanup(control.close)
            now = time.monotonic()
            control.packet = Telemetry(0, 1, 0, 0, (0,)*4, (0,)*4, now, implements_enabled=True)
            with patch('config.camera_navigation_ready', return_value=True), patch(
                    'camera_navigation.CameraNavigation', return_value=nav):
                control.accept({'op': 'camera_start', 'session': 'browser', 'seq': 1, 'stamp': now,
                                'tag_offsets': offsets})
            class Link:
                previous = (SimpleNamespace(mode=2, fault=0, wheel_output_pwm=(0,)*4),
                            SimpleNamespace(mode=3, fault=0, implements_enabled=True))
                def __init__(self):
                    self.commands = []
                def request_competition_mode(self, packet):
                    raise AssertionError('Both roles already acknowledged the request')
                def send_competition(self, packet, left, right, **kwargs):
                    self.commands.append((left, right))
                def request_mode(self, packet, mode):
                    if mode not in self.commands and nav.closed:
                        raise AssertionError('Should send STOP before closing camera navigation')
                    self.commands.append(mode)
            link = Link()
            now = time.monotonic()
            packet = self.packet(now)
            self.assertEqual(control.tick(link, packet, now)['state'], 'ARMING')
            self.assertEqual(control.tick(link, packet, now)['state'], 'TRAVEL_EXCAVATION_FOLLOW')
            self.assertEqual(link.commands, [(0., 0.), (.12, .12)])
            control.accept({'op': 'camera_stop', 'session': 'browser', 'seq': 2, 'stamp': None})
            camera = control.tick(link, packet, time.monotonic())['camera_navigation']
            self.assertFalse(camera['active'])
            self.assertTrue(camera['stop_pending'])
            self.assertEqual(link.commands[-1], 0)
            control.closing.join(2.)
            self.assertTrue(nav.closed)

    def test_slow_mission_shutdown_does_not_block_stop_or_drop_the_video(self):
        cfg, _ = config()
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'config.json'
            path.write_text(json.dumps(cfg))
            control = RoverControl(KeyboardControl(), path)
            release = threading.Event()
            self.addCleanup(control.close)
            self.addCleanup(release.set)
            camera = SimpleNamespace(error=None, close=lambda: None)
            control.camera_nav = SimpleNamespace(close=lambda: release.wait(5.), detach_camera=lambda: camera)
            control.camera_active = True
            now = time.monotonic()
            packet = self.packet(now, armed=False)
            link = SimpleNamespace(stop_all=lambda: None, request_mode=lambda *_: None)
            control.accept({'op': 'camera_teleop', 'session': 'browser', 'seq': 1, 'stamp': now})
            control.tick(link, packet, now)
            self.assertLess(time.monotonic() - now, .2)
            self.assertIs(control.preview_camera, camera)
            with self.assertRaisesRegex(ValueError, 'shutting down'):
                control.accept({'op': 'camera_start', 'session': 'browser', 'seq': 2, 'stamp': time.monotonic()})

    def test_teleop_requires_both_fresh_stop_acknowledgements_and_explicit_arm(self):
        cfg, _ = config()
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / 'config.json'
            path.write_text(json.dumps(cfg))
            control = RoverControl(KeyboardControl(), path)
            self.addCleanup(control.close)
            now = time.monotonic()
            packet = self.packet(now, armed=True)
            link = SimpleNamespace(stop_all=lambda: None, request_mode=lambda *_: None,
                                   previous=(packet, replace(packet, mode=3)))
            control.accept({'op': 'camera_teleop', 'session': 'browser', 'seq': 1, 'stamp': now})
            state = control.tick(link, packet, now)['camera_navigation']
            self.assertTrue(state['stop_pending'])
            with self.assertRaisesRegex(ValueError, 'before changing'):
                control.accept({'op': 'arm', 'session': 'browser', 'seq': 2,
                                'stamp': time.monotonic(), 'keys': []})

            fresh = control.stop_sent_at + .05
            stopped = replace(packet, received=fresh, mode=0, implements_armed=False,
                              wheel_output_pwm=(0,)*4, boom_output_pwm=0, bucket_output_pwm=0)
            link.previous = stopped, replace(stopped, received=now)
            self.assertTrue(control.tick(link, stopped, fresh)['camera_navigation']['stop_pending'])
            link.previous = stopped, replace(stopped, bucket_output_pwm=100)
            self.assertTrue(control.tick(link, stopped, fresh)['camera_navigation']['stop_pending'])
            link.previous = stopped, stopped
            result = control.tick(link, stopped, fresh)
            self.assertFalse(result['camera_navigation']['stop_pending'])
            self.assertEqual(result['camera_navigation']['stop_confirmed_at'], fresh)
            self.assertFalse(result['armed'])
            self.assertFalse(control.keyboard.armed)

    def test_lidar_uses_projected_floor_and_vetoes_first_hazard_return(self):
        cfg, offsets = config()
        cfg.update(competition_mode=True, lidar_mode='pitched', lidar_x_m=0.)
        cfg['assumed_samples'].update(lidar_mount_height_m=.4, lidar_pitch_deg=15.)
        nav = CompetitionNavigator(cfg)
        pose = (1., 3., 0.)
        ekf = SimpleNamespace(state=pose, stamp=5., pose_at=lambda stamp: pose)
        line = .4 / math.sin(math.radians(15))
        floor = tuple((line, i / 40) for i in range(-40, 41))
        # The close hit protrudes above the predicted floor and overlaps the rover footprint.
        scan = Scan(floor + ((.22, 0.),), 4.9, 90.)
        nav.mapper.update(ekf, scan)
        self.assertEqual(len(nav.mapper.latest_scan.points), 1)
        self.assertEqual(nav.align(ekf, scan, 1.)[1], 'ALIGN_BLOCKED')
        for stamp in (4.91, 4.92, 4.93):
            scan = Scan(floor, stamp, 90.)
            nav.mapper.update(ekf, scan)
        self.assertTrue(nav.mapper.grid.free[nav.mapper.grid.cell(2.2, 3.)[1], nav.mapper.grid.cell(2.2, 3.)[0]])

    def test_delayed_tag_heading_rotates_later_encoder_travel(self):
        ekf = EncoderGyroEKF(wheel_diameter_m=.15, counts_per_rev=100, track_width_m=.4)
        ekf.predict_counts(1., 0, 0, 0.)
        ekf.predict_counts(1.2, 40, 40, 0.)
        ekf.predict_counts(1.4, 40, 40, 0.)
        self.assertAlmostEqual(ekf.state[1], 0.)
        self.assertTrue(ekf.correct_tag(1., (0., 0., .2), (.02, .02, .02)))
        self.assertGreater(ekf.state[1], .07)
        self.assertAlmostEqual(ekf.pose_at(1.4)[1], ekf.state[1])
        self.assertAlmostEqual(ekf.pose_at(1.)[1], 0.)

    def test_return_times_follow_filtered_points(self):
        cfg, _ = config()
        scan = convert_scan([(0, 0, 900), (10, 0, 900), (10, 90, 900)], cfg, 1., (1., 1.1, 1.2))
        self.assertEqual(scan.return_times, (1.1, 1.2))
