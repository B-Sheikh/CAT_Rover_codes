"""Tests for smooth anti-sinkage turns, bug fixes, and 600-point full autonomy wiring."""
from dataclasses import replace
import json
import math
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from autonomy_web import RoverControl
from camera_mission import CameraMission
from competition_arena import TAG_LAYOUT, apply_survey
from competition_navigation import ArenaObstacleMapper, CompetitionNavigator
from config import load_config
from dual_serial_link import DualSerialLink
from keyboard_drive import KeyboardControl
from lidar import Scan
from motion_control import SmoothFollower, smooth_path
from protocol import Telemetry


ROOT = Path(__file__).resolve().parents[1]


def full_cfg():
    cfg = load_config(ROOT / 'raspberry_pi/config.dual.competition.example.json')
    cfg = apply_survey(cfg, {
        'tags': {str(tag_id): [x, y, z] for tag_id, _, x, y, z in TAG_LAYOUT},
        'tag_size_m': 0.16, 'berm_center_xy': [1.0, 4.25],
        'dump_offset_m': [0.0, 0.0], 'dump_heading_deg': 0.0,
        'verified': True,
    })
    cfg['competition_recipe'] = {
        'verified': True,
        'lower': {'key': 'i', 'seconds': 0.1},
        'close': {'key': 'j', 'seconds': 0.1},
        'raise': {'key': 'k', 'seconds': 0.1},
        'open': {'key': 'l', 'seconds': 0.1},
        'drop_heading_clockwise_deg': 0.0,
    }
    return cfg


class SmoothTurnsTests(unittest.TestCase):
    def test_smooth_mode_turns_ninety_degrees_with_rolling_arc(self):
        cfg = full_cfg()
        follower = SmoothFollower()
        for i in range(40):
            left, right = follower.command((0.0, 0.0, 0.0), [(0.0, 0.0), (0.0, 2.0)], cfg, i * 0.05, 2.0)
            follower.commit(left, right, cfg)
            self.assertFalse(follower.aligning)
        self.assertGreater(left, 0.0)
        self.assertGreater(right, left)
        self.assertGreaterEqual(left, cfg['navigation_min_inner_ratio'] * right - 1e-6)

    def test_smooth_path_rounds_sharp_ninety_degree_corner(self):
        cfg = full_cfg()
        class OpenGrid:
            res = 0.1
            def __init__(self):
                self.cfg = cfg
            def pose_clear(self, pose):
                return True
        path = [(0.0, 0.0), (0.5, 0.0), (1.0, 0.0), (1.0, 0.5), (1.0, 1.0)]
        smoothed = smooth_path((0.0, 0.0, 0.0), path, OpenGrid(), cfg['navigation_lookahead_m'])
        self.assertGreaterEqual(len(smoothed), 2)
        # Ensure sharp corner (1.0, 0.0) was rounded or shortcut away.
        self.assertNotIn((1.0, 0.0), smoothed)

    def test_competition_align_prefers_rolling_arc_unless_stationary_requested(self):
        cfg = full_cfg()
        nav = CompetitionNavigator(cfg)
        pose = SimpleNamespace(state=(1.0, 2.0, 0.0), position_std=0.04)
        nav.mapper.latest_scan = Scan((), 1.0, 360.0)
        with patch.object(nav, '_motion_clear', return_value=True):
            arc, state = nav.align(pose, nav.mapper.latest_scan, math.radians(60))
            self.assertEqual(state, 'ALIGN')
            self.assertGreater(arc[0], 0.0)
            self.assertGreater(arc[1], arc[0])
            pivot, state = nav.align(pose, nav.mapper.latest_scan, math.radians(60), allow_arc=False)
            self.assertEqual(state, 'ALIGN')
            self.assertAlmostEqual(pivot[0] + pivot[1], 0.0)


class ConfigAndPerceptionFixesTests(unittest.TestCase):
    def test_competition_template_loads_cleanly_and_stays_unconfirmed(self):
        cfg = load_config(ROOT / 'raspberry_pi/config.dual.competition.example.json')
        self.assertFalse(cfg['hardware_confirmed'])
        self.assertEqual(cfg['lidar_mode'], 'pitched')
        self.assertTrue(cfg['navigation_smooth_turns'])
        self.assertEqual(cfg['assumed_samples']['camera_mount'], 'pan_servo')

    def test_wall_exclusion_exceeds_drift_headroom_and_rear_rays_ignored(self):
        cfg = full_cfg()
        mapper = ArenaObstacleMapper(cfg)
        self.assertGreaterEqual(mapper.wall_exclusion_m, 0.30)
        ekf = SimpleNamespace(state=(2.0, 2.5, 0.0), stamp=5.0, pose_at=lambda s: (2.0, 2.5, 0.0))
        floor_x = 0.4 / math.sin(math.radians(15))
        floor = tuple((floor_x, i / 40) for i in range(-20, 21))
        cfg['assumed_samples'].update(lidar_mount_height_m=0.4, lidar_pitch_deg=15.0)
        mapper = ArenaObstacleMapper(cfg)
        # Rearward point at (-0.5, 0.0) points upward and must be ignored, not tagged as 'rock'.
        classified = mapper.update(ekf, Scan(floor + ((-0.5, 0.0),), 4.9, 90.0))
        self.assertTrue(all(item.kind != 'rock' for item in classified))

    def test_wheels_only_masks_receiver_fault_but_surfaces_encoder_fault(self):
        class FakePort:
            def __init__(self, role):
                self.latest = Telemetry(1000, 1, 0, 2, (0,) * 4, (0,) * 4, 100.0, role == 2, False, 0, 0, 0, role)
            def get(self):
                return self.latest
            def request_mode(self, *args):
                pass
            def send_keyboard(self, *args, **kwargs):
                pass
            def close(self):
                pass
        w, a = FakePort(1), FakePort(2)
        links = iter((w, a))
        now = [100.0]
        dual = DualSerialLink('/w', '/a', link_factory=lambda _: next(links), clock=lambda: now[0])
        self.addCleanup(dual.close)
        p = dual.get()
        dual.request_mode(p, 3)
        w.latest = replace(w.latest, mode=3, fault=0, epoch=2)
        dual.get()
        now[0] += 0.4
        w.latest = replace(w.latest, received=now[0])
        a.latest = replace(a.latest, received=now[0], fault=2)
        self.assertEqual(dual.get().fault, 0)  # no-receiver fault=2 masked in wheels-only
        a.latest = replace(a.latest, received=now[0], fault=18)  # 16 encoder | 2 no-receiver
        with self.assertRaisesRegex(RuntimeError, 'faulted'):
            dual.get()


class FullAutonomyIntegrationTests(unittest.TestCase):
    def test_camera_mission_skips_startup_spin_with_pan_servo_and_changes_dig_site(self):
        cfg = full_cfg()
        mission = CameraMission(cfg, 0.0, round_limit=2)
        first_goal = mission.goals['excavation']
        class FakeNav:
            def __init__(self):
                self.pan_servo = object()
                self.ekf = SimpleNamespace(state=(1.0, 4.0, 0.0), position_std=0.04)
                self.navigator = self
                self.follower = SimpleNamespace(reset=lambda now: None)
                self.measured_motion = (0.0, 0.0)
                self.scan = object()
                self.stationary = True
                self.used = []
            def observe(self, packet, now):
                return 'LOCALIZED_STOPPED'
            def step(self, ekf, scan, goal, now, v, w):
                ekf.state = (*goal, 0.0)
                return (0.1, 0.1), 'FOLLOW'
            def align(self, ekf, scan, heading, v, w, allow_arc=True):
                ekf.state = (*ekf.state[:2], heading)
                return (0.0, 0.0), 'ALIGNED'
            def station_clear(self, pose, goal):
                return True
            def mark_dig_site_used(self, goal):
                self.used.append(goal)
            def request_tag_validation(self, reason):
                pass
        nav = FakeNav()
        now = 0.0
        armed = False
        for _ in range(300):
            now += 0.05
            pkt = Telemetry(int(now * 1000), 1, 3, 0, (0,) * 4, (0,) * 4, now,
                            implements_enabled=True, implements_armed=armed)
            cmd = mission.tick(nav, pkt, now, drive_ready=True)
            armed = cmd.implements
            if mission.rounds == 1:
                break
        self.assertFalse(mission.startup_spin)
        self.assertEqual(len(nav.used), 1)
        self.assertNotEqual(mission.goals['excavation'], first_goal)

    def test_dashboard_usb_pwm_full_mode_sends_implements_and_pan_servo(self):
        cfg = full_cfg()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'config.json'
            path.write_text(json.dumps(cfg))
            control = RoverControl(KeyboardControl(), path)
            self.addCleanup(control.close)
            now = time.monotonic()
            pkt = Telemetry(0, 1, 0, 0, (0,) * 4, (0,) * 4, now,
                            implements_enabled=True, wheel_output_pwm=(0,) * 4)
            control.packet = pkt
            nav = SimpleNamespace(
                pan_servo=object(), pan_target_pulse_us=1500, pan_status={'hold_rover': True},
                localization=SimpleNamespace(locked=False),
                ekf=SimpleNamespace(state=(0.0, 0.0, 0.0), position_std=0.1),
                measured_motion=(0.0, 0.0), scan=None, camera=SimpleNamespace(error=None),
                observe=lambda p, t: 'WAIT_TAG_LOCK',
                visible_tag_ids=lambda t: [], close=lambda: None,
            )
            with patch('config.camera_navigation_ready', return_value=True), patch(
                    'camera_navigation.CameraNavigation', return_value=nav):
                control.accept({
                    'op': 'camera_start', 'mission_mode': 'full', 'round_limit': 2,
                    'duration_s': 600.0, 'session': 'b', 'seq': 1, 'stamp': now,
                })
            events = []
            class FakeLink:
                previous = (SimpleNamespace(mode=3, fault=0, wheel_output_pwm=(0,) * 4),
                            SimpleNamespace(mode=3, fault=0, implements_enabled=True,
                                            implements_armed=False, boom_output_pwm=0, bucket_output_pwm=0))
                def request_competition_mode(self, packet):
                    events.append(('RC',))
                def send_keyboard(self, packet, left=0, right=0, boom=0, bucket=0, implements=False):
                    events.append(('K', left, right, boom, bucket, implements))
                def send_pan_servo(self, packet, pulse_us=0):
                    events.append(('P', pulse_us))
                def request_mode(self, packet, mode):
                    events.append(('R', mode))
            live = replace(pkt, mode=3, received=time.monotonic())
            control.tick(FakeLink(), live, time.monotonic())
            control.tick(FakeLink(), replace(live, received=time.monotonic()), time.monotonic())
            self.assertIn(('P', 1500), events)
            self.assertIn(('K', 0, 0, 0, 0, False), events)
            # Verify usb_pwm also dispatches boom/bucket commands while holding wheels at zero.
            control.camera_mission.tick = lambda *a, **k: SimpleNamespace(
                finished=False, state='EXCAVATION_LOWER', deadline=time.monotonic() + 60.0,
                wheels=(0.0, 0.0), boom=255, bucket=0, implements=True)
            control.tick(FakeLink(), replace(live, received=time.monotonic()), time.monotonic())
            self.assertIn(('K', 0, 0, 255, 0, True), events)


if __name__ == '__main__':
    unittest.main()
