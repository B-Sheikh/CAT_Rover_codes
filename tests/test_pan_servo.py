"""Unit tests for positional pan servo presets, extrinsics, protocol, and relocalization."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from config import camera_navigation_blockers, load_config
from pan_servo import PanServoController, derive_preset_extrinsics, resolve_pan_extrinsics
from protocol import Telemetry, frame, pan_servo_command, parse_telemetry


ROOT = Path(__file__).resolve().parents[1]


def base_pan_cfg():
    cfg = load_config(ROOT / 'raspberry_pi/config.dual.example.json')
    # Camera mounted upright facing rear (-X body) when servo is at 0 deg:
    # OpenCV +Z_cam = -X_body, +X_cam = +Y_body, +Y_cam = -Z_body.
    rear = {'x_m': -0.2, 'y_m': 0.0, 'z_m': 0.35,
            'roll_rad': -math.pi / 2, 'pitch_rad': 0.0, 'yaw_rad': math.pi / 2}
    cfg['assumed_samples'].update(
        camera_mount='pan_servo',
        pan_servo_enabled=True,
        pan_servo_base_extrinsics=rear,
        pan_servo_settle_s=0.4,
        pan_servo_dwell_s=0.8,
        pan_servo_validation_interval_s=8.0,
        pan_servo_lost_tag_timeout_s=4.0,
        pan_servo_relocalize_std_m=0.12,
        pan_servo_max_sweeps=2,
        tag_max_range_m=4.0,
    )
    return cfg


class PanServoProtocolTests(unittest.TestCase):
    def test_pan_command_and_role2_telemetry_roundtrip(self):
        pkt = Telemetry(1234, 7, 3, 0, (0,) * 4, (0,) * 4, 10.0, True, False, 0, 0, 0, 2)
        raw = pan_servo_command(pkt, 9, 1500)
        self.assertTrue(raw.startswith(b'P,7,9,1234,1500*'))
        self.assertTrue(pan_servo_command(pkt, 10, 0).startswith(b'P,7,10,1234,0*'))
        with self.assertRaises(ValueError):
            pan_servo_command(pkt, 11, 200)
        parsed = parse_telemetry(frame('T,1234,7,3,0,1,2,3,4,0,0,0,0,1,0,0,0,0,2,50,1,5,1500'), 10.0)
        self.assertEqual(parsed.pan_servo_pulse_us, 1500)
        self.assertEqual(parsed.imu_yaw_rate_radps, 0.05)
        legacy = parse_telemetry(frame('T,1234,7,3,0,1,2,3,4,0,0,0,0,1,0,0,0,0,2,50,1,5'), 10.0)
        self.assertIsNone(legacy.pan_servo_pulse_us)
        with self.assertRaises(ValueError):
            parse_telemetry(frame('T,1234,7,3,0,1,2,3,4,0,0,0,0,1,0,0,0,0,2,50,1,5,3500'), 10.0)


class PanServoMathAndStateTests(unittest.TestCase):
    def test_derive_preset_extrinsics_rotates_optical_axis(self):
        cfg = base_pan_cfg()
        resolved = resolve_pan_extrinsics(cfg['assumed_samples'])
        self.assertEqual(set(resolved), {'rear', 'left', 'right', 'front'})
        front = derive_preset_extrinsics(cfg['assumed_samples']['pan_servo_base_extrinsics'], 180.0)
        self.assertAlmostEqual(front['x_m'], -0.2, places=6)
        self.assertAlmostEqual(front['z_m'], 0.35, places=6)
        # Verify front optical axis points +X body.
        ctrl = PanServoController(cfg, resolved)
        # With 0 deg = rear (-X), CCW +90 deg faces right (-Y) and CW -90 deg faces left (+Y).
        self.assertAlmostEqual(abs(ctrl.preset_yaw['rear']), math.pi, places=4)
        self.assertAlmostEqual(ctrl.preset_yaw['front'], 0.0, places=4)
        self.assertAlmostEqual(ctrl.preset_yaw['right'], -math.pi / 2, places=4)
        self.assertAlmostEqual(ctrl.preset_yaw['left'], math.pi / 2, places=4)

    def test_config_rejects_mismatched_flag_or_out_of_range_preset(self):
        cfg = base_pan_cfg()
        cfg['assumed_samples']['camera_mount'] = 'fixed_rear'
        self.assertTrue(any('camera_mount to pan_servo' in b for b in camera_navigation_blockers(cfg, route_only=True)))
        cfg = base_pan_cfg()
        cfg['assumed_samples']['pan_servo_angle_range_deg'] = 270.0
        self.assertTrue(any('pan servo:' in b for b in camera_navigation_blockers(cfg, route_only=True)))

    def test_sweep_holds_rover_and_exits_on_accepted_tag(self):
        cfg = base_pan_cfg()
        ctrl = PanServoController(cfg)
        tags = ((0.5, 5.0), (0.0, 4.5))
        # Un-locked startup triggers initial_lock sweep without moving the rover.
        st = ctrl.update(0.0, pose=None, tags_internal=tags, locked=False,
                         position_std=0.2, measured_pulse_us=1500)
        self.assertTrue(st['hold_rover'])
        self.assertEqual(st['target_preset'], 'rear')
        self.assertEqual(ctrl.active_view(0.1), (None, None))
        # After settle_s, preset becomes active for frames captured at/after settled_at.
        st = ctrl.update(0.5, pose=None, tags_internal=tags, locked=False,
                         position_std=0.2, measured_pulse_us=1500)
        self.assertEqual(st['settled_preset'], 'rear')
        self.assertEqual(ctrl.active_view(0.49), (None, None))
        self.assertEqual(ctrl.active_view(0.51)[0], 'rear')
        # After dwell_s without a tag, advance to the next preset.
        st = ctrl.update(1.4, pose=None, tags_internal=tags, locked=False,
                         position_std=0.2, measured_pulse_us=1500)
        self.assertEqual(st['target_preset'], 'left')
        self.assertEqual(st['target_pulse_us'], 1000)
        self.assertFalse(st['settled'])
        # Trigger slip recovery while locked; exits once tag is accepted with low std.
        ctrl.note_tag_accepted(1.5, 0.05, locked=True)
        self.assertFalse(ctrl.relocalizing)
        ctrl.trigger_relocalize('slip_detected', 2.0, start_preset='left')
        self.assertTrue(ctrl.relocalizing)
        st = ctrl.update(2.1, pose=(2.0, 4.5, 0.0), tags_internal=tags, locked=True,
                         position_std=0.08, measured_pulse_us=ctrl.target_pulse_us)
        self.assertTrue(st['hold_rover'])
        ctrl.note_tag_accepted(2.6, 0.05, locked=True)
        st = ctrl.update(2.7, pose=(2.0, 4.5, 0.0), tags_internal=tags, locked=True,
                         position_std=0.05, measured_pulse_us=ctrl.target_pulse_us)
        self.assertFalse(st['hold_rover'])

    def test_does_not_fail_tag_timeout_beyond_max_range(self):
        cfg = base_pan_cfg()
        ctrl = PanServoController(cfg)
        tags = ((0.5, 5.0), (0.0, 4.5))
        ctrl.note_tag_accepted(0.0, 0.06, locked=True)
        # Rover is at x=8.25 m, outside tag_max_range_m=4.0 m.
        st = ctrl.update(12.0, pose=(8.25, 2.5, 0.0), tags_internal=tags, locked=True,
                         position_std=0.08, measured_pulse_us=1500, last_tag_at=0.0)
        self.assertFalse(st['hold_rover'])
        self.assertFalse(st['sweep_failed'])


if __name__ == '__main__':
    unittest.main()
