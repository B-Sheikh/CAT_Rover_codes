"""Positional camera pan servo presets, extrinsics, and relocalization sweeps.

Moves only the camera to calibrated fixed angles (never turns the rover) to
validate AprilTags during driving and to sweep for tags when lost or slipping.
Requires a positional PWM servo (not a continuous-rotation servo without angle
feedback) so every preset angle maps repeatably to a calibrated transform.
"""
import math
import threading

import numpy as np


EXTRINSICS_KEYS = ('x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad')


def _rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=float)


def _matrix_to_rpy(r):
    pitch = math.asin(max(-1.0, min(1.0, float(-r[2, 0]))))
    roll = math.atan2(float(r[2, 1]), float(r[2, 2]))
    yaw = math.atan2(float(r[1, 0]), float(r[0, 0]))
    return roll, pitch, yaw


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def valid_extrinsics_dict(extr):
    return (isinstance(extr, dict)
            and all(type(extr.get(k)) in (int, float) and math.isfinite(extr[k])
                    for k in EXTRINSICS_KEYS))


def derive_preset_extrinsics(base_extr, angle_deg, *, sign=1, pivot_xy=None):
    """Rotate a 0-degree camera extrinsic transform around the body +Z axis."""
    if not valid_extrinsics_dict(base_extr):
        raise ValueError('Base pan servo camera extrinsics are incomplete')
    if sign not in (-1, 1):
        raise ValueError('pan_servo_sign must be 1 or -1')
    theta = math.radians(sign * float(angle_deg))
    co, si = math.cos(theta), math.sin(theta)
    if pivot_xy is None:
        px, py = float(base_extr['x_m']), float(base_extr['y_m'])
    else:
        px, py = float(pivot_xy[0]), float(pivot_xy[1])
    dx = float(base_extr['x_m']) - px
    dy = float(base_extr['y_m']) - py
    rz = np.array([[co, -si, 0.0], [si, co, 0.0], [0.0, 0.0, 1.0]], dtype=float)
    r_new = rz @ _rpy_matrix(base_extr['roll_rad'], base_extr['pitch_rad'], base_extr['yaw_rad'])
    roll, pitch, yaw = _matrix_to_rpy(r_new)
    return {
        'x_m': px + co * dx - si * dy,
        'y_m': py + si * dx + co * dy,
        'z_m': float(base_extr['z_m']),
        'roll_rad': roll,
        'pitch_rad': pitch,
        'yaw_rad': yaw,
    }


def resolve_pan_extrinsics(samples):
    """Resolve per-preset camera extrinsics from overrides and/or base mount."""
    presets = samples.get('pan_servo_presets_deg')
    if not isinstance(presets, dict) or not presets:
        raise ValueError('pan_servo_presets_deg must be a non-empty preset-to-angle map')
    sign = samples.get('pan_servo_sign', 1)
    if type(sign) is not int or sign not in (-1, 1):
        raise ValueError('pan_servo_sign must be 1 or -1')
    pivot = samples.get('pan_servo_pivot_xy')
    if pivot is not None:
        if (not isinstance(pivot, (list, tuple)) or len(pivot) != 2
                or any(type(v) not in (int, float) or not math.isfinite(v) for v in pivot)):
            raise ValueError('pan_servo_pivot_xy must be null or [x_m, y_m]')
    raw_extr = samples.get('camera_extrinsics') or {}
    base = samples.get('pan_servo_base_extrinsics') or {}
    if not valid_extrinsics_dict(base) and valid_extrinsics_dict(raw_extr):
        # Allow a single calibrated 0-degree mount dict without duplicating it.
        base = raw_extr
    has_base = valid_extrinsics_dict(base)
    resolved = {}
    for name, angle in presets.items():
        if not isinstance(name, str) or not name.strip():
            raise ValueError('Pan servo preset names must be non-empty strings')
        if type(angle) not in (int, float) or not math.isfinite(angle):
            raise ValueError(f'Pan servo preset {name!r} needs a finite angle in degrees')
        override = raw_extr.get(name) if isinstance(raw_extr, dict) else None
        if valid_extrinsics_dict(override):
            resolved[name] = {k: float(override[k]) for k in EXTRINSICS_KEYS}
        elif has_base:
            resolved[name] = derive_preset_extrinsics(base, angle, sign=sign, pivot_xy=pivot)
        else:
            raise ValueError(
                f'Missing camera extrinsics for pan servo preset {name!r}; '
                'provide pan_servo_base_extrinsics or per-preset camera_extrinsics')
    return resolved


def validate_pan_servo_config(samples):
    """Validate pan servo timing, pulse limits, preset angles, and order."""
    min_us = samples.get('pan_servo_min_us', 500)
    center_us = samples.get('pan_servo_center_us', 1500)
    max_us = samples.get('pan_servo_max_us', 2500)
    if (any(type(v) is not int for v in (min_us, center_us, max_us))
            or not 400 <= min_us < center_us < max_us <= 2600):
        raise ValueError('Require integer 400 <= pan_servo_min_us < pan_servo_center_us < pan_servo_max_us <= 2600')
    angle_range = samples.get('pan_servo_angle_range_deg', 360.0)
    if type(angle_range) not in (int, float) or not math.isfinite(angle_range) or not 0 < angle_range <= 360.0:
        raise ValueError('pan_servo_angle_range_deg must be in (0, 360]')
    sign = samples.get('pan_servo_sign', 1)
    if type(sign) is not int or sign not in (-1, 1):
        raise ValueError('pan_servo_sign must be 1 or -1')
    for key, low, high in (
        ('pan_servo_settle_s', 0.05, 5.0),
        ('pan_servo_dwell_s', 0.2, 5.0),
        ('pan_servo_validation_interval_s', 0.0, 120.0),
        ('pan_servo_lost_tag_timeout_s', 0.5, 60.0),
        ('pan_servo_relocalize_std_m', 0.02, 0.50),
    ):
        val = samples.get(key)
        if type(val) not in (int, float) or not math.isfinite(val) or not low <= val <= high:
            raise ValueError(f'{key} must be in [{low}, {high}]')
    max_sweeps = samples.get('pan_servo_max_sweeps', 2)
    if type(max_sweeps) is not int or not 1 <= max_sweeps <= 10:
        raise ValueError('pan_servo_max_sweeps must be an integer in 1..10')
    presets = samples.get('pan_servo_presets_deg')
    if not isinstance(presets, dict) or not presets:
        raise ValueError('pan_servo_presets_deg must define at least one fixed preset angle')
    half = angle_range / 2.0
    for name, angle in presets.items():
        if not isinstance(name, str) or not name.strip():
            raise ValueError('Pan servo preset names must be non-empty strings')
        if type(angle) not in (int, float) or not math.isfinite(angle) or abs(angle) > half + 1e-6:
            raise ValueError(f'Pan servo preset {name!r} ({angle} deg) exceeds +/-{half:g} deg range')
    order = samples.get('pan_servo_relocalize_order')
    if not isinstance(order, list) or not order or any(name not in presets for name in order):
        raise ValueError('pan_servo_relocalize_order must list valid preset names from pan_servo_presets_deg')
    resolve_pan_extrinsics(samples)


class PanServoController:
    """Supervises fixed camera lookpoints and camera-only tag relocalization sweeps."""

    def __init__(self, cfg, extrinsics=None):
        samples = cfg['assumed_samples']
        validate_pan_servo_config(samples)
        self.min_us = samples['pan_servo_min_us']
        self.center_us = samples['pan_servo_center_us']
        self.max_us = samples['pan_servo_max_us']
        self.angle_range_deg = float(samples['pan_servo_angle_range_deg'])
        self.sign = samples.get('pan_servo_sign', 1)
        self.settle_s = float(samples['pan_servo_settle_s'])
        self.dwell_s = float(samples['pan_servo_dwell_s'])
        self.validation_interval_s = float(samples['pan_servo_validation_interval_s'])
        self.lost_tag_timeout_s = float(samples['pan_servo_lost_tag_timeout_s'])
        self.relocalize_std_m = float(samples['pan_servo_relocalize_std_m'])
        self.max_sweeps = int(samples.get('pan_servo_max_sweeps', 2))
        self.tag_max_range_m = float(samples['tag_max_range_m']) if samples.get('tag_max_range_m') else None
        self.presets = {name: float(angle) for name, angle in samples['pan_servo_presets_deg'].items()}
        self.relocalize_order = list(samples['pan_servo_relocalize_order'])
        self.extrinsics = extrinsics if extrinsics is not None else resolve_pan_extrinsics(samples)
        self.switch_margin_rad = math.radians(20.0)
        self.min_switch_interval_s = 1.5
        self.pulse_tolerance_us = 15

        # Precompute each preset's horizontal optical axis (+Z camera) in body frame.
        self.preset_yaw = {}
        for name, extr in self.extrinsics.items():
            rot = _rpy_matrix(extr['roll_rad'], extr['pitch_rad'], extr['yaw_rad'])
            self.preset_yaw[name] = math.atan2(float(rot[1, 2]), float(rot[0, 2]))

        self.lock = threading.Lock()
        initial = self.relocalize_order[0]
        self.target_preset = initial
        self.target_pulse_us = self.angle_to_pulse_us(self.presets[initial])
        self.settled = False
        self.settled_at = None
        self.moving_since = None
        self.ack_at = None
        self.dwell_started = None
        self.last_switch_at = -math.inf

        self.relocalizing = False
        self.relocalize_reason = ''
        self.sweep_queue = []
        self.sweep_index = 0
        self.sweep_count = 0
        self.sweep_failed = False
        self.checkpoint_requested = False
        self.checkpoint_reason = ''
        self.last_accepted_tag_at = None
        self.next_validation_at = None

    def angle_to_pulse_us(self, angle_deg):
        half = self.angle_range_deg / 2.0
        angle = float(angle_deg)
        if abs(angle) > half + 1e-6:
            raise ValueError(f'Pan angle {angle} deg outside +/-{half:g} deg range')
        fraction = max(-1.0, min(1.0, angle / half))
        if fraction >= 0.0:
            pulse = self.center_us + fraction * (self.max_us - self.center_us)
        else:
            pulse = self.center_us + fraction * (self.center_us - self.min_us)
        return int(max(self.min_us, min(self.max_us, round(pulse))))

    def _command_preset_locked(self, preset, now):
        if preset == self.target_preset and self.moving_since is not None:
            return
        self.target_preset = preset
        self.target_pulse_us = self.angle_to_pulse_us(self.presets[preset])
        self.settled = False
        self.settled_at = None
        self.moving_since = now
        self.ack_at = None
        self.dwell_started = None
        self.last_switch_at = now

    def _build_sweep_order(self, start_preset=None):
        order = list(self.relocalize_order)
        if start_preset in order:
            idx = order.index(start_preset)
            order = order[idx:] + order[:idx]
        return order

    def best_preset_for_tags(self, pose, tags_internal):
        """Select the fixed camera preset whose optical axis faces the nearest tag."""
        if not tags_internal or pose is None:
            return self.target_preset
        px, py, pyaw = pose
        ranked_tags = sorted(tags_internal, key=lambda t: math.hypot(t[0] - px, t[1] - py))
        tx, ty = ranked_tags[0]
        body_bearing = _wrap(math.atan2(ty - py, tx - px) - pyaw)
        best = min(self.preset_yaw, key=lambda name: abs(_wrap(body_bearing - self.preset_yaw[name])))
        return best

    def _best_preset_with_hysteresis(self, pose, tags_internal, now):
        if not tags_internal or pose is None:
            return self.target_preset
        candidate = self.best_preset_for_tags(pose, tags_internal)
        if candidate == self.target_preset:
            return candidate
        if now - self.last_switch_at < self.min_switch_interval_s:
            return self.target_preset
        px, py, pyaw = pose
        tx, ty = min(tags_internal, key=lambda t: math.hypot(t[0] - px, t[1] - py))
        bearing = _wrap(math.atan2(ty - py, tx - px) - pyaw)
        cur_err = abs(_wrap(bearing - self.preset_yaw[self.target_preset]))
        cand_err = abs(_wrap(bearing - self.preset_yaw[candidate]))
        if cand_err + self.switch_margin_rad < cur_err:
            return candidate
        return self.target_preset

    def active_view(self, frame_stamp):
        """Return (preset, settled_at) only when frame was captured after settling."""
        with self.lock:
            if not self.settled or self.settled_at is None or frame_stamp < self.settled_at:
                return None, None
            return self.target_preset, self.settled_at

    def is_valid_observation(self, frame_stamp, preset):
        with self.lock:
            return (self.settled and self.settled_at is not None
                    and preset == self.target_preset and frame_stamp >= self.settled_at)

    def _start_sweep_locked(self, reason, now, start_preset=None):
        self.relocalizing = True
        self.relocalize_reason = reason
        self.sweep_failed = False
        self.sweep_count = 0
        self.sweep_queue = self._build_sweep_order(start_preset)
        self.sweep_index = 0
        first = self.sweep_queue[0]
        if first == self.target_preset and self.moving_since is not None:
            # Already at this preset: require fresh post-stop frames and a full dwell.
            self.dwell_started = now
            if self.settled:
                self.settled_at = now
        else:
            self._command_preset_locked(first, now)

    def _tags_in_range(self, pose, tags_internal):
        if pose is None or not tags_internal:
            return False
        if self.tag_max_range_m is None:
            return True
        px, py = pose[:2]
        return any(math.hypot(tx - px, ty - py) <= self.tag_max_range_m for tx, ty in tags_internal)

    def trigger_relocalize(self, reason, now, *, start_preset=None):
        """Stop rover motion and sweep camera presets until AprilTag relocalization succeeds."""
        with self.lock:
            if self.relocalizing:
                if reason == 'slip_detected':
                    self.relocalize_reason = reason
                return
            self._start_sweep_locked(reason, now, start_preset=start_preset)

    def request_validation(self, reason='checkpoint_validation'):
        """Queue a stationary camera-only tag check at a fixed mission checkpoint."""
        with self.lock:
            self.checkpoint_requested = True
            self.checkpoint_reason = reason

    def note_tag_accepted(self, now, position_std, *, locked):
        with self.lock:
            self.last_accepted_tag_at = now
            if self.validation_interval_s > 0:
                self.next_validation_at = now + self.validation_interval_s
            if self.relocalizing and locked and position_std <= self.relocalize_std_m:
                self.relocalizing = False
                self.relocalize_reason = ''
                self.sweep_queue = []
                self.sweep_index = 0
                self.sweep_count = 0
                self.sweep_failed = False

    def update(self, now, *, pose, tags_internal, locked, position_std,
               measured_pulse_us=None, last_tag_at=None):
        with self.lock:
            if self.moving_since is None:
                self.moving_since = now
            if last_tag_at is not None and (self.last_accepted_tag_at is None or last_tag_at > self.last_accepted_tag_at):
                self.last_accepted_tag_at = last_tag_at

            # Require firmware readback match (when reported) plus settle delay.
            ack_ok = (measured_pulse_us is None
                      or abs(measured_pulse_us - self.target_pulse_us) <= self.pulse_tolerance_us)
            if ack_ok:
                if self.ack_at is None:
                    self.ack_at = now
                if not self.settled and now - self.ack_at >= self.settle_s:
                    self.settled = True
                    self.settled_at = now
                    self.dwell_started = now
            else:
                self.ack_at = None
                self.settled = False
                self.settled_at = None

            if not self.relocalizing:
                preferred = self.best_preset_for_tags(pose, tags_internal) if locked else None
                in_range = self._tags_in_range(pose, tags_internal)
                if not locked:
                    self._start_sweep_locked('initial_lock', now)
                elif self.checkpoint_requested:
                    self.checkpoint_requested = False
                    if in_range:
                        self._start_sweep_locked(self.checkpoint_reason or 'checkpoint_validation',
                                                 now, start_preset=preferred)
                    else:
                        desired = self._best_preset_with_hysteresis(pose, tags_internal, now)
                        self._command_preset_locked(desired, now)
                elif position_std >= self.relocalize_std_m:
                    self._start_sweep_locked('high_uncertainty', now, start_preset=preferred)
                elif (in_range and self.last_accepted_tag_at is not None
                      and now - self.last_accepted_tag_at >= self.lost_tag_timeout_s):
                    self._start_sweep_locked('tag_timeout', now, start_preset=preferred)
                elif (self.validation_interval_s > 0 and self.next_validation_at is not None
                      and now >= self.next_validation_at):
                    self.next_validation_at = now + self.validation_interval_s
                    if in_range:
                        self._start_sweep_locked('periodic_validation', now, start_preset=preferred)
                    else:
                        desired = self._best_preset_with_hysteresis(pose, tags_internal, now)
                        self._command_preset_locked(desired, now)
                else:
                    if self.validation_interval_s > 0 and self.next_validation_at is None:
                        self.next_validation_at = now + self.validation_interval_s
                    desired = self._best_preset_with_hysteresis(pose, tags_internal, now)
                    self._command_preset_locked(desired, now)
            elif self.settled and self.dwell_started is not None and now - self.dwell_started >= self.dwell_s:
                self.sweep_index += 1
                if self.sweep_index >= len(self.sweep_queue):
                    self.sweep_count += 1
                    self.sweep_index = 0
                    if self.sweep_count >= self.max_sweeps:
                        self.sweep_failed = True
                self._command_preset_locked(self.sweep_queue[self.sweep_index], now)

            return {
                'enabled': True,
                'target_preset': self.target_preset,
                'target_angle_deg': self.presets[self.target_preset],
                'target_pulse_us': self.target_pulse_us,
                'measured_pulse_us': measured_pulse_us,
                'settled': self.settled,
                'settled_preset': self.target_preset if self.settled else None,
                'relocalizing': self.relocalizing,
                'hold_rover': self.relocalizing,
                'reason': self.relocalize_reason,
                'sweep_count': self.sweep_count,
                'sweep_failed': self.sweep_failed,
            }
