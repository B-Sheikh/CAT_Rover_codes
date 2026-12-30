"""Calibrate the camera from a short drive in front of the surveyed AprilTags.

The operator drives in short moves and pauses. `Recorder` stores the tag corners
at every pause, plus the wheel counts and gyro turn between pauses. `solve` then
finds the lens, camera position, wheel scale and gyro direction that explain all
of it. Standing still removes camera delay and motion blur from the measurement.

`solve` runs in its own process (this file as a program), so it can never delay
the motor control loop.
"""
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time

import numpy as np

from protocol import delta32

WHEELS = ('front-left', 'rear-left', 'front-right', 'rear-right')
MIN_STOPS, MAX_STOPS = 10, 60
SAME_PX = 1.5  # tag corners this close were seen from the same place
LIDAR_MOVED = 150, .035  # counts of 0.2 mm, radians: scan matching jitters by millimetres at rest
SILENT_S = 1.  # without motion data for this long, a move may have gone unmeasured
WIDTH, HEIGHT = 640, 480
# Largest accepted one-sigma error of each result.
LIMITS = {'focal_pct': 2., 'x_m': .025, 'y_m': .025, 'z_m': .015, 'angle_deg': .9, 'wheel_pct': 3.}
# log f, cx, cy, k1, mount xyz, mount turn xyz, four wheel scales, track, gyro scale,
# survey error of the second tag (x, y, yaw)
GLOBALS = 19


class NotReady(ValueError):
    """More or different stops are needed; nothing is wrong yet."""


def save_settings(path, changes, samples=None):
    path = Path(path)
    data = json.loads(path.read_text())
    data.update(changes)
    data.setdefault('assumed_samples', {}).update(samples or {})
    shutil.copy2(path, path.with_suffix('.json.bak'))
    temporary = path.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(data, indent=2) + '\n')
    temporary.replace(path)


class StopLog:
    """The recorded stops on disk, so that a lost cable, a restart or Cancel costs none."""
    def __init__(self, config_path):
        self.path = Path(config_path).resolve().with_name('calibration_stops.json')

    @staticmethod
    def key(cfg):
        """Stops only belong together while these stay the same."""
        data = problem_data(cfg, [])
        del data['stops']
        # Wheel counts are only comparable with the same encoder settings.
        return json.loads(json.dumps(dict(data, resolution=[WIDTH, HEIGHT], camera=cfg.get('camera_device'))))

    def _read(self):
        data = json.loads(self.path.read_text())
        for stop in data['stops']:
            corners = [np.array(c, float) for c in stop['tags'].values()]
            if not corners or any(c.shape != (4, 2) or not np.isfinite(c).all() for c in corners):
                raise ValueError('bad tag corners')
            if stop['leg'] is not None:
                leg = [np.array(stop['leg'][k], float) for k in ('path', 'net', 'ahead', 'side', 'driven')]
                if any(v.shape != (4,) or not np.isfinite(v).all() for v in leg) or not math.isfinite(stop['leg']['turn']):
                    raise ValueError('bad movement')
        return data

    def count(self):
        try:
            return len(self._read()['stops'])
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            return 0

    def load(self, cfg):
        """The earlier stops, or [] after putting unusable ones aside."""
        try:
            data = self._read()
            if data['key'] == self.key(cfg):
                kept = []
                for stop in data['stops']:      # earlier versions also stored a standing rover
                    if not kept or not same_view(kept[-1]['tags'], stop['tags']):
                        kept.append(stop)
                if len(kept) < MAX_STOPS:
                    return kept
        except FileNotFoundError:
            return []
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            pass
        self.set_aside()
        return []

    def save(self, cfg, stops):
        partial = self.path.with_suffix('.partial')
        with partial.open('w') as f:
            json.dump({'key': self.key(cfg), 'stops': stops}, f)
            f.flush()
            os.fsync(f.fileno())  # pulling the Pi's power must not lose it either
        partial.replace(self.path)

    def set_aside(self):
        """Stop using the stops, but keep the last set for inspection."""
        try:
            self.path.replace(self.path.with_name('calibration_stops.old.json'))
        except FileNotFoundError:
            pass


def same_view(a, b):
    return a.keys() == b.keys() and all(np.abs(np.subtract(a[k], b[k])).max() < SAME_PX for k in a)


class Recorder:
    """Turns live telemetry and frames into stops. Pure bookkeeping; moves nothing."""
    def __init__(self, averaged=False, stops=()):
        self.averaged = averaged
        self.lock = threading.Lock()
        self.stops, self.views, self.still_gyro = list(stops), [], []
        self.previous = self.still_since = self.bias = None
        self.recorded_here = self.unmoved = False
        self.look = None            # tags in the last judged picture at this stop; {} means none
        self.last_moving = -math.inf
        self.heard = -math.inf
        self.gap = bool(self.stops)  # nobody measured how it moved since the earlier stops
        self._clear_leg()

    def _clear_leg(self):
        # `turn` is integrated without knowing the gyro's sign; mirroring it only flips `side`.
        self.turn, self.path, self.net = 0., np.zeros(4), np.zeros(4)
        self.ahead, self.side, self.driven = np.zeros(4), np.zeros(4), np.zeros(4)

    def telemetry(self, packet, wheel_pwm, now):
        with self.lock:
            if now - self.heard > SILENT_S:
                # Nothing was measured meanwhile, so it may have been moved.
                self.gap, self.still_since = self.gap or self.heard > -math.inf, None
                self.still_gyro, self.views, self.recorded_here = [], [], False
            self.heard = now
            old, self.previous = self.previous, packet
            if old is not None and packet.ms == old.ms:
                return
            if packet.imu_yaw_rate_radps is None or not packet.imu_valid:
                self.gap, self.previous = True, None
                return
            if old is None:
                return
            dt = delta32(packet.ms, old.ms) / 1000.
            if not 0 < dt <= .5:
                self.gap = True
                return
            counts = np.array([delta32(a, b) for a, b in zip(packet.counts, old.counts)], float)
            rate = packet.imu_yaw_rate_radps
            moving = (np.abs(counts).max() > 1 or any(wheel_pwm)
                      or abs(rate - (self.bias or 0.)) > (.05 if self.bias is not None else .2))
            if moving:
                self.last_moving = now
                self.still_since, self.still_gyro, self.views = None, [], []
                self.recorded_here = False
                self.look = None
            else:
                if self.still_since is None:
                    self.still_since = now
                self.still_gyro.append(rate)
                if len(self.still_gyro) >= 10:
                    self.bias = float(np.mean(self.still_gyro[-40:]))
            # LiDAR motion is already the average over the interval; a gyro is a sample.
            average = rate if self.averaged else .5 * (rate + old.imu_yaw_rate_radps)
            step = (average - (self.bias or 0.)) * dt if moving else 0.
            middle = self.turn + step / 2
            self.turn += step
            self.path += np.abs(counts)
            self.net += counts
            self.ahead += counts * math.cos(middle)
            self.side += counts * math.sin(middle)
            self.driven += counts * np.sign(np.repeat(wheel_pwm, 2))

    @property
    def settled(self):
        return self.still_since is not None and self.bias is not None

    def frame(self, stamp, corners):
        """corners: {tag id: 4x2 pixels} seen in one frame. True when a stop was added."""
        with self.lock:
            if (not self.settled or stamp < self.still_since + .5 or stamp > self.heard + SILENT_S or self.recorded_here
                    or len(self.stops) >= MAX_STOPS):
                return False
            self.views.append(corners)
            if len(self.views) < 6:
                return False
            tags = {}
            for tag_id in set().union(*self.views):
                seen = np.array([v[tag_id] for v in self.views if tag_id in v], float).reshape(-1, 4, 2)
                if len(seen) >= 4 and seen.std(axis=0).max() < .8:
                    tags[str(tag_id)] = np.median(seen, axis=0).tolist()
            self.views = []
            self.look = tags
            if not tags:
                return False
            self.recorded_here = True
            if self.averaged:
                small = np.abs(self.net).max() < LIDAR_MOVED[0] and abs(self.turn) < LIDAR_MOVED[1]
            else:
                small = self.path.max() < 8 and abs(self.turn) < .04
            same = bool(self.stops) and same_view(tags, self.stops[-1]['tags'])
            # After a gap only the picture can tell whether it moved.
            self.unmoved = bool(self.stops) and (same if self.gap else small or same and self.averaged)
            if self.unmoved:
                return False
            leg = None if not self.stops or self.gap else {
                'turn': self.turn, 'path': self.path.tolist(), 'net': self.net.tolist(), 'ahead': self.ahead.tolist(),
                'side': self.side.tolist(), 'driven': self.driven.tolist()}
            self.stops.append({'tags': tags, 'leg': leg})
            self.gap = False
            self._clear_leg()
            return True

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.stops))


def rotation(v):
    angle = np.linalg.norm(v)
    if angle < 1e-12:
        return np.eye(3)
    x, y, z = np.asarray(v) / angle
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def rpy_from_matrix(r):
    return (math.atan2(r[2][1], r[2][2]), math.asin(max(-1., min(1., -r[2][0]))), math.atan2(r[1][0], r[0][0]))


def turned(angle):
    return rotation((0., 0., angle))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Problem:
    def __init__(self, stops, tags, tag_size, diameters, track, nominal_counts, measured_metres=False):
        # LiDAR motion is in true metres and does not slip; wheel counts are neither.
        self.measured_metres = measured_metres
        """tags: {id: 4x4 pose in the internal arena frame}."""
        h = tag_size / 2
        square = np.array([[-h, h, 0, 1], [h, h, 0, 1], [h, -h, 0, 1], [-h, -h, 0, 1]])
        self.stops, self.count, self.track = stops, len(stops), track
        self.owner, world, pixels = [], [], []
        for index, stop in enumerate(stops):
            for tag_id, corners in stop['tags'].items():
                self.owner.append(index)
                world.append((square @ np.asarray(tags[int(tag_id)]).T)[:, :3])
                pixels.append(corners)
        self.owner, self.world, self.pixels = np.array(self.owner), np.array(world), np.array(pixels, float)
        self.tags, self.size = tags, tag_size
        self.legs = [(i, s['leg']) for i, s in enumerate(stops) if i and s['leg']]
        self.leg_at = np.array([i for i, _ in self.legs], int)
        def column(key):
            return np.array([leg[key] for _, leg in self.legs], float)
        self.turn = column('turn')
        self.signs = self._encoder_signs(column('driven'), column('path'))
        nominal = np.pi * np.asarray(diameters, float) / np.asarray(nominal_counts, float)
        # A wrong nominal count is fine: the first scale comes from the tags in `start`.
        self.metres = self.signs * nominal
        self.path, self.net, self.ahead, self.side = (column(k) for k in ('path', 'net', 'ahead', 'side'))
        self.unit = 1.
        self.gyro_sign = 1
        # Assumed noise; `refine` replaces it with what the drive really showed.
        self.pixel_noise = self.motion_noise = 1.
        self.tag_slack = 1e-5
        ids = np.array([int(k) for stop in stops for k in stop['tags']])
        self.second = ids == ids.max() if len(set(ids.tolist())) == 2 else np.zeros(len(ids), bool)
        self.second_id = int(ids.max())

    @staticmethod
    def _encoder_signs(driven, path):
        total, used = driven.sum(axis=0), path.sum(axis=0)
        for name, amount in zip(WHEELS, used):
            if amount < 50:
                raise NotReady(f'The {name} encoder has hardly counted. Drive further; if it stays, check that encoder')
        for name, amount, distance in zip(WHEELS, total, used):
            if abs(amount) < .5 * distance:
                raise ValueError(f'The {name} encoder does not follow the wheel direction. Check its A and B wires')
        return np.sign(total)

    def camera_poses(self, focal):
        """Every possible world camera pose for each stop: two per tag."""
        import cv2
        h = self.size / 2
        square = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float32)
        k = np.array([[focal, 0, WIDTH / 2], [0, focal, HEIGHT / 2], [0, 0, 1]], float)
        found = [[] for _ in self.stops]
        for index, stop in enumerate(self.stops):
            for tag_id, corners in stop['tags'].items():
                _, turns, places, errors = cv2.solvePnPGeneric(square, np.array(corners, np.float32), k, None,
                                                               flags=cv2.SOLVEPNP_IPPE_SQUARE)
                for r, t in zip(turns, places):
                    pose = np.eye(4)
                    pose[:3, :3], pose[:3, 3] = cv2.Rodrigues(r)[0], t.ravel()
                    pose = np.asarray(self.tags[int(tag_id)]) @ np.linalg.inv(pose)
                    if pose[2, 3] > 0:
                        found[index].append(pose)
        if any(not poses for poses in found):
            raise ValueError('A tag view could not be solved. Check the tag width, height and that it is upright')
        return found

    def start(self, focal, bearing):
        """Starting guess: pick the tag views whose heading agrees with the gyro."""
        found = self.camera_poses(focal)
        best = None
        for sign in (1, -1):
            gyro = np.zeros(self.count)
            for i, leg in self.legs:
                gyro[i] = sign * leg['turn']
            gyro = np.cumsum(gyro)
            offsets = [[wrap(math.atan2(p[1, 2], p[0, 2]) - g) for p in poses] for poses, g in zip(found, gyro)]
            for guess in (o for row in offsets for o in row):
                misses = [min(abs(wrap(o - guess)) for o in row) for row in offsets]
                cost = sum(min(m, .5) for m in misses)
                if best is None or cost < best[0]:
                    best = (cost, sign, guess, gyro, offsets)
        _, self.gyro_sign, guess, gyro, offsets = best
        chosen = [poses[int(np.argmin([abs(wrap(o - guess)) for o in row]))] for poses, row in zip(found, offsets)]
        yaw = gyro + guess - bearing
        self.base = turned(bearing) @ turned(-(guess + gyro[0])) @ chosen[0][:3, :3]
        place = np.array([p[:3, 3] for p in chosen])
        if self.legs:
            travelled = np.linalg.norm(np.diff(place[:, :2], axis=0), axis=1)[self.leg_at - 1].sum()
            rolled = np.linalg.norm(np.stack(((self.ahead * self.metres).mean(1), (self.side * self.metres).mean(1))), axis=0).sum()
            self.unit = travelled / rolled if rolled > .01 and travelled > .05 and not self.measured_metres else 1.
        shared = np.zeros(GLOBALS)
        shared[0], shared[6] = math.log(focal), np.median(place[:, 2])
        shared[10:14], shared[14], shared[15] = 1., 1.5 * self.track, 1.
        return np.concatenate((shared, np.column_stack((place[:, :2], yaw)).ravel()))

    def project(self, x):
        focal, mount, turn = math.exp(x[0]), x[4:7], self.base @ rotation(x[7:10])
        pose = x[GLOBALS:].reshape(-1, 3)[self.owner]
        world = self.world
        if self.second.any():
            place = np.asarray(self.tags[self.second_id])[:3, 3]
            moved = (world - place) @ turned(x[18]).T + place + (x[16], x[17], 0.)
            world = np.where(self.second[:, None, None], moved, world)
        delta = world - np.column_stack((pose[:, :2], np.zeros(len(pose))))[:, None]
        c, s = np.cos(pose[:, 2])[:, None], np.sin(pose[:, 2])[:, None]
        body = np.stack((c * delta[..., 0] + s * delta[..., 1], -s * delta[..., 0] + c * delta[..., 1], delta[..., 2]), -1)
        seen = (body - mount) @ turn
        flat = seen[..., :2] / np.maximum(seen[..., 2:], .05)
        radial = 1 + x[3] * (flat ** 2).sum(-1, keepdims=True)
        return focal * flat * radial + (WIDTH / 2 + x[1], HEIGHT / 2 + x[2])

    def residuals(self, x):
        """(tag residuals per view, motion residuals per leg, priors), all in sigmas."""
        pixels = (self.project(x) - self.pixels).reshape(len(self.owner), 8)
        pose = x[GLOBALS:].reshape(-1, 3)
        scale = self.metres * self.unit * x[10:14]
        a, b = pose[self.leg_at - 1], pose[self.leg_at]
        dx, dy = (b - a)[:, 0], (b - a)[:, 1]
        c, s = np.cos(a[:, 2]), np.sin(a[:, 2])
        turn = wrap(b[:, 2] - a[:, 2])
        gyro = self.gyro_sign * x[15] * self.turn
        rolled = np.abs(self.path * scale).mean(1)
        slip = .010 + .01 * rolled if self.measured_metres else .006 + .04 * rolled + .015 * np.abs(turn)
        forward = (self.ahead * scale).mean(1)
        left = self.gyro_sign * (self.side * scale).mean(1)
        wheel = self.net * scale
        side = np.array([-1., -1., 1., 1.])
        expected = wheel.mean(1, keepdims=True) + side * turn[:, None] * x[14] / 2
        motion = np.column_stack(((c * dx + s * dy - forward) / slip, (-s * dx + c * dy - left) / slip,
                                  wrap(turn - gyro) / (.008 + .02 * np.abs(gyro)),
                                  .5 * (wheel - expected) / (.01 + .08 * rolled[:, None])))
        pixels, motion = pixels / self.pixel_noise, motion / self.motion_noise
        priors = np.array([x[1] / 15., x[2] / 15., x[3] / .15, *((x[10:14] - 1.) / .01 if self.measured_metres else (x[10:14] - x[10:14].mean()) / .05),
                           (x[15] - 1.) / .01, (x[14] / self.track - 1.5) / 1., *(x[16:19] / self.tag_slack)])
        return pixels, motion, priors

    def fit(self, x, rounds=40):
        def stack(x):
            pixels, motion, priors = self.residuals(x)
            r = np.concatenate((pixels.ravel(), motion.ravel(), priors))
            w = np.ones_like(r)
            tags = pixels.size
            size = np.abs(r[:-len(priors)])
            limit = np.where(np.arange(len(size)) < tags, 1.5, 2.5)
            w[:-len(priors)] = np.minimum(1., limit / np.maximum(size, 1e-9))
            loss = np.where(size < limit, .5 * size ** 2, limit * (size - .5 * limit)).sum() + .5 * (priors ** 2).sum()
            return r, w, loss
        damping = 1e-3
        r, w, loss = stack(x)
        for _ in range(rounds):
            jacobian = self.jacobian(x, r, stack)
            jw = jacobian * w[:, None]
            normal, slope = jacobian.T @ jw, jw.T @ r
            improved = False
            for _ in range(8):
                step = np.linalg.solve(normal + np.diag(damping * np.diag(normal) + 1e-9), -slope)
                step[GLOBALS:] = np.clip(step[GLOBALS:], -1., 1.)
                trial = stack(x + step)
                if np.isfinite(trial[2]) and trial[2] < loss:
                    change = loss - trial[2]
                    x, (r, w, loss) = x + step, trial
                    damping, improved = max(1e-9, damping / 5), True
                    break
                damping *= 6
            if not improved or change < 1e-6 * (1 + loss):
                break
        jacobian = self.jacobian(x, r, stack)
        covariance = np.linalg.inv((jacobian * w[:, None]).T @ jacobian + 1e-9 * np.eye(len(x)))
        return x, loss, covariance

    def refine(self, x):
        """Fit again with the noise this drive showed, not the cautious guess."""
        for _ in range(2):
            pixels, motion, _ = self.residuals(x)
            # 1.4: about half of the measurements are used up by the unknown stops.
            self.pixel_noise = max(.5, 1.4 * float(np.sqrt(np.mean(pixels ** 2))) * self.pixel_noise)
            self.motion_noise = max(.35, 1.4 * float(np.sqrt(np.mean(motion ** 2))) * self.motion_noise)
            x, loss, covariance = self.fit(x)
        return x, covariance

    def direction_sigma(self, x, covariance):
        """Angle error at the picture centre, where lens centre and camera turn trade off."""
        def direction(v):
            ray = np.array([-v[1] / math.exp(v[0]), -v[2] / math.exp(v[0]), 1.])
            return self.base @ rotation(v[7:10]) @ (ray / np.linalg.norm(ray))
        slope = np.zeros((3, 10))
        for i in range(10):
            moved = x[:10].copy()
            moved[i] += 1e-6
            slope[:, i] = (direction(moved) - direction(x[:10])) / 1e-6
        spread = math.sqrt(max(0., np.linalg.eigvalsh(slope @ covariance[:10, :10] @ slope.T)[-1]))
        return max(spread, math.sqrt(covariance[9, 9]))

    def jacobian(self, x, r, stack):
        views, legs = len(self.owner), len(self.legs)
        out = np.zeros((len(r), len(x)))
        for i in range(GLOBALS):
            moved = x.copy()
            moved[i] += 1e-6
            out[:, i] = (stack(moved)[0] - r) / 1e-6
        # A stop affects only its own views and the legs either side of it, so
        # every second stop can be moved at the same time.
        row_view = np.repeat(self.owner, 8)
        row_leg = np.repeat(self.leg_at, 7)
        for axis in range(3):
            for parity in (0, 1):
                stops = np.arange(parity, self.count, 2)
                moved = x.copy()
                moved[GLOBALS + 3 * stops + axis] += 1e-6
                change = (stack(moved)[0] - r) / 1e-6
                rows = np.flatnonzero(row_view % 2 == parity)
                out[rows, GLOBALS + 3 * row_view[rows] + axis] = change[rows]
                near = np.where(row_leg % 2 == parity, row_leg, row_leg - 1)
                rows = 8 * views + np.arange(7 * legs)
                out[rows, GLOBALS + 3 * near + axis] = change[rows]
        return out


class BadLegs(Exception):
    """A few moves disagree with all the others."""


def solve(data):
    """Returns the calibration, raises NotReady for more data or ValueError for a real problem.

    One slipped or badly tracked move must not spoil every good stop, however many are
    added. Up to a fifth of the moves may be left out when they clearly do not fit."""
    stops = [dict(stop) for stop in data['stops']]
    allowed = sum(1 for stop in stops[1:] if stop['leg']) // 5
    while True:
        try:
            return _solve(dict(data, stops=stops), drop=allowed)
        except BadLegs as bad:
            for index in bad.args[0]:
                stops[index]['leg'] = None
                allowed -= 1


def _solve(data, drop):
    stops = data['stops']
    if len(stops) < MIN_STOPS:
        raise NotReady(f'{len(stops)} of at least {MIN_STOPS} stops recorded')
    problem = Problem(stops, {int(k): v for k, v in data['tags'].items()}, data['tag_size_m'],
                      data['wheel_diameter_m'], data['track_width_m'], data['counts_per_rev'], data.get('measured_metres', False))
    if len(problem.legs) < MIN_STOPS - 2:
        raise NotReady('Telemetry was interrupted too often. Keep going')
    turns = problem.turn
    if turns.max() < .15 or turns.min() > -.15:
        if data.get('measured_metres'):     # LiDAR turns: positive is left
            left, right = (max(0., math.degrees(side)) for side in (turns.max(), -turns.min()))
            missing = ' and '.join(name for name, size in (('LEFT', left), ('RIGHT', right)) if size < 8.6)
            raise NotReady(f'Turn {missing} by 15-40 degrees between two stops, slowly and nearly on the spot '
                           f'(largest single turn so far: left {left:.0f}, right {right:.0f} degrees)')
        raise NotReady('Turn both left and right between stops')
    best = None
    problem.tag_slack = .15  # first let the second tag move, to check the entered positions
    for focal in (520., 760.):
        for bearing in (math.pi, 0., math.pi / 2, -math.pi / 2):
            try:
                x, loss, _ = problem.fit(problem.start(focal, bearing))
            except np.linalg.LinAlgError:
                continue
            # Wheels cannot roll backwards while driving forwards: that is the same drive mirrored.
            if 200 < math.exp(x[0]) < 2500 and x[10:14].min() > 0 and (best is None or loss < best[0] - 1e-6):
                best = loss, x, problem.base, problem.unit, problem.gyro_sign
    if best is None:
        raise ValueError('No camera position explains the tag pictures. Check the tag width and positions, '
                         'and that W drives forward')
    _, x, problem.base, problem.unit, problem.gyro_sign = best
    x, covariance = problem.refine(x)
    if drop > 0:
        off = np.sqrt(np.mean(problem.residuals(x)[1] ** 2, axis=1)) * problem.motion_noise
        worst = [int(i) for i in np.argsort(-off) if off[i] > max(2.5, 4 * np.median(off))][:drop]
        if worst:
            raise BadLegs([int(problem.leg_at[i]) for i in worst])
    if problem.second.any():
        error, sigma = x[16:19], np.sqrt(np.diag(covariance))[16:19]
        if (np.hypot(*error[:2]) > max(.06, 2.5 * np.hypot(*sigma[:2]))
                or abs(error[2]) > max(math.radians(5), 2.5 * sigma[2])):
            raise ValueError(f'Tag {problem.second_id} appears {100 * np.hypot(*error[:2]):.0f} cm and '
                             f'{abs(math.degrees(error[2])):.0f} degrees away from its entered position. '
                             'Measure both tags again')
    problem.tag_slack, x[16:19] = 1e-5, 0.
    x, covariance = problem.refine(x)
    pixels, motion, _ = problem.residuals(x)
    rms = float(np.sqrt(np.mean(pixels ** 2) * 2)) * problem.pixel_noise
    if rms > 2.:
        raise ValueError(f'The tag pictures disagree by {rms:.1f} pixels. Check that the entered tag width and '
                         'positions match the real tags, and that both tags stand upright')
    if float(np.sqrt(np.mean(motion ** 2))) * problem.motion_noise > 2.5:
        raise ValueError('The wheel and gyro motion does not match what the camera saw. Check that W drives '
                         'forward, A and D steer correctly, and no wheel is slipping')
    sigma = np.sqrt(np.diag(covariance))
    scale = problem.metres * problem.unit * x[10:14]
    if x[14] < .3 * data['track_width_m']:
        raise ValueError('The wheels and gyro disagree about turning. Check that A turns left and D turns right, '
                         'and that the left and right encoders are not swapped')
    accuracy = {'focal_pct': 100 * sigma[0], 'x_m': sigma[4], 'y_m': sigma[5], 'z_m': sigma[6],
                'angle_deg': math.degrees(problem.direction_sigma(x, covariance)), 'wheel_pct': 100 * float(max(sigma[10:14]))}
    focal, turn = math.exp(x[0]), problem.base @ rotation(x[7:10])
    if abs(x[4]) > .6 or abs(x[5]) > .5 or not 0 < x[6] < 1.2:
        raise NotReady('The camera position is not clear yet. Turn more, and stop at different distances')
    hints = {'focal_pct': 'Turn on the spot in small steps while a tag stays in view',
             'x_m': 'Turn on the spot in small steps while a tag stays in view',
             'y_m': 'Turn on the spot in small steps while a tag stays in view',
             'z_m': 'Stop at different distances from a tag', 'angle_deg': 'Drive straight, then stop, a few times',
             'wheel_pct': 'Drive longer straight stretches between stops'}
    worst = max(LIMITS, key=lambda key: accuracy[key] / LIMITS[key])
    if accuracy[worst] > LIMITS[worst]:
        raise NotReady(hints[worst])
    names = ('x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad')
    axis = math.degrees(math.atan2(turn[1, 2], turn[0, 2]))
    return {'camera_matrix': [[focal, 0., float(WIDTH / 2 + x[1])], [0., focal, float(HEIGHT / 2 + x[2])], [0, 0, 1]],
            'distortion': [float(x[3]), 0., 0., 0., 0.],
            'camera_extrinsics': dict(zip(names, (round(float(v), 5) for v in (*x[4:7], *rpy_from_matrix(turn))))),
            'camera_facing_deg': round(axis, 1),
            'tag_max_range_m': round(min(4., focal * data['tag_size_m'] / 30), 2),
            'encoder_sign': [int(v) for v in problem.signs],
            'counts_per_rev': [round(float(math.pi * d / abs(m)), 1) for d, m in zip(data['wheel_diameter_m'], scale)],
            'imu_yaw_sign': int(problem.gyro_sign), 'effective_track_m': round(float(x[14]), 3),
            'rms_reprojection_px': round(rms, 3), 'stops': len(stops),
            'accuracy': {k: round(float(v), 4) for k, v in accuracy.items()}}


def problem_data(cfg, stops):
    from apriltag_localizer import transform
    from arena_frame import rulebook_to_internal
    samples, tags = cfg['assumed_samples'], {}
    for tag in samples['tag_map']:
        place = rulebook_to_internal(tag['x_rulebook'], tag['y_rulebook'], cfg['arena_height_m'])
        tags[str(tag['id'])] = transform((*place, tag['z_m']),
                                         (tag['roll_rad'], tag['pitch_rad'], tag['yaw_internal_rad'])).tolist()
    return {'stops': stops, 'tags': tags, 'tag_size_m': samples['tag_size_m'], 'track_width_m': cfg['track_width_m'],
            'wheel_diameter_m': cfg['wheel_diameter_m'], 'counts_per_rev': cfg['counts_per_rev'],
            'measured_metres': bool(cfg.get('lidar_odometry'))}


def solve_apart(data):
    """Run `solve` in a low-priority process."""
    done = subprocess.run(['nice', '-n', '10', sys.executable, str(Path(__file__).resolve())], input=json.dumps(data),
                          capture_output=True, text=True, timeout=90)
    if done.returncode:
        raise RuntimeError('The calibration calculation failed: ' + (done.stderr.strip().splitlines() or ['no detail'])[-1])
    reply = json.loads(done.stdout)
    if 'wait' in reply:
        raise NotReady(reply['wait'])
    if 'error' in reply:
        raise ValueError(reply['error'])
    return reply['result']


def save_result(path, cfg, result):
    """Write the lens file and the measured settings. Keeps the previous configuration as .bak."""
    path = Path(path).resolve()
    target = path.with_name('camera_calibration.json')
    if target.exists():
        shutil.copy2(target, target.with_suffix('.json.bak'))
    temporary = target.with_suffix('.json.tmp')
    temporary.write_text(json.dumps({'resolution': [WIDTH, HEIGHT], 'camera_matrix': result['camera_matrix'],
        'distortion': result['distortion'], 'rms_reprojection_px': result['rms_reprojection_px'],
        'views': result['stops'], 'accuracy': result['accuracy']}, indent=2) + '\n')
    temporary.replace(target)
    samples = cfg['assumed_samples']
    # LiDAR motion says nothing about the real encoders or gyro: keep their settings.
    measured = {} if cfg.get('lidar_odometry') else {'encoder_sign': result['encoder_sign'],
                                                      'counts_per_rev': result['counts_per_rev']}
    gyro = {} if cfg.get('lidar_odometry') else {'imu_yaw_sign': result['imu_yaw_sign']}
    save_settings(path, {**measured, 'calibration_confirmed': True, 'measurement_status': 'CONFIRMED'},
                  {'camera_calibration_path': str(target), 'webcam_width_px': WIDTH, 'webcam_height_px': HEIGHT,
                   'camera_mount': 'fixed_rear', 'camera_extrinsics': result['camera_extrinsics'],
                   'tag_max_range_m': result['tag_max_range_m'], **gyro,
                   'tag_map': samples['tag_map'], 'tag_size_m': samples['tag_size_m']})


class AutoCalibration:
    """Watches the preview camera while the operator drives, and saves when accurate enough."""
    def __init__(self, cfg, config_path, camera, *, solver=solve_apart, thread=True, lidar=None):
        from apriltag_localizer import AprilTagDecoder
        self.lidar, self.motion = lidar, None
        if lidar is not None:
            from lidar_wheels import PRECISE_STILL, LidarWheels, lidar_motion_config
            # Allow brisk pushing by hand, which can exceed the driving limits.
            # A brief thin scan would cost a whole move; matching itself needs 60 returns.
            cfg = dict(lidar_motion_config(cfg), max_wheel_mps=.8, max_yaw_radps=1.6,
                       lidar_min_points=min(cfg['lidar_min_points'], 60))
            self.motion = LidarWheels(cfg, PRECISE_STILL, pushed=True)
        self.cfg, self.config_path, self.camera, self.solver = cfg, config_path, camera, solver
        self.decoder = AprilTagDecoder([tag['id'] for tag in cfg['assumed_samples']['tag_map']])
        self.log = StopLog(config_path)
        self.recorder = Recorder(averaged=lidar is not None, stops=self.log.load(cfg))
        self.resumed = self.logged = len(self.recorder.stops)
        self.last_stamp, self.solved_at, self.applied = None, 0, False
        self.hint, self.error, self.result = '', '', None
        self.lidar_lost, self.lidar_tried = '', 0.
        self.scan = self.drive = None
        self.done = threading.Event()
        self.thread = None
        if thread:
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()

    def telemetry(self, packet, wheel_pwm, now):
        if self.done.is_set():
            return
        if self.motion is not None:
            packet, wheel_pwm = self._lidar_motion(packet, now)
            if packet is None:
                return
        self.recorder.telemetry(packet, wheel_pwm, now)

    def _lidar_motion(self, packet, now):
        from lidar_navigation import TrackingGapError
        try:
            scan = self.lidar.get()
        except RuntimeError as exc:
            # A loose cable must not cost the recorded stops. `step` opens it again.
            self.lidar_lost = self.lidar_lost or str(exc)
            return None, None
        self.scan = scan
        if scan is None:
            return None, None
        if self.lidar_lost:
            self.lidar_lost = ''
            self.motion.restart()
            # It may have been moved meanwhile: the next stop starts a new leg.
            return replace(packet, imu_valid=False, ms=int(now * 1000) & 0xffffffff), (0, 0)
        try:
            measured = self.motion.update(packet, scan, now)
        except TrackingGapError:
            # Moved too fast or blocked: start a new leg from here.
            self.motion.restart()
            return replace(packet, imu_valid=False, ms=int(now * 1000) & 0xffffffff), (0, 0)
        if measured is None:
            return None, None
        old = self.recorder.previous
        moved = [delta32(a, b) for a, b in zip(measured.counts, old.counts)] if old and old.imu_valid else [0] * 4
        # These counts already carry the true direction, so pushing by hand works too.
        return measured, tuple((d > 0) - (d < 0) for d in (moved[0], moved[2]))

    def _run(self):
        while not self.done.is_set():
            try:
                self.step()
            except Exception as exc:
                self.error = str(exc)
            self.done.wait(.03)
        if self.lidar is not None:
            self.lidar.close()

    def _reopen_lidar(self):
        from lidar import Lidar
        self.lidar_tried = time.monotonic()
        self.lidar.close()
        self.lidar = Lidar(self.cfg)

    def step(self):
        if self.lidar_lost and time.monotonic() - self.lidar_tried > 4.:
            self._reopen_lidar()
        frame = self.camera.get()
        if frame is not None and frame[0] != self.last_stamp:
            self.last_stamp = frame[0]
            recorder = self.recorder
            if recorder.settled and not recorder.recorded_here:
                if frame[1].shape[1::-1] != (WIDTH, HEIGHT):
                    raise ValueError(f'Calibration needs a {WIDTH}x{HEIGHT} picture')
                recorder.frame(frame[0], self.decoder.detect(frame[1]))
        stops = len(self.recorder.stops)
        if stops != self.logged:
            self.logged = stops
            try:
                self.log.save(self.cfg, self.recorder.snapshot())
            except OSError as exc:
                self.error = f'The stops could not be saved to disk: {exc}'
        if stops >= MIN_STOPS and stops >= self.solved_at + 2 or stops == MAX_STOPS != self.solved_at:
            self.solved_at = stops
            try:
                result = self.solver(problem_data(self.cfg, self.recorder.snapshot()))
            except NotReady as exc:
                self.hint, self.error = str(exc), ''
            except ValueError as exc:
                self.hint, self.error = '', str(exc)
            else:
                if self.done.is_set():
                    return
                save_result(self.config_path, self.cfg, result)
                self.log.set_aside()
                self.result, self.hint, self.error = result, '', ''
                self.done.set()
            if stops == MAX_STOPS and self.result is None:
                self.log.set_aside()
                self.error = (self.error or self.hint) + '. Nothing was saved; start the calibration again'
                self.done.set()

    def status(self, now):
        recorder = self.recorder
        still = recorder.still_since is not None
        if self.result:
            message = 'Calibration saved'
        elif self.done.is_set():
            message = 'Calibration stopped'
        elif self.lidar_lost:
            message = ('The LiDAR USB connection was lost. Push its cable in firmly; it reconnects by itself and the '
                       'recorded stops are kept')
        elif self.motion is not None and not self.motion.started:
            message = 'Waiting for the LiDAR to track its surroundings' + (f' ({self.motion.problem})' if self.motion.problem else '')
        elif recorder.bias is None:
            message = 'Keep the rover still for a second'
        elif not still:
            message = 'Moving. Stop and wait for the next recording'
        elif recorder.recorded_here and recorder.unmoved:
            message = 'Not counted: the rover has not moved since the last stop. Move it 10-30 cm or turn it 15-40 degrees'
        elif recorder.recorded_here:
            message = 'Recorded. Make another short move, then stop'
        else:
            message = 'Hold still: looking for a tag. If none is found, move until a tag is in the picture'
        drive = self.drive
        if drive and not self.done.is_set():
            message = f'Driving by itself. {drive.message}' if not drive.error else 'The rover stopped driving by itself'
        return {'active': not self.done.is_set(), 'driving': bool(drive and not drive.error), 'resumed': self.resumed, 'stops': len(recorder.stops), 'needed': MIN_STOPS,
                'message': message, 'hint': '' if drive and not drive.error else self.hint,
                'error': (drive.error if drive else '') or self.error, 'result': self.result}

    def close(self):
        self.done.set()


def main():
    try:
        reply = {'result': solve(json.load(sys.stdin))}
    except NotReady as exc:
        reply = {'wait': str(exc)}
    except ValueError as exc:
        reply = {'error': str(exc)}
    json.dump(reply, sys.stdout)


if __name__ == '__main__':
    main()
