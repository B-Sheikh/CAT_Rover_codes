#!/usr/bin/env python3
"""
CAT Rover AprilTag localization bench and simulation.

Hold or mount a webcam, point it at AprilTags whose positions you entered in
apriltag_sim_config.json, and this shows (live) where the robot is in the arena, which
zone it is in, and where it should go next (dig zone -> berm -> dig zone ...),
routing around virtual rocks/craters that you click onto the map.

The demo and live modes visualize a simulated rover mission. Only live opens a
physical webcam. Neither mode controls physical rover hardware; competition
hardware uses competition_drive.py and its gated EKF/LiDAR runtime.

Quick start
  python apriltag_localize_sim.py selftest         # checks maths and rendered AprilTags
  python apriltag_localize_sim.py demo              # synthetic camera + AprilTag + moving rover
  python apriltag_localize_sim.py test              # mission simulation without camera processing
  python apriltag_localize_sim.py live              # real webcam + AprilTag + simulated rover

Frames (important)
  apriltag_sim_config.json uses RULEBOOK coordinates: origin at the marked corner of the
  arena diagram, X to the right (toward the excavation end), Y DOWN the diagram.
  Internally the maths uses the repo's right-handed frame: x = X, y = width - Y,
  yaw counter-clockwise positive (0 = facing +X). Both are printed.
  'facing' of a tag = direction its printed face points, in diagram terms:
  a tag on the left wall faces "east"; a tag on the top wall faces "south".

Needs: python3, numpy, opencv-contrib-python (or opencv-python >= 4.7), pygame-ce.
"""
import argparse
import heapq
import json
import math
import sys
import threading
import time
import random
from pathlib import Path

import numpy as np
import cv2

from apriltag_simulation import (
    FACING,
    PygameSimWindow,
    RoverSimulator,
    build_mission_targets,
    to_internal,
    to_rulebook,
    wrap,
    zone_of,
)

CFG_FILE = str(Path(__file__).with_name('apriltag_sim_config.json'))
CAM_FILE = 'camera.json'
FAMILIES = {'36h11': 'DICT_APRILTAG_36h11', '25h9': 'DICT_APRILTAG_25h9',
            '16h5': 'DICT_APRILTAG_16h5', '4x4_50': 'DICT_4X4_50'}

PRESETS = {
    # Competition-like numbers from the rulebook diagram (NOT to scale; confirm at briefing).
    'arena': {
        'notes': 'Rulebook diagram values. MEASURE every number marked (M) on the real arena/robot.',
        'arena': {'length_m': 9.0, 'width_m': 5.0},
        'tag_family': '36h11',
        'tag_size_m': 0.20,                      # (M) printed black-square edge, max 0.25
        'camera_mount': {'x_m': 0.0, 'y_m': 0.0, 'z_m': 0.30,   # (M) camera position in robot frame
                         'yaw_deg': 180.0,       # 0 = camera looks forward, 180 = looks backward
                         'pitch_deg': 0.0},
        'robot': {'length_m': 0.6, 'width_m': 0.5, 'margin_m': 0.10},   # (M)
        'zones': {'start': [0.0, 0.0, 2.0, 2.0],            # rulebook X0, Y0, X1, Y1
                  'construction': [0.0, 3.5, 2.0, 5.0],
                  'excavation': [7.5, 0.0, 9.0, 5.0]},
        'berm': {'center': [1.1, 4.2], 'length_m': 1.25, 'width_m': 0.9},   # center from briefing
        'dig_cells': [[8.2, 1.0], [8.2, 2.5], [8.2, 4.0]],
        'bucket_offset_m': 0.8,                  # (M) bucket reach ahead of robot centre
        'cycles': 2,
        'goal_tol_m': 0.20,
        'yaw_tol_deg': 15.0,
        'max_reproj_px': 4.0,
        'min_tag_px': 14.0,
        'trusted_range_m': 5.0,     # beyond this the position can jump by 20+ cm (see README of selftest)
        'simulation': {
            'start_pos': [1.0, 1.0],
            'start_yaw_deg': 0.0,
            'linear_speed_mps': 0.8,
            'angular_speed_deg_s': 120.0,
            'excavation_duration_s': 2.5,
            'dumping_duration_s': 2.5,
            'waypoint_tol_m': 0.08,
        },
        'tags': [
            {'id': 0, 'X': 0.0, 'Y': 0.4, 'z': 0.30, 'facing': 'east'},
            {'id': 1, 'X': 0.0, 'Y': 1.6, 'z': 0.30, 'facing': 'east'},
            {'id': 2, 'X': 1.0, 'Y': 0.0, 'z': 0.30, 'facing': 'south'},
            {'id': 3, 'X': 1.8, 'Y': 0.0, 'z': 0.30, 'facing': 'south'},
        ],
    },
    # Small version for testing in a room with the webcam held by hand.
    'room': {
        'notes': 'Room-scale test. Left wall of the "arena" = a real wall you stuck tags on.',
        'arena': {'length_m': 4.0, 'width_m': 3.0},
        'tag_family': '36h11',
        'tag_size_m': 0.15,                      # (M) measure the printed black square!
        'camera_mount': {'x_m': 0.0, 'y_m': 0.0, 'z_m': 0.30, 'yaw_deg': 0.0, 'pitch_deg': 0.0},
        'robot': {'length_m': 0.3, 'width_m': 0.25, 'margin_m': 0.05},
        'zones': {'start': [0.0, 0.0, 1.0, 1.0],
                  'construction': [0.0, 2.0, 1.0, 3.0],
                  'excavation': [3.0, 0.0, 4.0, 3.0]},
        'berm': {'center': [0.5, 2.5], 'length_m': 0.6, 'width_m': 0.45},
        'dig_cells': [[3.5, 0.8], [3.5, 2.2]],
        'bucket_offset_m': 0.3,
        'cycles': 2,
        'goal_tol_m': 0.20,
        'yaw_tol_deg': 15.0,
        'max_reproj_px': 4.0,
        'min_tag_px': 14.0,
        'trusted_range_m': 2.5,
        'simulation': {
            'start_pos': [0.5, 0.5],
            'start_yaw_deg': 0.0,
            'linear_speed_mps': 0.5,
            'angular_speed_deg_s': 120.0,
            'excavation_duration_s': 2.0,
            'dumping_duration_s': 2.0,
            'waypoint_tol_m': 0.06,
        },
        'tags': [   # (M) measure X along the floor from the wall (0), Y along the wall, z = tag centre height
            {'id': 0, 'X': 0.0, 'Y': 0.8, 'z': 0.50, 'facing': 'east'},
            {'id': 1, 'X': 0.0, 'Y': 1.5, 'z': 0.50, 'facing': 'east'},
            {'id': 2, 'X': 0.0, 'Y': 2.2, 'z': 0.50, 'facing': 'east'},
        ],
    },
}


# ----------------------------------------------------------------------------- helpers
def load_json(path):
    return json.loads(Path(path).read_text())


def save_json(path, obj):
    Path(path).write_text(json.dumps(obj, indent=2))


def validate_config(cfg):
    L, W = cfg['arena']['length_m'], cfg['arena']['width_m']
    if L <= 0 or W <= 0:
        raise ValueError('arena size must be positive')
    if cfg['tag_size_m'] <= 0 or cfg['tag_size_m'] > 0.25:
        raise ValueError('tag_size_m must be in (0, 0.25] (rulebook max marker size is 25 cm)')
    if cfg['tag_family'] not in FAMILIES:
        raise ValueError(f"tag_family must be one of {sorted(FAMILIES)}")
    ids = [t['id'] for t in cfg['tags']]
    if len(set(ids)) != len(ids):
        raise ValueError('duplicate tag ids')
    for t in cfg['tags']:
        if t['facing'] not in FACING:
            raise ValueError(f"tag {t['id']}: facing must be east/west/north/south")
        if not (0 <= t['X'] <= L and 0 <= t['Y'] <= W):
            raise ValueError(f"tag {t['id']}: X/Y outside the arena")
    if not cfg['tags']:
        raise ValueError('no tags configured')
    for name in ('start', 'construction', 'excavation'):
        if len(cfg['zones'][name]) != 4:
            raise ValueError(f'zone {name} needs [X0, Y0, X1, Y1]')
    sim_cfg = cfg.get('simulation')
    if sim_cfg:
        if sim_cfg.get('linear_speed_mps', 0.8) <= 0:
            raise ValueError('simulation.linear_speed_mps must be positive')
        if sim_cfg.get('angular_speed_deg_s', 120.0) <= 0:
            raise ValueError('simulation.angular_speed_deg_s must be positive')
        if sim_cfg.get('excavation_duration_s', 2.5) <= 0 or sim_cfg.get('dumping_duration_s', 2.5) <= 0:
            raise ValueError('simulation excavation/dumping durations must be positive')


def load_config(path=CFG_FILE):
    if not Path(path).exists():
        raise SystemExit(f'{path} not found. Run: python localize_tags.py init --preset room')
    try:
        cfg = load_json(path)
    except json.JSONDecodeError as exc:
        raise SystemExit(f'Failed to parse {path}: {exc}') from exc
    validate_config(cfg)
    return cfg


def get_dictionary(family):
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, FAMILIES[family]))


# ----------------------------------------------------------------------------- tag geometry
def tag_corners_marker(size):
    """Corner order OpenCV returns: TL, TR, BR, BL; marker frame x right, y up, z toward viewer."""
    h = size / 2.0
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)


def tag_pose_world(tag, W):
    """Rotation (columns = tag x,y,z in world) and centre of a tag, internal frame."""
    x, y = to_internal(tag['X'], tag['Y'], W)
    n = np.array([*FACING[tag['facing']], 0.0])
    up = np.array([0.0, 0.0, 1.0])
    R = np.column_stack([np.cross(up, n), up, n])
    rot = math.radians(tag.get('rot_deg', 0.0))
    c, s = math.cos(rot), math.sin(rot)
    R = R @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    return R, np.array([x, y, tag.get('z', 0.3)])


def camera_rotation(heading, pitch_down):
    """R_wc (columns = camera x right, y down, z forward in world) for a level-roll camera."""
    ch, sh, cp, sp = math.cos(heading), math.sin(heading), math.cos(pitch_down), math.sin(pitch_down)
    z = np.array([ch * cp, sh * cp, -sp])
    x = np.array([sh, -ch, 0.0])
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def robot_from_camera(R_wc, t_wc, mount):
    """Robot (x, y, yaw) from a camera pose. Uses only the viewing direction on the ground
    plane for yaw, so a hand-held, slightly tilted camera still gives sensible values."""
    f = R_wc[:, 2]
    if math.hypot(f[0], f[1]) < 0.15:
        return None
    yaw = wrap(math.atan2(f[1], f[0]) - math.radians(mount['yaw_deg']))
    c, s = math.cos(yaw), math.sin(yaw)
    mx, my = mount['x_m'], mount['y_m']
    return t_wc[0] - (c * mx - s * my), t_wc[1] - (s * mx + c * my), yaw


# ----------------------------------------------------------------------------- localizer
class Localizer:
    def __init__(self, cfg, K, dist):
        self.cfg, self.K, self.dist = cfg, K, dist
        self.L, self.W = cfg['arena']['length_m'], cfg['arena']['width_m']
        self.size = cfg['tag_size_m']
        self.mount = cfg['camera_mount']
        self.marker_pts = tag_corners_marker(self.size)
        self.tag_R, self.tag_t, self.world_pts = {}, {}, {}
        for t in cfg['tags']:
            R, c = tag_pose_world(t, self.W)
            self.tag_R[t['id']], self.tag_t[t['id']] = R, c
            self.world_pts[t['id']] = (R @ self.marker_pts.T).T + c
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(get_dictionary(cfg['tag_family']), params)

    def detect(self, gray):
        corners, ids, _ = self.detector.detectMarkers(gray)
        out = {}
        if ids is None:
            return out
        for c, i in zip(corners, ids.flatten()):
            pts = np.asarray(c, dtype=np.float64).reshape(4, 2)
            side = np.mean([np.linalg.norm(pts[k] - pts[(k + 1) % 4]) for k in range(4)])
            out[int(i)] = {'corners': pts, 'side_px': float(side)}
        return out

    # -- candidate evaluation
    def _candidate(self, R_wc, t_wc, ids):
        obj = np.vstack([self.world_pts[i] for i in ids])
        img = np.vstack([self._img[i] for i in ids])
        R_cw = R_wc.T
        rvec, _ = cv2.Rodrigues(R_cw)
        proj, _ = cv2.projectPoints(obj, rvec, (-R_cw @ t_wc).reshape(3, 1), self.K, self.dist)
        err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img) ** 2, axis=1))))
        pose = robot_from_camera(R_wc, t_wc, self.mount)
        if pose is None:
            return None
        return {'R_wc': R_wc, 't_wc': t_wc, 'x': pose[0], 'y': pose[1], 'yaw': pose[2],
                'reproj_px': err, 'ids': list(ids)}

    def _plausible(self, c):
        m = 0.5
        t = c['t_wc']
        if not (-m <= t[0] <= self.L + m and -m <= t[1] <= self.W + m and -0.1 <= t[2] <= 2.5):
            return False
        for i in c['ids']:  # camera must be in front of each tag face
            n = self.tag_R[i][:, 2]
            if float(n @ (t - self.tag_t[i])) <= 0.02:
                return False
        return True

    def solve(self, dets, hint=None):
        """dets: output of detect(). hint: (x, y) of a recent pose, used to pick between the
        two mirror-image solutions a single distant tag can give."""
        min_px = self.cfg.get('min_tag_px', 14.0)
        known = {i: d for i, d in dets.items() if i in self.tag_R and d['side_px'] >= min_px}
        if not known:
            return None
        self._img = {i: d['corners'] for i, d in known.items()}
        ids = sorted(known)
        cands = []
        max_reproj = self.cfg.get('max_reproj_px', 4.0)
        if len(ids) >= 2:
            obj = np.vstack([self.world_pts[i] for i in ids])
            img = np.vstack([self._img[i] for i in ids])
            ok, rv, tv = cv2.solvePnP(obj, img, self.K, self.dist, flags=cv2.SOLVEPNP_SQPNP)
            if ok:
                rv, tv = cv2.solvePnPRefineLM(obj, img, self.K, self.dist, rv, tv)
                R_cw, _ = cv2.Rodrigues(rv)
                c = self._candidate(R_cw.T, (-R_cw.T @ tv).reshape(3), ids)
                if c and self._plausible(c) and c['reproj_px'] <= max_reproj:
                    cands.append(c)
        if not cands:                                   # single-tag solutions (also the fallback)
            for i in ids:
                n, rvs, tvs = cv2.solvePnPGeneric(
                    self.marker_pts.astype(np.float32), self._img[i].astype(np.float32),
                    self.K, self.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)[:3]
                for rv, tv in zip(rvs, tvs):
                    R_ct, _ = cv2.Rodrigues(rv)
                    R_tc = R_ct.T
                    t_tc = -R_tc @ tv.reshape(3)
                    R_wc = self.tag_R[i] @ R_tc
                    t_wc = self.tag_R[i] @ t_tc + self.tag_t[i]
                    c = self._candidate(R_wc, t_wc, [i])
                    if c and self._plausible(c):
                        cands.append(c)
        if not cands:
            return None
        cands.sort(key=lambda c: c['reproj_px'])
        best = cands[0]
        if hint is not None and len(cands) > 1 and cands[1]['reproj_px'] < 1.5 * best['reproj_px'] + 0.3:
            best = min(cands[:2], key=lambda c: math.hypot(c['x'] - hint[0], c['y'] - hint[1]))
        if best['reproj_px'] > max_reproj:
            return None
        best['n_tags'] = len(best['ids'])
        best['valid_ids'] = sorted({tid for c in cands if c['reproj_px'] <= max_reproj for tid in c['ids']})
        best['nearest_tag_m'] = min(float(np.linalg.norm(best['t_wc'] - self.tag_t[i])) for i in best['ids'])
        return best


# ----------------------------------------------------------------------------- tracker
class Tracker:
    """Light gating + smoothing. Reports LOST when tags have not been seen recently."""

    def __init__(self, alpha=0.5, lost_after=0.7):
        self.alpha, self.lost_after = alpha, lost_after
        self.pose = None            # (x, y, yaw)
        self.last_fix_t = None
        self.rejects = 0
        self.last_fix = None
        self.trail = []

    def update(self, fix, now):
        if fix is not None:
            raw = (fix['x'], fix['y'], fix['yaw'])
            if self.pose is None or (now - self.last_fix_t) > 1.5:
                self.pose, self.rejects = raw, 0
            else:
                jump = math.hypot(raw[0] - self.pose[0], raw[1] - self.pose[1])
                turn = abs(wrap(raw[2] - self.pose[2]))
                if (jump > 0.8 or turn > math.radians(50)) and self.rejects < 5:
                    self.rejects += 1
                    return
                self.rejects = 0
                a = self.alpha
                self.pose = (self.pose[0] + a * (raw[0] - self.pose[0]),
                             self.pose[1] + a * (raw[1] - self.pose[1]),
                             wrap(self.pose[2] + a * wrap(raw[2] - self.pose[2])))
            self.last_fix_t, self.last_fix = now, fix
            if not self.trail or math.hypot(self.pose[0] - self.trail[-1][0], self.pose[1] - self.trail[-1][1]) > 0.03:
                self.trail.append(self.pose[:2])
                del self.trail[:-600]

    def age(self, now):
        return None if self.last_fix_t is None else now - self.last_fix_t

    def locked(self, now):
        a = self.age(now)
        return a is not None and a <= self.lost_after

    def status(self, now):
        a = self.age(now)
        if a is None:
            return 'NO FIX YET'
        return 'LOCKED' if a <= self.lost_after else f'LOST ({a:.1f}s)'


# ----------------------------------------------------------------------------- planner
class Planner:
    """5 cm grid A* around virtual rocks/craters, inflated by the robot's circumscribed radius."""

    def __init__(self, cfg, res=0.05):
        self.cfg, self.res = cfg, res
        self.L, self.W = cfg['arena']['length_m'], cfg['arena']['width_m']
        self.nx, self.ny = int(math.ceil(self.L / res)), int(math.ceil(self.W / res))
        r = cfg['robot']
        self.radius = math.hypot(r['length_m'], r['width_m']) / 2 + r['margin_m']
        self.obstacles = []          # (kind, x, y, radius) internal frame
        self.version = 0
        self._rebuild()

    def add(self, kind, x, y):
        self.obstacles.append((kind, x, y, 0.20 if kind == 'rock' else 0.25))
        self.version += 1
        self._rebuild()

    def remove_nearest(self, x, y, max_dist=0.5):
        """Remove the virtual obstacle nearest to (x, y) within max_dist metres."""
        if not self.obstacles:
            return None
        idx, obs = min(enumerate(self.obstacles), key=lambda item: math.hypot(item[1][1] - x, item[1][2] - y))
        if math.hypot(obs[1] - x, obs[2] - y) > max(max_dist, obs[3] + 0.15):
            return None
        removed = self.obstacles.pop(idx)
        self.version += 1
        self._rebuild()
        return removed

    def clear(self):
        self.obstacles.clear()
        self.version += 1
        self._rebuild()

    def is_blocked_point(self, x, y):
        cx, cy = self.cell(x, y)
        if not (0 <= cx < self.nx and 0 <= cy < self.ny):
            return True
        return bool(self.blocked[cy, cx])

    def is_path_clear(self, pts, from_pos=None):
        """Return True if all waypoint segments in pts remain free of obstacles."""
        if not pts:
            return True
        seq = list(pts)
        if from_pos is not None and not self.is_blocked_point(*from_pos):
            seq = [from_pos] + seq
        for a, b in zip(seq, seq[1:]):
            ca, cb = self.cell(*a), self.cell(*b)
            if not (0 <= ca[0] < self.nx and 0 <= ca[1] < self.ny and 0 <= cb[0] < self.nx and 0 <= cb[1] < self.ny):
                return False
            if not self._line_free(ca, cb):
                return False
        return True

    def cell(self, x, y):
        return int(x / self.res), int(y / self.res)

    def world(self, c):
        return (c[0] + 0.5) * self.res, (c[1] + 0.5) * self.res

    def _rebuild(self):
        raw = np.zeros((self.ny, self.nx), np.uint8)
        for _, x, y, r in self.obstacles:
            cx, cy = self.cell(x, y)
            cv2.circle(raw, (cx, cy), max(1, int(round(r / self.res))), 1, -1)
        k = int(math.ceil(self.radius / self.res))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))
        blocked = cv2.dilate(raw, kernel).astype(bool)
        blocked[:k, :] = True
        blocked[-k:, :] = True
        blocked[:, :k] = True
        blocked[:, -k:] = True        # virtual fence: stay a robot radius inside the arena
        self.blocked = blocked

    def _nearest_free(self, c, limit=0.9):
        if 0 <= c[0] < self.nx and 0 <= c[1] < self.ny and not self.blocked[c[1], c[0]]:
            return c
        seen, q = {c}, [c]
        for cur in q:
            if math.hypot(cur[0] - c[0], cur[1] - c[1]) * self.res > limit:
                continue
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                n = (cur[0] + dx, cur[1] + dy)
                if n in seen or not (0 <= n[0] < self.nx and 0 <= n[1] < self.ny):
                    continue
                seen.add(n)
                if not self.blocked[n[1], n[0]]:
                    return n
                q.append(n)
        return None

    def _line_free(self, a, b):
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1]))) + 1
        xs = np.linspace(a[0], b[0], n * 2).round().astype(int)
        ys = np.linspace(a[1], b[1], n * 2).round().astype(int)
        return not self.blocked[ys, xs].any()

    def plan(self, start_xy, goal_xy):
        s = self._nearest_free(self.cell(*start_xy))
        g = self._nearest_free(self.cell(*goal_xy))
        if s is None or g is None:
            return None
        h = lambda c: (lambda dx, dy: (dx + dy) + (math.sqrt(2) - 2) * min(dx, dy))(abs(c[0] - g[0]), abs(c[1] - g[1]))
        openq, came, best = [(h(s), 0.0, s)], {}, {s: 0.0}
        while openq:
            _, gc, cur = heapq.heappop(openq)
            if cur == g:
                break
            if gc > best.get(cur, 1e18):
                continue
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                n = (cur[0] + dx, cur[1] + dy)
                if not (0 <= n[0] < self.nx and 0 <= n[1] < self.ny) or self.blocked[n[1], n[0]]:
                    continue
                if dx and dy and (self.blocked[cur[1], n[0]] or self.blocked[n[1], cur[0]]):
                    continue
                ng = gc + (math.sqrt(2) if dx and dy else 1.0)
                if ng < best.get(n, 1e18):
                    best[n], came[n] = ng, cur
                    heapq.heappush(openq, (ng + h(n), ng, n))
        else:
            return None
        path = [g]
        while path[-1] != s:
            path.append(came[path[-1]])
        path.reverse()
        out, i = [path[0]], 0                           # line-of-sight shortcut
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self._line_free(path[i], path[j]):
                j -= 1
            out.append(path[j])
            i = j
        pts = [self.world(c) for c in out]
        pts[-1] = (goal_xy if self._nearest_free(self.cell(*goal_xy)) == self.cell(*goal_xy) else pts[-1])
        return pts


# ----------------------------------------------------------------------------- mission guidance
class Mission:
    """Simulated dig/dump cycle: tells you where to go next. It does NOT drive anything."""

    def __init__(self, cfg, planner):
        self.cfg, self.planner = cfg, planner
        self.targets = build_mission_targets(cfg)
        self.reset()

    def reset(self):
        self.i, self.state, self.work_t0, self.path, self.plan_ver, self.plan_t = 0, 'GO', None, [], -1, 0.0
        self.paused = False

    def skip(self):
        self.i = min(self.i + 1, len(self.targets))
        self.state, self.path = 'GO', []

    def current(self):
        return self.targets[self.i] if self.i < len(self.targets) else None

    def update(self, pose, locked, now):
        t = self.current()
        info = {'target': t, 'path': self.path, 'lines': [], 'dist': None, 'err_deg': None}
        if t is None:
            info['lines'] = ['MISSION COMPLETE (simulated)']
            return info
        if self.paused:
            info['lines'] = ['GUIDANCE PAUSED (press p)']
            return info
        if pose is None or not locked:
            info['lines'] = ['STOP - no fresh tag fix.', 'Point the camera at the tags.']
            return info
        tol, ytol = self.cfg.get('goal_tol_m', 0.2), math.radians(self.cfg.get('yaw_tol_deg', 15.0))
        d = math.hypot(t['pos'][0] - pose[0], t['pos'][1] - pose[1])
        info['dist'] = d
        if self.state == 'GO' and d < tol:
            self.state = 'ALIGN'
        if self.state == 'ALIGN' and d > 1.6 * tol:
            self.state = 'GO'
        if self.state == 'GO':
            if (not self.path or self.plan_ver != self.planner.version or now - self.plan_t > 0.5):
                self.path = self.planner.plan(pose[:2], t['pos']) or []
                self.plan_ver, self.plan_t = self.planner.version, now
            info['path'] = self.path
            if not self.path:
                info['lines'] = ['NO PATH - blocked by obstacles/fence.', 'Press c to clear obstacles.']
                return info
            look = next((p for p in self.path if math.hypot(p[0] - pose[0], p[1] - pose[1]) > 0.5), self.path[-1])
            err = wrap(math.atan2(look[1] - pose[1], look[0] - pose[0]) - pose[2])
            info['err_deg'] = math.degrees(err)
            side = 'LEFT' if err > 0 else 'RIGHT'
            if abs(err) > math.radians(30):
                info['lines'] = [f'TURN {side} {abs(math.degrees(err)):.0f} deg (in place)', f'then drive {d:.2f} m']
            else:
                info['lines'] = [f'DRIVE FORWARD, {d:.2f} m to go', f'steer {side} {abs(math.degrees(err)):.0f} deg']
        elif self.state == 'ALIGN':
            err = wrap(t['yaw'] - pose[2])
            info['err_deg'] = math.degrees(err)
            if abs(err) <= ytol:
                self.state, self.work_t0 = 'WORK', now
            else:
                info['lines'] = [f"ALIGN: turn {'LEFT' if err > 0 else 'RIGHT'} {abs(math.degrees(err)):.0f} deg",
                                 f"to face {'east' if t['kind'] == 'dig' else 'west'}"]
        if self.state == 'WORK':
            left = 2.0 - (now - self.work_t0)
            info['lines'] = [f"ARRIVED - simulated {t['kind'].upper()}", f'{max(left, 0):.1f} s']
            if left <= 0:
                self.i += 1
                self.state, self.path = 'GO', []
        return info


# ----------------------------------------------------------------------------- map renderer
class MapView:
    PANEL_W = 380

    def __init__(self, cfg, K=None, img_w=None):
        self.cfg = cfg
        self.L, self.W = cfg['arena']['length_m'], cfg['arena']['width_m']
        self.margin = 36
        self.scale = min(900.0 / self.L, 600.0 / self.W)
        self.map_w = int(self.L * self.scale) + 2 * self.margin
        self.map_h = int(self.W * self.scale) + 2 * self.margin
        self.H = max(self.map_h, 620)
        self.hfov = 2 * math.atan(img_w / (2 * K[0, 0])) if K is not None and img_w else math.radians(65)

    def px(self, x, y):
        return int(round(self.margin + x * self.scale)), int(round(self.margin + (self.W - y) * self.scale))

    def inv(self, px, py):
        return (px - self.margin) / self.scale, self.W - (py - self.margin) / self.scale

    def _rect_rb(self, img, rect, color):
        x0, y0, x1, y1 = rect
        p0, p1 = self.px(x0, self.W - y0), self.px(x1, self.W - y1)
        cv2.rectangle(img, p0, p1, color, -1)

    def render(self, ctx):
        cfg, W = self.cfg, self.W
        img = np.full((self.H, self.map_w + self.PANEL_W, 3), 255, np.uint8)
        self._rect_rb(img, [0, 0, self.L, self.W], (248, 248, 248))
        self._rect_rb(img, cfg['zones']['start'], (205, 235, 205))
        self._rect_rb(img, cfg['zones']['construction'], (225, 205, 190))
        self._rect_rb(img, cfg['zones']['excavation'], (230, 205, 240))
        step = 1.0 if self.L > 6 else 0.5
        v = 0.0
        while v <= self.L + 1e-6:
            p = self.px(v, 0)
            cv2.line(img, (p[0], self.margin), (p[0], self.margin + int(self.W * self.scale)), (225, 225, 225), 1)
            cv2.putText(img, f'{v:g}', (p[0] - 8, self.margin - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (110, 110, 110), 1)
            v += step
        v = 0.0
        while v <= self.W + 1e-6:
            p = self.px(0, W - v)
            cv2.line(img, (self.margin, p[1]), (self.margin + int(self.L * self.scale), p[1]), (225, 225, 225), 1)
            cv2.putText(img, f'{v:g}', (4, p[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (110, 110, 110), 1)
            v += step
        cv2.rectangle(img, self.px(0, self.W), self.px(self.L, 0), (60, 60, 60), 2)
        # berm and dig cells
        bx, by = to_internal(*cfg['berm']['center'], W)
        c = self.px(bx, by)
        cv2.ellipse(img, c, (int(cfg['berm']['length_m'] / 2 * self.scale), int(cfg['berm']['width_m'] / 2 * self.scale)),
                    0, 0, 360, (60, 160, 60), 2)
        cv2.putText(img, 'berm', (c[0] - 16, c[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (40, 120, 40), 1)
        for dx, dy in cfg['dig_cells']:
            cv2.circle(img, self.px(*to_internal(dx, dy, W)), 5, (150, 60, 170), 1)
        # tags
        for t in cfg['tags']:
            x, y = to_internal(t['X'], t['Y'], W)
            n = FACING[t['facing']]
            a = self.px(x - 0.12 * n[1], y + 0.12 * n[0])
            b = self.px(x + 0.12 * n[1], y - 0.12 * n[0])
            seen = t['id'] in ctx.get('seen', ())
            cv2.line(img, a, b, (0, 170, 0) if seen else (30, 30, 30), 5)
            tip = self.px(x + 0.25 * n[0], y + 0.25 * n[1])
            cv2.line(img, self.px(x, y), tip, (150, 150, 150), 1)
            cv2.putText(img, str(t['id']), (tip[0] + 3, tip[1] + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (0, 130, 0) if seen else (30, 30, 30), 1)
        # obstacles (+ inflated outline)
        pl = ctx['planner']
        for kind, x, y, r in pl.obstacles:
            col = (200, 120, 30) if kind == 'rock' else (40, 110, 230)
            cv2.circle(img, self.px(x, y), int(r * self.scale), col, -1)
            cv2.circle(img, self.px(x, y), int((r + pl.radius) * self.scale), col, 1)
        # targets and path
        tgt = ctx['info'].get('target')
        for t in self.targets_to_draw(ctx):
            cv2.drawMarker(img, self.px(*t['pos']), (150, 60, 170), cv2.MARKER_TILTED_CROSS, 12, 1)
        if tgt:
            p = self.px(*tgt['pos'])
            cv2.circle(img, p, 9, (170, 40, 190), 2)
            cv2.putText(img, tgt['name'], (p[0] + 10, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (170, 40, 190), 1)
            cv2.line(img, p, self.px(*tgt['work']), (170, 40, 190), 1)
        path = ctx['info'].get('path') or []
        pose = ctx['pose']
        if path and pose:
            pts = [self.px(*pose[:2])] + [self.px(*q) for q in path]
            cv2.polylines(img, [np.array(pts, np.int32)], False, (200, 90, 20), 2)
        # trail
        tr = ctx['trail']
        if len(tr) > 1:
            cv2.polylines(img, [np.array([self.px(*q) for q in tr], np.int32)], False, (170, 170, 170), 1)
        # camera view cone and lines to seen tags
        if pose:
            live = ctx['locked']
            heading = pose[2] + math.radians(cfg['camera_mount']['yaw_deg'])
            ov = img.copy()
            cone = [self.px(*pose[:2])]
            for a in np.linspace(-self.hfov / 2, self.hfov / 2, 12):
                cone.append(self.px(pose[0] + 3.0 * math.cos(heading + a), pose[1] + 3.0 * math.sin(heading + a)))
            cv2.fillPoly(ov, [np.array(cone, np.int32)], (255, 220, 150) if live else (210, 210, 210))
            img = cv2.addWeighted(ov, 0.35, img, 0.65, 0)
            for t in cfg['tags']:
                if t['id'] in ctx.get('seen', ()) and live:
                    cv2.line(img, self.px(*pose[:2]), self.px(*to_internal(t['X'], t['Y'], W)), (0, 170, 0), 1)
            # robot
            r = cfg['robot']
            c, s = math.cos(pose[2]), math.sin(pose[2])
            corners = []
            for lx, ly in ((r['length_m'] / 2, r['width_m'] / 2), (r['length_m'] / 2, -r['width_m'] / 2),
                           (-r['length_m'] / 2, -r['width_m'] / 2), (-r['length_m'] / 2, r['width_m'] / 2)):
                corners.append(self.px(pose[0] + c * lx - s * ly, pose[1] + s * lx + c * ly))
            col = (30, 120, 220) if live else (150, 150, 150)
            cv2.polylines(img, [np.array(corners, np.int32)], True, col, 2)
            cv2.arrowedLine(img, self.px(*pose[:2]),
                            self.px(pose[0] + 0.7 * r['length_m'] * c, pose[1] + 0.7 * r['length_m'] * s),
                            col, 2, tipLength=0.4)
            if not live:
                cv2.putText(img, 'last known', (self.px(*pose[:2])[0] + 8, self.px(*pose[:2])[1] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (110, 110, 110), 1)
        self._panel(img, ctx)
        return img

    def targets_to_draw(self, ctx):
        return ctx['mission_targets']

    def _panel(self, img, ctx):
        x0, y = self.map_w + 12, 26
        cv2.line(img, (self.map_w, 0), (self.map_w, self.H), (200, 200, 200), 1)

        def put(text, color=(30, 30, 30), scale=0.52, dy=22):
            nonlocal y
            cv2.putText(img, text, (x0, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)
            y += dy
        st = ctx['status']
        put(st, (0, 140, 0) if st == 'LOCKED' else (0, 0, 200), 0.8, 32)
        pose, W = ctx['pose'], self.W
        if pose:
            X, Y = to_rulebook(pose[0], pose[1], W)
            put(f'X {X:6.2f} m   Y {Y:6.2f} m   (rulebook)')
            put(f'x {pose[0]:6.2f}     y {pose[1]:6.2f}     (internal)', (110, 110, 110), 0.45, 20)
            yaw = math.degrees(pose[2])
            put(f'heading {yaw % 360:5.1f} deg CCW   ({(-yaw) % 360:5.1f} deg clockwise as drawn)', scale=0.45)
            put('zone: ' + zone_of(X, Y, self.cfg), (120, 40, 120), 0.55, 26)
        else:
            put('no pose yet', dy=26)
        fx = ctx.get('fix')
        if fx:
            put(f"tags {fx['ids']}  reproj {fx['reproj_px']:.2f} px", scale=0.45, dy=20)
            far = fx['nearest_tag_m'] > self.cfg.get('trusted_range_m', 5.0)
            put(f"nearest tag {fx['nearest_tag_m']:.2f} m" + ('  FAR: low accuracy' if far else ''),
                (0, 110, 230) if far else (30, 30, 30), 0.45, 24)
        put(f"fps {ctx.get('fps', 0):.0f}   proc {ctx.get('proc_ms', 0):.0f} ms", (90, 90, 90), 0.45, 26)
        if ctx.get('uncalibrated'):
            put('UNCALIBRATED camera (guessed FOV)', (0, 0, 200), 0.45, 24)
        put('GO TO:', (150, 30, 160), 0.55, 24)
        for line in ctx['info']['lines']:
            put(line, (150, 30, 160), 0.6, 26)
        t = ctx['info'].get('target')
        if t and ctx['info'].get('dist') is not None:
            put(f"target {t['name']}  dist {ctx['info']['dist']:.2f} m", scale=0.45, dy=24)
        put(f"obstacles: {len(ctx['planner'].obstacles)}", (90, 90, 90), 0.45, 28)
        for line in ('left click: ROCK (blue)   right click: CRATER (orange)', 'c clear   n next target   r restart',
                     'p pause guidance   s save map PNG   q quit'):
            put(line, (110, 110, 110), 0.42, 19)


# ----------------------------------------------------------------------------- camera I/O
class Grabber(threading.Thread):
    """Reads the camera continuously and keeps only the newest frame (no queue, no lag build-up)."""

    def __init__(self, cap):
        super().__init__(daemon=True)
        self.cap, self.frame, self.ts, self.n, self.alive = cap, None, 0.0, 0, True
        self.lock = threading.Lock()

    def run(self):
        while self.alive:
            ok, f = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            with self.lock:
                self.frame, self.ts, self.n = f, time.monotonic(), self.n + 1

    def latest(self):
        with self.lock:
            return self.frame, self.ts, self.n


class FileSource:
    """Plays a video file / image sequence frame by frame (for testing without a camera)."""

    def __init__(self, cap):
        self.cap, self.n, self.ended, self.fps = cap, 0, False, (cap.get(cv2.CAP_PROP_FPS) or 30.0)

    def start(self):
        pass

    def latest(self):
        ok, f = self.cap.read()
        if not ok:
            self.ended = True
            return None, 0.0, self.n
        self.n += 1
        return f, self.n / self.fps, self.n

    @property
    def alive(self):
        return True

    @alive.setter
    def alive(self, v):
        pass


def open_camera(args):
    src = int(args.source) if str(args.source).isdigit() else args.source
    backend = args.backend
    if backend == 'auto':
        backend = 'dshow' if sys.platform.startswith('win') else ('v4l2' if sys.platform.startswith('linux') else 'any')
    api = {'dshow': cv2.CAP_DSHOW, 'v4l2': cv2.CAP_V4L2, 'msmf': cv2.CAP_MSMF, 'any': cv2.CAP_ANY}[backend]
    cap = cv2.VideoCapture(src, api) if isinstance(src, int) else cv2.VideoCapture(src)
    if not cap.isOpened():
        raise SystemExit(
            f'Cannot open camera {args.source}. Try --source 1, --backend msmf / any, '
            f'or run without a webcam using: python localize_tags.py test'
        )
    if isinstance(src, int):
        if args.fourcc:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*args.fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
        cap.set(cv2.CAP_PROP_FPS, args.fps)
        if args.autofocus == 'off':
            cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
        if args.exposure is not None:
            cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25 if backend == 'dshow' else 1)
            cap.set(cv2.CAP_PROP_EXPOSURE, args.exposure)
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    print(f'camera opened: {w}x{h} @ {cap.get(cv2.CAP_PROP_FPS):.0f} fps (backend {backend})')
    return cap, w, h


def load_intrinsics(w, h, hfov_deg):
    if Path(CAM_FILE).exists():
        cam = load_json(CAM_FILE)
        if (cam['width'], cam['height']) != (w, h):
            raise SystemExit(f"{CAM_FILE} was calibrated at {cam['width']}x{cam['height']} but the camera is "
                             f'running {w}x{h}. Recalibrate at this size, or pass the same --width/--height.')
        print(f"using {CAM_FILE} (calibration RMS {cam['rms']:.2f} px)")
        return np.array(cam['K'], np.float64), np.array(cam['dist'], np.float64), False
    f = (w / 2) / math.tan(math.radians(hfov_deg) / 2)
    print(f'WARNING: no {CAM_FILE}; guessing a {hfov_deg:g} deg horizontal FOV. Run "calibrate" for real accuracy.')
    return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]]), np.zeros(5), True


# ----------------------------------------------------------------------------- commands
def cmd_init(args):
    if Path(CFG_FILE).exists() and not args.force:
        raise SystemExit(f'{CFG_FILE} exists. Use --force to overwrite.')
    cfg = json.loads(json.dumps(PRESETS[args.preset]))
    if args.tag_size:
        cfg['tag_size_m'] = args.tag_size
    save_json(CFG_FILE, cfg)
    print(f'wrote {CFG_FILE} ({args.preset} preset). Edit it: tag positions, tag size, camera mount, zones.')


def cmd_make_tags(args):
    cfg = load_config()
    out = Path(args.out)
    out.mkdir(exist_ok=True)
    dic = get_dictionary(cfg['tag_family'])
    for t in cfg['tags']:
        m = cv2.aruco.generateImageMarker(dic, t['id'], 600)
        img = cv2.copyMakeBorder(m, 150, 150, 150, 150, cv2.BORDER_CONSTANT, value=255)
        cv2.putText(img, f"id {t['id']}  black square = {cfg['tag_size_m'] * 100:.1f} cm", (150, 70),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, 0, 2)
        cv2.imwrite(str(out / f"tag_{cfg['tag_family']}_{t['id']}.png"), img)
    print(f"wrote {len(cfg['tags'])} PNGs to {out}/. Print each so the BLACK square's outer edge is exactly "
          f"{cfg['tag_size_m'] * 100:.1f} cm (print at 100 percent / actual size, matte paper, flat on a rigid board). "
          'Then MEASURE the printed square with a ruler and put that number in tag_size_m.')


def find_board(gray, cols, rows):
    try:
        found, corners = cv2.findChessboardCornersSB(gray, (cols, rows), cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    except cv2.error:
        found, corners = cv2.findChessboardCorners(gray, (cols, rows))
        if found:
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                       (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
    return bool(found), corners


def cmd_calibrate(args):
    cols, rows = (int(v) for v in args.board.lower().split('x'))
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * args.square
    cap, w, h = open_camera(args)
    grab = Grabber(cap) if str(args.source).isdigit() else FileSource(cap)
    grab.start()
    gui = not args.no_gui
    objs, imgs, last_t, last_c = [], [], -1e9, None
    print(f'Show a {cols}x{rows}-inner-corner chessboard (square {args.square * 100:.1f} cm), flat and rigid, '
          'at many angles/distances covering the whole image. Auto-captures; k = finish, q = quit.')
    seen_n = -1
    while True:
        frame, ts, n = grab.latest()
        if getattr(grab, 'ended', False):
            break
        if frame is None or n == seen_n:
            time.sleep(0.005)
            continue
        seen_n = n
        found, corners = find_board(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), cols, rows)
        if found:
            moved = last_c is None or np.mean(np.linalg.norm(corners.reshape(-1, 2) - last_c, axis=1)) > 40
            if moved and ts - last_t > args.min_gap:
                objs.append(objp)
                imgs.append(corners)
                last_c, last_t = corners.reshape(-1, 2).copy(), ts
                print(f'captured {len(imgs)}')
        if gui:
            vis = frame.copy()
            if found:
                cv2.drawChessboardCorners(vis, (cols, rows), corners, found)
            cv2.putText(vis, f'captured {len(imgs)} / {args.frames}   (k = finish)', (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0) if found else (0, 0, 255), 2)
            cv2.imshow('calibrate', vis)
            k = cv2.waitKey(1) & 0xFF
            if k == ord('q'):
                grab.alive = False
                return
            if k == ord('k'):
                break
        if len(imgs) >= args.frames:
            break
    grab.alive = False
    if gui:
        cv2.destroyAllWindows()
    if len(imgs) < 8:
        raise SystemExit(f'Need at least 8 good captures, got {len(imgs)}.')
    rms, K, dist, _, _ = cv2.calibrateCamera(objs, imgs, (w, h), None, None)
    save_json(CAM_FILE, {'width': w, 'height': h, 'K': K.tolist(), 'dist': dist.reshape(-1).tolist(),
                         'rms': float(rms), 'board': args.board, 'square_m': args.square, 'frames': len(imgs)})
    hfov = math.degrees(2 * math.atan(w / (2 * K[0, 0])))
    print(f'saved {CAM_FILE}: RMS {rms:.2f} px, horizontal FOV about {hfov:.0f} deg, {len(imgs)} views')
    if rms > 1.0:
        print('WARNING: RMS above 1 px. Recapture with a flatter board, more angles, sharper focus.')


def _window_closed(name):
    """Return True if an OpenCV window has been closed (safe across Qt/OpenCV 5.x)."""
    try:
        return cv2.getWindowProperty(name, cv2.WND_PROP_VISIBLE) < 1
    except cv2.error:
        return True


def _draw_camera_overlay(frame, dets, loc, sim, status_txt, fps):
    """Draw detected AprilTag boxes, IDs, and cumulative detection status onto camera frame."""
    vis = frame.copy()
    for i, d in dets.items():
        pts = d['corners'].astype(np.int32)
        known = i in loc.tag_R
        col = (0, 220, 0) if known else (0, 0, 235)
        cv2.polylines(vis, [pts], True, col, 2)
        label = f'ID {i}' if known else f'ID {i}?'
        cv2.putText(vis, label, tuple(pts[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.75, col, 2, cv2.LINE_AA)

    h, w = vis.shape[:2]
    cv2.rectangle(vis, (0, 0), (w, 42), (24, 28, 36), -1)
    tags_txt = f'Tags: {len(sim.detected_tags_ever)}/{len(sim.configured_tag_ids)} {sorted(sim.detected_tags_ever)}'
    hud = f'{status_txt} | {tags_txt} | Sim: {sim.stage_label()} | {fps:.0f} fps'
    cv2.putText(vis, hud, (10, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (235, 240, 245), 1, cv2.LINE_AA)
    return vis


def cmd_test(args):
    """Run the full autonomous rover simulation in test mode without a webcam."""
    cfg = load_config()
    planner = Planner(cfg)
    auto_start = not getattr(args, 'no_auto_start', False)
    speed = getattr(args, 'speed', 1.0)
    sim = RoverSimulator(cfg, planner, test_mode=True, auto_start=auto_start, speed_scale=speed)
    gui = not getattr(args, 'no_gui', False)

    print(f'[TEST] Starting webcam-free simulation ({cfg["arena"]["length_m"]}x{cfg["arena"]["width_m"]} m, '
          f'{len(sim.targets)} mission steps, speed {sim.speed_scale:.2f}x)')

    if not gui:
        dt = 0.05
        max_steps = int(600.0 / dt)
        for _ in range(max_steps):
            sim.step(dt)
            if sim.state == 'MISSION_COMPLETE':
                break
        print(f'[TEST] Finished: state={sim.state}, distance={sim.distance_travelled:.2f} m')
        return

    try:
        sim_win = PygameSimWindow(cfg, planner, sim)
    except RuntimeError as exc:
        raise SystemExit(str(exc)) from exc

    last_t = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            dt = min(0.05, max(0.0, now - last_t))
            last_t = now
            if not sim_win.handle_events():
                break
            sim.step(dt)
            sim_win.render(now)
            time.sleep(0.015)
    finally:
        sim_win.close()


def cmd_demo(args):
    """Render a virtual camera and close the loop through AprilTag localization."""
    cfg = load_config()
    planner = Planner(cfg)
    obstacle_rng = random.Random(args.seed if args.seed is not None else time.time_ns())
    camera_rng = np.random.default_rng(args.seed)
    # Competition obstacles are placed randomly. Keep the clear start zone free.
    placed = []
    for kind in ('rock', 'crater') * 3:
        for _ in range(100):
            X = obstacle_rng.uniform(2.35, 7.15)
            Y = obstacle_rng.uniform(0.35, 4.65)
            x, y = to_internal(X, Y, cfg['arena']['width_m'])
            if all(math.dist((x, y), (ox, oy)) >= 0.9 for ox, oy in placed):
                planner.add(kind, x, y)
                placed.append((x, y))
                break

    sim = RoverSimulator(cfg, planner, test_mode=False, auto_start=True, speed_scale=args.speed)
    width, height = 640, 480
    K, dist, _ = load_intrinsics(width, height, args.hfov)
    loc, track = Localizer(cfg, K, dist), Tracker()
    try:
        sim_win = PygameSimWindow(cfg, planner, sim)
    except RuntimeError as exc:
        raise SystemExit(str(exc)) from exc

    print('[DEMO] Synthetic image -> AprilTag detector -> pose tracker -> rover mission simulator.')
    print('[DEMO] This is a software simulation; it does not connect to ESP32 controllers or a physical camera.')
    last_t = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            dt = min(0.05, max(0.0, now - last_t))
            last_t = now
            if not sim_win.handle_events():
                break

            if sim.state == 'WAITING_TAGS':
                sim.yaw = wrap(sim.yaw + sim.angular_speed * sim.speed_scale * dt)

            R_wc, t_wc = camera_pose_for_robot(sim.x, sim.y, sim.yaw, cfg['camera_mount'])
            frame = render_scene(loc, K, (width, height), R_wc, t_wc, camera_rng)
            dets = loc.detect(frame)
            fix = loc.solve(dets, track.pose[:2] if track.pose and track.locked(now) else None)
            track.update(fix, now)
            locked = track.locked(now)
            detected_ids = fix.get('valid_ids', fix['ids']) if fix else ()
            sim.update_localization(detected_ids, locked, cam_pose=track.pose,
                                    fix=track.last_fix if locked else None)
            sim.step(dt)

            camera_view = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
            vis = _draw_camera_overlay(camera_view, dets, loc, sim, track.status(now), 1.0 / max(dt, 1e-3))
            cv2.putText(vis, 'SYNTHETIC CAMERA - SIMULATION ONLY', (10, height - 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.48, (40, 235, 255), 1, cv2.LINE_AA)
            cv2.imshow('CAT Rover - simulated camera', vis)
            sim_win.render(now)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if _window_closed('CAT Rover - simulated camera'):
                break
            time.sleep(0.005)
    finally:
        sim_win.close()
        cv2.destroyAllWindows()


def cmd_live(args):
    if getattr(args, 'test', False):
        cmd_test(args)
        return

    cfg = load_config()
    cap, w, h = open_camera(args)
    K, dist, uncal = load_intrinsics(w, h, args.hfov)
    loc, track, planner = Localizer(cfg, K, dist), Tracker(), Planner(cfg)
    sim = RoverSimulator(cfg, planner, test_mode=False, auto_start=args.auto_start, speed_scale=args.speed)
    view = MapView(cfg, K, w)
    grab = Grabber(cap) if str(args.source).isdigit() else FileSource(cap)
    grab.start()
    gui = not args.no_gui

    sim_win = None
    if gui:
        try:
            sim_win = PygameSimWindow(cfg, planner, sim)
        except RuntimeError as exc:
            grab.alive = False
            raise SystemExit(str(exc)) from exc

    log = open(args.log, 'w', buffering=1) if args.log else None
    if log:
        log.write('t_s,cam_status,cam_X,cam_Y,sim_state,sim_stage,sim_X,sim_Y,sim_hdg_deg,dist_m,tags_ever,target\n')

    seen_n, fps, t_start, last_print, last_save = -1, 0.0, None, -1e9, -1e9
    last_sim_t = time.monotonic()
    last_frame_ts = None
    last_dets = {}
    is_file = isinstance(grab, FileSource)

    print(f'[LIVE] Running. Scan all {len(sim.configured_tag_ids)} configured tags {sim.configured_tag_ids} to unlock Start.')
    try:
        while True:
            now_mono = time.monotonic()
            sim_dt = min(0.05, max(0.0, now_mono - last_sim_t))
            last_sim_t = now_mono

            if sim_win is not None and not sim_win.handle_events():
                break

            frame, ts, n = grab.latest()
            if getattr(grab, 'ended', False):
                print('[LIVE] End of video source.')
                break

            loc_now = ts if (is_file and ts > 0) else now_mono
            if frame is not None and n != seen_n:
                t_start = loc_now if t_start is None else t_start
                dt_cam = (loc_now - last_frame_ts) if last_frame_ts is not None else 0.033
                last_frame_ts, seen_n = loc_now, n
                if dt_cam > 0:
                    fps = 0.9 * fps + 0.1 * (1.0 / dt_cam) if fps > 0 else (1.0 / dt_cam)

                dets = loc.detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
                last_dets = dets
                fix = loc.solve(dets, track.pose[:2] if track.pose and track.locked(loc_now) else None)
                track.update(fix, loc_now)
                locked = track.locked(loc_now)
                detected_ids = fix.get('valid_ids', fix['ids']) if fix else ()
                sim.update_localization(
                    detected_ids,
                    locked,
                    cam_pose=track.pose,
                    fix=track.last_fix if locked else None,
                )

                if gui:
                    vis = _draw_camera_overlay(frame, last_dets, loc, sim, track.status(loc_now), fps)
                    cv2.imshow('Webcam - AprilTag Detection', cv2.resize(vis, (640, max(1, int(640 * h / w)))))
            else:
                locked = track.locked(loc_now)
                sim.update_localization(
                    (),
                    locked,
                    cam_pose=track.pose,
                    fix=track.last_fix if locked else None,
                )

            sim.step(sim_dt)

            if sim_win is not None:
                sim_win.render(now_mono)

            if gui:
                key = cv2.waitKey(1) & 0xFF
                if key == ord('q') or key == 27:
                    break
                if seen_n >= 0 and _window_closed('Webcam - AprilTag Detection'):
                    break
            else:
                if now_mono - last_print > 0.5:
                    last_print = now_mono
                    sX, sY = to_rulebook(sim.x, sim.y, sim.W)
                    print(f'{track.status(loc_now):<12} tags {len(sim.detected_tags_ever)}/{len(sim.configured_tag_ids)} '
                          f'sim={sim.stage_label():<26} X={sX:5.2f} Y={sY:5.2f} dist={sim.distance_travelled:5.2f}m')

            if log and t_start is not None:
                cX, cY = to_rulebook(track.pose[0], track.pose[1], sim.W) if track.pose else (float('nan'), float('nan'))
                sX, sY = to_rulebook(sim.x, sim.y, sim.W)
                tgt = sim.current_target()['name'] if sim.current_target() else 'COMPLETE'
                log.write(f'{loc_now - t_start:.3f},{track.status(loc_now).split()[0]},{cX:.3f},{cY:.3f},'
                          f'{sim.state},{sim.stage_label()},{sX:.3f},{sY:.3f},'
                          f'{math.degrees(sim.yaw) % 360:.1f},{sim.distance_travelled:.3f},'
                          f'{"+".join(map(str, sorted(sim.detected_tags_ever)))},{tgt}\n')

            if args.save_map and now_mono - last_save > 1.0:
                last_save = now_mono
                cur_t = sim.current_target()
                ctx = {
                    'planner': planner,
                    'mission_targets': sim.targets,
                    'pose': (sim.x, sim.y, sim.yaw),
                    'locked': sim.effective_locked(),
                    'status': sim.stage_label(),
                    'trail': sim.trail,
                    'seen': sim.detected_tags_ever,
                    'fix': sim.last_fix,
                    'info': {'target': cur_t, 'path': sim.path[sim.wp_idx:], 'lines': [sim.stage_label()], 'dist': None},
                    'fps': fps,
                    'proc_ms': 0.0,
                    'uncalibrated': uncal,
                }
                cv2.imwrite(args.save_map, view.render(ctx))

            time.sleep(0.01)
    finally:
        grab.alive = False
        if log:
            log.close()
        if sim_win is not None:
            sim_win.close()
        cv2.destroyAllWindows()


# ----------------------------------------------------------------------------- self test
def render_scene(loc, K, size, R_wc, t_wc, rng):
    """Draw the configured tags as an image seen from a known camera pose (no camera needed)."""
    w, h = size
    img = np.full((h, w), 140, np.uint8)
    img = (img + rng.normal(0, 2.0, img.shape)).clip(0, 255).astype(np.uint8)
    R_cw = R_wc.T
    rvec, _ = cv2.Rodrigues(R_cw)
    tvec = (-R_cw @ t_wc).reshape(3, 1)
    dic = get_dictionary(loc.cfg['tag_family'])
    for i, world in loc.world_pts.items():
        cam = (R_cw @ world.T).T + tvec.reshape(3)
        if (cam[:, 2] < 0.2).any():
            continue
        dst, _ = cv2.projectPoints(world, rvec, tvec, K, np.zeros(5))
        dst = dst.reshape(4, 2).astype(np.float32)
        m = cv2.aruco.generateImageMarker(dic, i, 200)
        pad = cv2.copyMakeBorder(m, 50, 50, 50, 50, cv2.BORDER_CONSTANT, value=255)
        src = np.float32([[50, 50], [250, 50], [250, 250], [50, 250]])
        H = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(pad, H, (w, h), flags=cv2.INTER_LINEAR, borderValue=0)
        mask = cv2.warpPerspective(np.full(pad.shape, 255, np.uint8), H, (w, h), flags=cv2.INTER_NEAREST)
        img = np.where(mask > 0, warped, img)
    return cv2.GaussianBlur(img, (3, 3), 0.8)


def camera_pose_for_robot(x, y, yaw, mount):
    heading = yaw + math.radians(mount['yaw_deg'])
    R_wc = camera_rotation(heading, math.radians(mount['pitch_deg']))
    c, s = math.cos(yaw), math.sin(yaw)
    t = np.array([x + c * mount['x_m'] - s * mount['y_m'], y + s * mount['x_m'] + c * mount['y_m'], mount['z_m']])
    return R_wc, t


def cmd_selftest(args):
    rng = np.random.default_rng(3)
    ok_all = True
    size = (1280, 720)
    f = (size[0] / 2) / math.tan(math.radians(70) / 2)
    K = np.array([[f, 0, size[0] / 2], [0, f, size[1] / 2], [0, 0, 1.0]])

    def check(name, cond, detail=''):
        nonlocal ok_all
        ok_all &= bool(cond)
        print(f"  [{'PASS' if cond else 'FAIL'}] {name} {detail}")

    for preset, mount_yaw in (('arena', 180.0), ('arena', 0.0)):
        cfg = json.loads(json.dumps(PRESETS[preset]))
        cfg['camera_mount']['yaw_deg'] = mount_yaw
        cfg['camera_mount']['pitch_deg'] = 5.0
        cfg['camera_mount']['x_m'], cfg['camera_mount']['y_m'] = 0.15, 0.05
        loc = Localizer(cfg, K, np.zeros(5))
        W = cfg['arena']['width_m']
        print(f'\nrendered-image test, camera mount yaw {mount_yaw:g} deg (tags are detected from synthetic pictures)')
        errs, yerrs, fixes, total = [], [], 0, 0
        # robot drives away from the start corner; camera is aimed so it can see the tags
        for k in range(60):
            xi = 1.5 + 0.06 * k
            yi = to_internal(0, 1.0 + 0.01 * k, W)[1]
            yaw = (0.0 if mount_yaw == 180.0 else math.pi) + math.radians(8 * math.sin(k / 6))
            R_wc, t_wc = camera_pose_for_robot(xi, yi, yaw, cfg['camera_mount'])
            if mount_yaw == 0.0:
                xi = 4.5 - 0.05 * k
                R_wc, t_wc = camera_pose_for_robot(xi, yi, yaw, cfg['camera_mount'])
            total += 1
            fix = loc.solve(loc.detect(render_scene(loc, K, size, R_wc, t_wc, rng)))
            if fix is None:
                continue
            fixes += 1
            errs.append(math.hypot(fix['x'] - xi, fix['y'] - yi))
            yerrs.append(abs(math.degrees(wrap(fix['yaw'] - yaw))))
        errs, yerrs = np.array(errs), np.array(yerrs)
        check('fix rate >= 90 percent', fixes / total >= 0.9, f'({fixes}/{total})')
        if fixes:
            check('median position error < 5 cm', np.median(errs) < 0.05, f'(median {np.median(errs) * 100:.1f} cm, '
                  f'p95 {np.percentile(errs, 95) * 100:.1f} cm, max {errs.max() * 100:.1f} cm)')
            check('median heading error < 1.5 deg', np.median(yerrs) < 1.5, f'(median {np.median(yerrs):.2f}, max {yerrs.max():.2f} deg)')

    print('\nzone and frame tests')
    cfg = json.loads(json.dumps(PRESETS['arena']))
    check('start corner is START ZONE', zone_of(1.5, 1.0, cfg) == 'START ZONE')
    check('berm centre is CONSTRUCTION ZONE', zone_of(1.1, 4.2, cfg) == 'CONSTRUCTION ZONE')
    check('x=8 is EXCAVATION ZONE', zone_of(8.0, 2.5, cfg) == 'EXCAVATION ZONE')
    check('x=5 is OBSTACLE ZONE', zone_of(5.0, 2.5, cfg) == 'OBSTACLE ZONE')
    check('rulebook <-> internal round trip', to_rulebook(*to_internal(3.2, 1.4, 5.0), 5.0) == (3.2, 1.4))

    print('\nplanner test (rock in the way, crater near the goal)')
    pl = Planner(cfg)
    start, goal = to_internal(1.5, 1.0, 5.0), to_internal(8.0, 2.0, 5.0)
    straight = pl.plan(start, goal)
    pl.add('rock', *to_internal(4.4, 1.4, 5.0))
    pl.add('crater', *to_internal(6.2, 1.9, 5.0))
    path = pl.plan(start, goal)
    check('path found', path is not None)
    if path:
        fine = [(a[0] + (b[0] - a[0]) * u / 40, a[1] + (b[1] - a[1]) * u / 40) for a, b in zip(path, path[1:]) for u in range(41)]
        clear = min(math.hypot(p[0] - o[1], p[1] - o[2]) - o[3] for p in fine for o in pl.obstacles)
        check('path keeps a robot-radius clear of obstacles', clear >= pl.radius - 0.03, f'(min clearance beyond rock/crater edge {clear:.2f} m, need {pl.radius:.2f})')
        check('path ends at the goal', math.hypot(path[-1][0] - goal[0], path[-1][1] - goal[1]) < 0.1)

    print('\nmission guidance test')
    mis = Mission(cfg, pl)
    info = mis.update((*start, 0.0), True, 0.0)
    check('first target is DIG 1', info['target']['name'] == 'DIG 1')
    check('guidance gives a command', bool(info['lines']))
    info = mis.update(None, False, 0.1)
    check('no fix -> STOP', 'STOP' in info['lines'][0])

    print('\nautonomous rover simulation tests (tag gating, loc-loss pause, replanning, full mission)')
    sim_pl = Planner(cfg)
    sim_cam = RoverSimulator(cfg, sim_pl, test_mode=False)
    check('simulation blocks start before all tags seen', not sim_cam.start() and sim_cam.state == 'WAITING_TAGS')
    sim_cam.update_localization([0, 1], True, cam_pose=(*start, 0.0))
    check('partial tags still wait', not sim_cam.all_tags_detected and not sim_cam.start())
    sim_cam.update_localization([2], True, cam_pose=(*start, 0.0))
    sim_cam.update_localization([3], True, cam_pose=(*start, 0.0))
    check('all configured tags detected cumulatively', sim_cam.all_tags_detected and sim_cam.state == 'READY')
    check('simulation starts after all tags detected', sim_cam.start() and sim_cam.state == 'RUNNING')
    sim_cam.step(0.2)
    sim_cam.update_localization((), False)
    check('localization loss pauses simulation safely', sim_cam.state == 'PAUSED_LOST_LOC')
    pos_paused = (sim_cam.x, sim_cam.y)
    sim_cam.step(0.5)
    check('rover does not move while paused', (sim_cam.x, sim_cam.y) == pos_paused)
    sim_cam.update_localization([0], True, cam_pose=(*start, 0.0))
    check('localization recovery resumes simulation', sim_cam.state == 'RUNNING')

    # Full mission in test mode + dynamic obstacle blocking & removal
    sim_pl2 = Planner(cfg)
    sim_test = RoverSimulator(cfg, sim_pl2, test_mode=True, auto_start=True, speed_scale=2.0)
    check('mission includes all dig cells across all cycles',
          len(sim_test.targets) == cfg['cycles'] * len(cfg['dig_cells']) * 2)
    initial_path = list(sim_test.path)
    mid = initial_path[min(1, len(initial_path) - 1)]
    sim_pl2.add('rock', mid[0], mid[1])
    sim_test.step(0.05)
    check('obstacle on path triggers replanning', sim_test.path != initial_path and bool(sim_test.path))
    check('replanned path is collision-free', sim_pl2.is_path_clear(sim_test.path[sim_test.wp_idx:]))
    removed = sim_pl2.remove_nearest(mid[0], mid[1])
    check('remove_nearest removes virtual obstacle', removed is not None and len(sim_pl2.obstacles) == 0)

    max_step = 0.0
    dt_sim = 0.05
    for _ in range(int(400.0 / dt_sim)):
        px_prev, py_prev = sim_test.x, sim_test.y
        sim_test.step(dt_sim)
        step_d = math.hypot(sim_test.x - px_prev, sim_test.y - py_prev)
        max_step = max(max_step, step_d)
        if sim_test.state == 'MISSION_COMPLETE':
            break
    check('full mission reaches MISSION_COMPLETE', sim_test.state == 'MISSION_COMPLETE',
          f'(dist {sim_test.distance_travelled:.1f} m)')
    check('smooth non-teleporting movement',
          max_step <= sim_test.linear_speed * sim_test.speed_scale * dt_sim + 1e-6,
          f'(max step {max_step:.4f} m)')

    if args.save_map:
        view = MapView(cfg, K, size[0])
        ctx = {'planner': pl, 'mission_targets': mis.targets, 'pose': (*start, 0.0), 'locked': True, 'status': 'LOCKED',
               'trail': [(1.5 + 0.1 * i, start[1]) for i in range(10)], 'seen': {0, 1}, 'fix': {'ids': [0, 1], 'reproj_px': 0.4, 'nearest_tag_m': 1.6},
               'info': mis.update((*start, 0.0), True, 1.0), 'fps': 30, 'proc_ms': 12}
        cv2.imwrite(args.save_map, view.render(ctx))
        print(f'saved {args.save_map}')
    print('\nSELFTEST', 'PASSED' if ok_all else 'FAILED')
    sys.exit(0 if ok_all else 1)


# ----------------------------------------------------------------------------- CLI
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)

    def cam_args(sp):
        sp.add_argument('--source', default='0', help='camera index or a video file (default 0)')
        sp.add_argument('--width', type=int, default=1280)
        sp.add_argument('--height', type=int, default=720)
        sp.add_argument('--fps', type=int, default=30)
        sp.add_argument('--fourcc', default='MJPG', help='MJPG recommended; empty string = driver default')
        sp.add_argument('--backend', default='auto', choices=['auto', 'dshow', 'v4l2', 'msmf', 'any'])
        sp.add_argument('--autofocus', default='off', choices=['off', 'leave'], help='lock focus (recommended)')
        sp.add_argument('--exposure', type=float, default=None,
                        help='manual exposure, driver specific (DirectShow: log2 seconds e.g. -6; V4L2: 100us units e.g. 100)')
    s = sub.add_parser('init', help='write localization.json')
    s.add_argument('--preset', choices=sorted(PRESETS), default='room')
    s.add_argument('--tag-size', type=float, default=None, help='metres')
    s.add_argument('--force', action='store_true')
    s.set_defaults(fn=cmd_init)
    s = sub.add_parser('make-tags', help='write printable tag PNGs')
    s.add_argument('--out', default='tags_png')
    s.set_defaults(fn=cmd_make_tags)
    s = sub.add_parser('calibrate', help='camera calibration with a printed chessboard')
    cam_args(s)
    s.add_argument('--board', default='9x6', help='inner corners, e.g. 9x6')
    s.add_argument('--square', type=float, default=0.025, help='chessboard square size in metres')
    s.add_argument('--frames', type=int, default=25)
    s.add_argument('--min-gap', type=float, default=1.2, help='seconds between automatic captures')
    s.add_argument('--no-gui', action='store_true')
    s.set_defaults(fn=cmd_calibrate)
    s = sub.add_parser('live', help='live webcam localization + Pygame 2D rover simulation')
    cam_args(s)
    s.add_argument('--hfov', type=float, default=65.0, help='guessed horizontal FOV if uncalibrated')
    s.add_argument('--no-gui', action='store_true', help='print status lines instead of windows (e.g. over SSH)')
    s.add_argument('--log', default=None, help='CSV log file')
    s.add_argument('--save-map', default=None, help='also write the map image to this file about once a second')
    s.add_argument('--speed', type=float, default=1.0, help='simulation speed multiplier (0.25 to 4.0)')
    s.add_argument('--auto-start', action='store_true', help='start simulation automatically once all tags are detected')
    s.add_argument('--test', action='store_true', help='run full simulation in test mode without a webcam')
    s.set_defaults(fn=cmd_live)
    s = sub.add_parser('test', help='run full autonomous rover simulation without a webcam')
    s.add_argument('--speed', type=float, default=1.0, help='simulation speed multiplier (0.25 to 4.0)')
    s.add_argument('--no-auto-start', action='store_true', help='wait for Start button instead of starting automatically')
    s.add_argument('--no-gui', action='store_true', help='run headless without Pygame window')
    s.set_defaults(fn=cmd_test)
    s = sub.add_parser('demo', help='synthetic AprilTag camera + localization + moving rover simulation')
    s.add_argument('--speed', type=float, default=1.0, help='simulation speed multiplier (0.25 to 4.0)')
    s.add_argument('--hfov', type=float, default=65.0, help='synthetic camera horizontal field of view')
    s.add_argument('--seed', type=int, default=None, help='repeatable random obstacle layout')
    s.set_defaults(fn=cmd_demo)
    s = sub.add_parser('selftest', help='check maths and autonomous simulation on synthetic data (no camera)')
    s.add_argument('--save-map', default=None)
    s.set_defaults(fn=cmd_selftest)
    args = p.parse_args()
    args.fn(args)


if __name__ == '__main__':
    main()
