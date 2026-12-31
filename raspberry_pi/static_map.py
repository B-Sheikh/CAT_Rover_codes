"""Drift correction against a persistent map of static LiDAR landmarks.

Obstacles never move, so where one was FIRST measured is worth more than where a
drifting rover would place it later. Each landmark keeps that first position and
its uncertainty; every later revolution is matched to it and yields a pose fix.
In the AprilTag mission the first landmarks are placed while the tags are in
view, so the whole map, and every fix taken from it, is anchored to the tags.
"""
import math

import numpy as np


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def to_world(points, pose):
    co, si = math.cos(pose[2]), math.sin(pose[2])
    return np.asarray(points, float) @ np.array([[co, si], [-si, co]]) + np.asarray(pose[:2], float)


class StaticMap:
    CELL = .04            # one landmark per cell, metres
    NOISE = .03           # expected return error, metres
    EFFECTIVE = 25.       # neighbouring returns share errors; cap their combined weight
    SURFACE = .25         # neighbours used to recognise a straight surface
    MAX_SCAN = 220
    MAX_POINTS = 2400     # more would make every match slower than the scans come in
    KEEP_POINTS = 1700    # the best seen of them stay when it is full
    NORMALS_AT_ONCE = 160
    CONFIRM = 3           # revolutions that must agree before a landmark is trusted

    def __init__(self):
        self.count = 0
        self.xy = np.zeros((self.MAX_POINTS, 2))
        self.var = np.zeros((self.MAX_POINTS, 2))      # rover position and yaw variance when placed
        self.point_var = np.zeros(self.MAX_POINTS)
        self.hits = np.zeros(self.MAX_POINTS)
        self.normal = np.zeros((self.MAX_POINTS, 2))   # zero: not part of a straight surface
        self.solid = np.zeros(self.MAX_POINTS, bool)   # several landmarks together: a real object
        self.dirty = np.zeros(self.MAX_POINTS, bool)
        self.cells = {}
        self.pending = {}
        self.revision = 0

    def _thin(self, points):
        points = np.asarray(points, float).reshape(-1, 2)
        step = max(1, math.ceil(len(points) / self.MAX_SCAN))
        return points[::step]

    def _refresh_normals(self, limit=None):
        """With `limit`, only that many landmarks now. True when none are left to do."""
        todo = np.flatnonzero(self.dirty[:self.count])
        rest, todo = (0, todo) if limit is None else (max(0, len(todo) - limit), todo[:limit])
        if not len(todo):
            return True
        xy = self.xy[:self.count]
        for part in np.array_split(todo, math.ceil(len(todo) / 256)):
            offset = xy[None] - xy[part][:, None]
            squared = (offset**2).sum(axis=2)
            near = squared < .15**2
            # Beams spread out with range: a far wall needs a wider look.
            sparse = near.sum(axis=1) < 4
            near[sparse] = squared[sparse] < self.SURFACE**2
            total = near.sum(axis=1)
            mean = (offset * near[..., None]).sum(axis=1) / total[:, None]
            xx = (offset[..., 0]**2 * near).sum(axis=1) / total - mean[:, 0]**2
            yy = (offset[..., 1]**2 * near).sum(axis=1) / total - mean[:, 1]**2
            xy_ = (offset[..., 0] * offset[..., 1] * near).sum(axis=1) / total - mean[:, 0] * mean[:, 1]
            spread = np.hypot((xx - yy) / 2, xy_)
            large, small = (xx + yy) / 2 + spread, (xx + yy) / 2 - spread
            along = np.arctan2(2 * xy_, xx - yy) / 2
            straight = (total >= 4) & (large > .05**2) & (small < np.maximum(.03 * large, .015**2))
            self.solid[part] = ~sparse
            self.normal[part] = np.where(straight[:, None], np.stack((-np.sin(along), np.cos(along)), 1), 0.)
        self.dirty[todo] = False
        return not rest

    def match(self, points, prior, covariance):
        """Return a pose fix, or None when the scan cannot support one.

        `information` describes only directions the landmarks constrain: a single
        wall leaves travel along it to the wheels instead of inventing a fix.
        """
        body = self._thin(points)
        if self.count < 6 or len(body) < 6:
            return None
        self._refresh_normals(self.NORMALS_AT_ONCE)
        prior = np.asarray(prior[:3], float)
        spread = np.asarray(covariance, float)[:3, :3] + np.diag((.03**2, .03**2, .015**2))
        prior_information = np.linalg.inv(spread)
        gate = min(.40, max(.12, 3 * math.sqrt(max(spread[0, 0], spread[1, 1]))))
        landmarks = self.xy[:self.count]
        reach = np.hypot(*(body.T)).max() + .5
        nearby = np.flatnonzero(((landmarks - prior[:2])**2).sum(axis=1) < reach**2)
        if len(nearby) < 6:
            return None
        landmarks = landmarks[nearby]
        square = (landmarks**2).sum(axis=1)
        pose = prior.copy()
        for iteration in range(8):
            world = to_world(body, pose)
            distance = (world**2).sum(axis=1)[:, None] + square[None] - 2 * world @ landmarks.T
            index = distance.argmin(axis=1)
            distance = np.sqrt(np.maximum(distance[np.arange(len(body)), index], 0.))
            limit = max(.12, gate * .7**iteration)
            used = distance < limit
            if used.sum() < 6:
                return None
            target = nearby[index[used]]
            error = self.xy[target] - world[used]
            normal = self.normal[target]
            flat = np.any(normal, axis=1)
            across = (error * normal).sum(axis=1)
            error = np.where(flat[:, None], across[:, None] * normal, error)
            size = np.hypot(*error.T)
            # Beams never hit the same spot twice, so an isolated landmark says less.
            weight = np.where(flat | self.solid[target], 1., .2) / (1 + (size / .05)**2)
            arm = world[used] - pose[:2]
            # d(world)/d(x, y, yaw), projected onto the surface normal on straight walls.
            jacobian = np.zeros((len(arm), 2, 3))
            jacobian[:, 0, 0] = jacobian[:, 1, 1] = 1.
            jacobian[:, 0, 2], jacobian[:, 1, 2] = -arm[:, 1], arm[:, 0]
            projected = normal[:, :, None] * np.einsum('ni,nij->nj', normal, jacobian)[:, None, :]
            jacobian = np.where(flat[:, None, None], projected, jacobian)
            scale = weight / self.NOISE**2 * min(1., self.EFFECTIVE / weight.sum())
            information = np.einsum('n,nij,nik->jk', scale, jacobian, jacobian)
            gradient = np.einsum('n,nij,ni->j', scale, jacobian, error)
            offset = pose - prior
            offset[2] = wrap(offset[2])
            change = np.linalg.solve(prior_information + information, gradient - prior_information @ offset)
            pose = pose + change
            pose[2] = wrap(pose[2])
            if limit <= .12 and np.hypot(*change[:2]) < .001 and abs(change[2]) < .0005:
                break
        agreed = size < .08
        # A half-mapped surface has gaps: only returns right beside a landmark must agree.
        known, around = int((distance < .15).sum()), int((distance < .30).sum())
        inliers = int(agreed.sum())
        rms = float(np.sqrt((size[agreed]**2).mean())) if inliers else math.inf
        if inliers < 6 or inliers < max(.6 * known, .35 * around) or rms > .05:
            return None
        # Undo the prior: report only what the landmarks say about the pose.
        noise = np.linalg.inv(information + np.eye(3))
        offset = pose - prior
        offset[2] = wrap(offset[2])
        fix = pose + noise @ (prior_information @ offset)
        fix[2] = wrap(fix[2])
        anchor = self.var[target[agreed]].mean(axis=0)
        return {'pose': tuple(map(float, fix)), 'noise': noise, 'anchor': tuple(map(float, anchor)),
                'inliers': inliers, 'known': known, 'rms_m': rms}

    def _drop_worst(self):
        """Noise leaves landmarks that are hardly seen again; real surfaces are seen often."""
        kept = np.sort(np.argsort(-self.hits[:self.count], kind='stable')[:self.KEEP_POINTS])
        for values in (self.xy, self.var, self.point_var, self.hits, self.normal, self.solid, self.dirty):
            values[:len(kept)] = values[kept]
        self.normal[len(kept):], self.solid[len(kept):], self.dirty[len(kept):] = 0., False, False
        old = {index: cell for cell, index in self.cells.items()}
        self.count = len(kept)
        self.cells = {old[int(i)]: n for n, i in enumerate(kept)}
        self.revision += 1

    def add(self, points, pose, covariance=None, *, stamp=0.):
        """Place unseen landmarks; keep first positions unless the pose is now much better."""
        body = self._thin(points)
        if not len(body):
            return
        if self.count > self.MAX_POINTS - self.MAX_SCAN:
            self._drop_worst()
        cov = np.zeros((3, 3)) if covariance is None else np.asarray(covariance, float)[:3, :3]
        position, heading = max(cov[0, 0], cov[1, 1]), cov[2, 2]
        world = to_world(body, pose)
        quality = position + (body**2).sum(axis=1) * heading
        if self.count:
            landmarks = self.xy[:self.count]
            nearest = ((world[:, None] - landmarks[None])**2).sum(axis=2) if self.count <= 1500 else np.concatenate(
                [((part[:, None] - landmarks[None])**2).sum(axis=2) for part in np.array_split(world, 4)])
            covered = nearest.min(axis=1) < (.8 * self.CELL)**2
        else:
            covered = np.zeros(len(world), bool)
        added = []
        updated = set()
        for (x, y), variance, near in zip(world.tolist(), quality.tolist(), covered.tolist()):
            cell = math.floor(x / self.CELL), math.floor(y / self.CELL)
            index = self.cells.get(cell)
            if index is not None:
                if index in updated:
                    continue
                updated.add(index)
                if variance < .5 * self.point_var[index]:
                    # A much better pose (tags came into view): re-anchor.
                    self.xy[index], self.hits[index] = (x, y), 1
                    self.point_var[index], self.var[index] = variance, (position, heading)
                    added.append(index)
                elif self.hits[index] < 10 and variance < 1.5 * self.point_var[index] + 1e-9:
                    self.hits[index] += 1
                    self.xy[index] += (np.array((x, y)) - self.xy[index]) / self.hits[index]
                continue
            if near:
                continue
            first, last, seen, sx, sy = self.pending.get(cell, (stamp, None, 0, 0., 0.))
            if last == stamp:
                continue
            seen += 1
            self.pending[cell] = first, stamp, seen, sx + x, sy + y
            if seen >= self.CONFIRM and self.count < self.MAX_POINTS:
                del self.pending[cell]
                index = self.count
                self.count += 1
                self.cells[cell] = index
                self.xy[index] = (sx + x) / seen, (sy + y) / seen
                self.hits[index], self.point_var[index], self.var[index] = seen, variance, (position, heading)
                added.append(index)
        if len(self.pending) > 4000:
            self.pending = {c: v for c, v in self.pending.items() if stamp - v[1] < 2.}
        if added:
            self.revision += 1
            landmarks = self.xy[:self.count]
            for part in np.array_split(np.asarray(added), math.ceil(len(added) / 256)):
                close = ((landmarks[None] - self.xy[part][:, None])**2).sum(axis=2) < self.SURFACE**2
                self.dirty[:self.count] |= close.any(axis=0)

    def overlaps(self, body, pose):
        """True when enough known landmarks are here that a scan ought to match them."""
        if self.count < 30:
            return False
        world = to_world(self._thin(body), pose)
        landmarks = self.xy[:self.count]
        nearest = np.array([((landmarks - p)**2).sum(axis=1).min() for p in world])
        return bool((nearest < .15**2).sum() >= max(6, .7 * len(world)))


class LidarDriftCorrector:
    """Feeds static-landmark fixes into the AprilTag/encoder/gyro EKF."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.map = StaticMap()
        self.last_scan = None
        self.fixes = 0
        self.rejected = 0
        self.last_fix = None
        self.last_match = None
        self.correction_m = 0.

    def _returns(self, points, stamps, ekf, reference):
        """Undo rover motion during the revolution, relative to `reference`."""
        times, poses = ekf.trajectory()
        x, y = (np.interp(stamps, times, [p[i] for p in poses]) for i in (0, 1))
        yaw = np.interp(stamps, times, np.unwrap([p[2] for p in poses]))
        late = np.maximum(0., stamps - times[-1])
        if len(times) > 1 and late.any():
            # Returns may be newer than the last encoder packet: continue its motion.
            dt = times[-1] - times[-2]
            x += late * (poses[-1][0] - poses[-2][0]) / dt
            y += late * (poses[-1][1] - poses[-2][1]) / dt
            yaw += late * wrap(poses[-1][2] - poses[-2][2]) / dt
        co, si = np.cos(yaw), np.sin(yaw)
        world = np.stack((x + co*points[:, 0] - si*points[:, 1], y + si*points[:, 0] + co*points[:, 1]), 1)
        if not self.cfg.get('open_space_mode'):
            # Indoors the arena perimeter is excluded by the competition setup.
            edge = max(.10, self.cfg['margin_m'])
            world = world[(world.min(axis=1) > edge) & (world[:, 0] < self.cfg['arena_width_m'] - edge)
                          & (world[:, 1] < self.cfg['arena_height_m'] - edge)]
        x, y, yaw = reference
        co, si = math.cos(yaw), math.sin(yaw)
        return (world - (x, y)) @ np.array([[co, -si], [si, co]])

    def update(self, ekf, scan):
        """Correct `ekf` from one revolution. Returns True when a fix was fused."""
        if scan.received == self.last_scan:
            return False
        self.last_scan = scan.received
        if len(scan.points) < 6:
            return False
        points = np.asarray(scan.points, float)
        stamps = (np.asarray(scan.return_times, float) if len(scan.return_times) == len(points)
                  else np.full(len(points), scan.received))
        keep = (stamps <= ekf.stamp + .30) & (stamps >= ekf.events[0][0])
        if keep.sum() < 6:
            return False
        points, stamps = points[keep], stamps[keep]
        stamp, pose, covariance = ekf.snapshot_at(float(stamps.max()))
        body = self._returns(points, stamps, ekf, pose)
        if len(body) < 6:
            return False
        match = self.last_match = self.map.match(body, pose, covariance)
        if match is None:
            # Never let a pose that disagrees with known landmarks redraw them.
            if self.map.overlaps(body, pose):
                self.rejected += 1
                return False
            self.map.add(body, pose, covariance, stamp=scan.received)
            return False
        before = tuple(ekf.state[:3])
        if not ekf.correct_scan(stamp, match['pose'], match['noise'], match['anchor']):
            self.rejected += 1
            return False
        self.fixes += 1
        self.last_fix = scan.received
        self.correction_m = math.dist(before[:2], ekf.state[:2])
        stamp, corrected, covariance = ekf.snapshot_at(stamp)
        self.map.add(body, corrected, covariance, stamp=scan.received)
        return True
