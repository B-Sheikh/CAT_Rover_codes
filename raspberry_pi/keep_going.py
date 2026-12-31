"""What the rover does instead of giving up: find its position again, and get free.

FindAgain works after tracking was lost anywhere on the course, also when the rover was
pushed or rolled on meanwhile. GetFree turns toward open ground and drives a little there.
Both work from the LiDAR alone.
"""
import math
import time

import numpy as np

from navigation import wrap
from tag_search import PIVOT_MPS, ROOM_M, STRAIGHT_MPS, STRAY_SCANS, front_room, sweep_clear

CELL = .08
STAGES = (.6, math.radians(40)), (1.5, math.pi), (4., math.pi), (12., math.pi)
WORK_S = .02                # per control cycle
SCANS = 4                   # joined while standing still; one alone can be thin
GOOD, CLEARLY = .70, .08    # share of returns on known landmarks; lead over any other place


class CannotGoOn(RuntimeError):
    """The few things that do end a mission: a person stopped it, or going on would do harm."""


ENOUGH = 60     # returns, of one or more revolutions, for checking a place found again


class FindAgain:
    """Where on its own landmark map does the parked rover stand? A little work per cycle."""

    def __init__(self, landmarks, last_pose):
        self.landmarks, self.last = landmarks, last_pose
        self.scans, self.stage = {}, 0
        self.work = None
        self.found, self.agreed = None, 0
        self.fresh = ()             # returns since the last check of `found`

    def look(self, scan):
        """The pose once three scans agree with it, else None. Call while standing still."""
        if scan is None or not scan.points:
            return None
        if self.found is not None:
            if scan.received in self.scans:
                return None
            self.scans[scan.received] = scan.points
            self.fresh += scan.points
            if len(self.fresh) < ENOUGH:
                return None         # a thin scan alone proves nothing, neither for nor against
            fix = self._refine(self.fresh, self.found)
            self.fresh = ()
            if fix is None:
                self._restart()
                return None
            self.found, self.agreed = fix[0], self.agreed + 1
            return self.found if self.agreed >= 3 else None
        if self.work is None:
            self.scans[scan.received] = scan.points
            if len(self.scans) < SCANS or self.landmarks.count < 12:
                return None
            self.work = self._search(np.concatenate([np.asarray(p, float) for p in self.scans.values()]))
        begin = time.perf_counter()
        try:
            while time.perf_counter() - begin < WORK_S:
                next(self.work)
        except StopIteration as done:
            self.work = None
            if done.value is None:
                self._restart()
            else:
                self.found, self.fresh = done.value, ()
        return None

    def moved(self):
        """The scans gathered so far belong to another place."""
        if self.scans:
            self.scans, self.work, self.found, self.agreed = {}, None, None, 0

    def _restart(self):
        """Look at a wider area next time; begin near the last place again after all of it."""
        self.stage = (self.stage + 1) % len(STAGES)
        self.scans, self.work, self.found, self.agreed = {}, None, None, 0

    def _refine(self, points, guess):
        for spread in ((.10, .08), (.04, .03)):
            match = self.landmarks.match(points, guess, np.diag((spread[0]**2, spread[0]**2, spread[1]**2)))
            if match is None:
                return None
            noise = match['noise']
            if np.linalg.eigvalsh(noise[:2, :2])[-1] > .06**2 or noise[2, 2] > .04**2:
                return None
            guess = match['pose']
        co, si = math.cos(guess[2]), math.sin(guess[2])
        body = self.landmarks._thin(points)
        world = body @ np.array([[co, si], [-si, co]]) + guess[:2]
        known = self.landmarks.xy[:self.landmarks.count]
        nearest = ((world[:, None] - known[None])**2).sum(axis=2).min(axis=1)
        share = float((nearest < .10**2).mean())
        return (guess, share) if share >= GOOD else None

    def _search(self, points):
        radius, turn = STAGES[self.stage]
        known = self.landmarks.xy[:self.landmarks.count]
        low = known.min(axis=0) - 1.
        size = np.ceil((known.max(axis=0) + 1. - low) / CELL).astype(int) + 1
        grid = np.zeros((size[0], size[1]), bool)
        cells = ((known - low) / CELL).astype(int)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                grid[cells[:, 0] + dx, cells[:, 1] + dy] = True
        body = points[::max(1, math.ceil(len(points) / 90))]
        reach = np.arange(-radius, radius + .01, .12)
        x, y = (a.ravel() for a in np.meshgrid(reach + self.last[0], reach + self.last[1]))
        inside = (x > low[0]) & (x < low[0] + size[0]*CELL) & (y > low[1]) & (y < low[1] + size[1]*CELL)
        x, y = x[inside], y[inside]
        ranked = []
        for part in range(round(turn / math.radians(6)) * 2 + 1):
            yaw = self.last[2] + ((part + 1) // 2) * (1 if part % 2 else -1) * math.radians(6)
            if abs(yaw - self.last[2]) > math.pi + .01:
                break
            co, si = math.cos(yaw), math.sin(yaw)
            px = body[:, 0]*co - body[:, 1]*si - low[0]
            py = body[:, 0]*si + body[:, 1]*co - low[1]
            for i in range(0, len(x), 700):
                cx = ((x[i:i+700, None] + px) / CELL).astype(int)
                cy = ((y[i:i+700, None] + py) / CELL).astype(int)
                ok = (cx >= 0) & (cy >= 0) & (cx < size[0]) & (cy < size[1])
                share = (grid[np.where(ok, cx, 0), np.where(ok, cy, 0)] & ok).mean(axis=1)
                for j in np.argsort(share)[-3:]:
                    ranked.append((float(share[j]), float(x[i+j]), float(y[i+j]), yaw))
                yield
        ranked.sort(reverse=True)
        places = []
        for _, px, py, yaw in ranked[:24]:
            fix = self._refine(points, (px, py, yaw))
            yield
            if fix and all(math.dist(fix[0][:2], p[0][:2]) > .30 or abs(wrap(fix[0][2]-p[0][2])) > .35 for p in places):
                places.append(fix)
        # A place much further away, or facing the other way, is less likely where two look alike.
        likely = lambda p: (p[1] - .02*math.dist(p[0][:2], self.last[:2]) - .03*abs(wrap(p[0][2] - self.last[2])))
        places.sort(key=likely, reverse=True)
        if not places or len(places) > 1 and likely(places[0]) - likely(places[1]) < CLEARLY:
            return None         # nowhere, or two places look the same from here
        return places[0][0]


def unseen(pose, craters, size, doubt):
    """Rover-frame points on crater rims and the course edge: the LiDAR shows neither.

    `craters`: (x, y, radius); `size`: course width and height, None without edge; `doubt`: possible position error."""
    x, y, yaw = pose
    spots = []
    for cx, cy, radius in craters:
        radius += doubt
        if math.dist((x, y), (cx, cy)) < radius + 1.5:
            angles = np.linspace(0., math.tau, max(12, math.ceil(math.tau * radius / .04)), endpoint=False)
            spots.append(np.stack((cx + radius*np.cos(angles), cy + radius*np.sin(angles)), 1))
    width, height = size or (0., 0.)
    if doubt < x < width - doubt and doubt < y < height - doubt:
        near = np.arange(-1.2, 1.21, .04)
        for wall in (doubt, width - doubt):
            if abs(wall - x) < 1.2:
                spots.append(np.stack((np.full(len(near), wall), y + near), 1))
        for wall in (doubt, height - doubt):
            if abs(wall - y) < 1.2:
                spots.append(np.stack((x + near, np.full(len(near), wall)), 1))
    if not spots:
        return np.zeros((0, 2))
    away = np.concatenate(spots) - (x, y)
    co, si = math.cos(yaw), math.sin(yaw)
    return away @ np.array([[co, -si], [si, co]])


class GetFree:
    """Turn toward the most open direction and drive a short way there."""
    REACH_M, WORTH_M = .7, .20
    LIMIT_S = 25.
    LOOKS = 6                       # scans put together, standing still, before deciding
    ROOMS = ROOM_M, .035, .015      # kept free around the body; the tighter ones only if nothing else works

    def __init__(self, cfg, *, pivot, attempt=0):
        self.cfg, self.pivot, self.attempt = cfg, pivot, attempt
        self.plan = None
        self.began = None
        self.close = 0
        self.seen = None
        self.views = []
        self.side = 1

    def _centre(self, side):
        """Where the rover really turns, not quite its middle."""
        return tuple((self.cfg.get('pivot_centres') or {}).get('left' if side > 0 else 'right', (0., 0.)))

    def _real(self):
        """Points of all looks together, without strays that only one look shows."""
        views = [np.asarray(v, float).reshape(-1, 2) for v in self.views]
        kept = []
        for i, view in enumerate(views):
            others = [v for j, v in enumerate(views) if j != i and len(v)]
            if len(view) and others:
                rest = np.concatenate(others)
                kept.append(view[((view[:, None] - rest[None])**2).sum(axis=2).min(axis=1) < .07**2])
        return np.concatenate(kept) if kept else np.zeros((0, 2))

    def _choose(self, pose, points, edge, ground, hidden=None):
        """(heading, metres, room, edge respected while turning). `edge(x, y)`: distance inside the course; `ground`: may drive there."""
        points = np.asarray(points, float).reshape(-1, 2)
        # Beside or over the course edge every turn swings a corner out a little: better than staying.
        for room, fenced in [(room, True) for room in self.ROOMS] + [(room, False) for room in self.ROOMS[1:]]:
            # `hidden(doubt, fenced)`: what the LiDAR cannot see, allowing for that position error.
            every = points if hidden is None else np.concatenate((points, hidden(1.5 * room, fenced)))
            plan = self._choose_with(room, pose, every, edge, ground)
            if plan is not None:
                return (*plan, room, fenced)
        return None

    def _choose_with(self, spare, pose, points, edge, ground):
        p = np.asarray(points, float).reshape(-1, 2)
        half_w, half_l = self.cfg['body_width_m']/2 + spare, self.cfg['body_length_m']/2
        best = []
        outside = edge is not None and edge(*pose[:2]) < half_l + .15
        for side in (1, -1):
            for i in range(13):
                turn = side * i * math.tau / 24
                if i and not (self.pivot and sweep_clear(p, self.cfg, turn, spare, self._centre(side))):
                    break       # turning further sweeps this as well
                co, si = math.cos(turn), math.sin(turn)
                ahead, across = p[:, 0]*co + p[:, 1]*si, -p[:, 0]*si + p[:, 1]*co
                hits = ahead[(np.abs(across) <= half_w) & (ahead > 0)]
                room = min(self.REACH_M, (float(hits.min()) if len(hits) else 9.) - half_l - .10)
                if room < self.WORTH_M:
                    continue
                heading = pose[2] + turn
                gone = 0.
                for step in np.arange(.1, room + .01, .1):
                    x, y = pose[0] + step*math.cos(heading), pose[1] + step*math.sin(heading)
                    inside = edge is None or edge(x, y) >= half_l + .15 or outside and edge(x, y) > edge(*pose[:2]) + .5*step
                    if not inside or ground is not None and not ground(x, y):
                        break
                    gone = float(step)
                if gone >= self.WORTH_M:
                    best.append((gone - .12*abs(turn), heading, gone, turn))
        best.sort(reverse=True)
        # The same way did not help last time: take the next one that is really different.
        different = []
        for option in best:
            if all(abs(wrap(option[1] - o[1])) > .7 for o in different):
                different.append(option)
        if not different:
            return None
        _, heading, gone, turn = different[self.attempt % len(different)]
        self.side = 1 if turn >= 0 else -1
        return heading, gone

    def step(self, pose, motion, points, now, *, edge=None, ground=None, hidden=None):
        """Wheel speeds, or None once finished (also when there was nothing to do)."""
        if self.began is None:
            self.began, self.start = now, None
        if now - self.began > self.LIMIT_S:
            return None
        if self.plan is None:
            if points is self.seen:
                return 0., 0.
            self.seen = points
            if abs(motion[0]) > .03 or abs(motion[1]) > .1:
                self.views = []         # still rolling: these views do not fit together
                return 0., 0.
            self.views.append(points)
            if len(self.views) < self.LOOKS:
                return 0., 0.
            self.plan = self._choose(pose, self._real(), edge, ground, hidden)
            self.views = []
            if self.plan is None:
                return None
            self.close = 0
        heading, metres, room, fenced = self.plan
        off = wrap(heading - pose[2])
        if abs(off) > 2.6:              # nearly half a turn: keep to the side that was checked
            off = self.side * abs(off)
        if self.start is None:
            lead = max(0., motion[1] * (1 if off > 0 else -1)) * .2
            if abs(off) > max(math.radians(7), lead):
                side = 1 if off > 0 else -1
                if points is not self.seen:
                    self.seen = points
                    every = points if hidden is None else np.concatenate(
                        (np.asarray(points, float).reshape(-1, 2), hidden(1.5 * room, fenced)))
                    clear = sweep_clear(every, self.cfg, side * min(abs(off), .5), max(.01, room - .02), self._centre(side))
                    self.close = 0 if clear else self.close + 1
                if self.close >= STRAY_SCANS:
                    self.plan, self.close = None, 0
                    return 0., 0.
                return -side * PIVOT_MPS, side * PIVOT_MPS
            self.start = pose
        gone = math.dist(pose[:2], self.start[:2])
        if gone >= metres - max(0., motion[0]) * .2 or front_room(points, self.cfg, room) < .10:
            return None
        trim = max(-.05, min(.05, .15 * off))
        return STRAIGHT_MPS - trim, STRAIGHT_MPS + trim
