"""Whole routes made only of moves a rover without reverse can really make.

The usual planner assumes turning on the spot. Without reverse the rover swings
around a stopped side, which carries it sideways, so routes from that planner end
beside obstacles it cannot turn away from. Here every step of the search is a
real motion: straight, curves, and swings, checked with the full chassis.
"""
import heapq
import math
import time

import numpy as np

from motion_control import SmoothFollower

STEP_M = .15
SWING_STEP = math.radians(15)
SWING_MPS = .20
SLICE_S, LIMIT_S = .03, 4.
TIGHT_M = -.03              # used only when the rover already stands within the margin
LIVE_TIGHT_M = .03          # clearance then still kept while moving, less than the plan's
CREEP_MPS = .08
EDGE_M = .16               # nearer to the course edge than this only where the way needs it
CROWDED = 1.5               # extra cost per metre where there is little room to spare
HEADINGS = 24
STRAIGHT, SWINGS = 0, (5, 6)
AIMED = math.radians(12)    # heading error with which the straight run to a work spot may begin
AIMED_NOW = math.radians(18)
NEAR_M, FAR_M = .35, .95    # where that run may begin, measured from its end
AROUND = math.radians(40)   # and from how far beside the chosen direction


def aims_at(pose, spot, tolerance):
    """`spot`: (x, y, reach, direction). May the straight run to it begin at this pose?"""
    dx, dy = spot[0] - pose[0], spot[1] - pose[1]
    bearing = math.atan2(dy, dx)
    return (NEAR_M <= math.hypot(dx, dy) - spot[2] <= FAR_M
            and abs(math.remainder(bearing - pose[2], math.tau)) <= tolerance
            and abs(math.remainder(bearing - spot[3], math.tau)) <= AROUND)


def run_poses(pose, spot):
    """The straight run from here until the bucket is over the spot."""
    dx, dy = spot[0] - pose[0], spot[1] - pose[1]
    far, yaw = math.hypot(dx, dy), math.atan2(dy, dx)
    steps = max(2, math.ceil((far - spot[2]) / .10))
    return [(pose[0] + dx/far*(far - spot[2])*i/steps, pose[1] + dy/far*(far - spot[2])*i/steps, yaw)
            for i in range(steps + 1)]


class ForwardRoute:
    def __init__(self, navigator):
        self.nav, self.cfg = navigator, navigator.cfg
        self.grid = navigator.mapper.grid
        # Skid steering turns wider than wheel speeds suggest: 0.65 instead of 0.5 track.
        self.swing_radius = .65 * self.cfg['track_width_m']
        self._make_shapes()
        self.maps = {}
        self.follower = SmoothFollower()
        self.reset()

    def _make_shapes(self):
        self.shapes = []        # per move: cost, end turn, poses along it relative to its start
        for curve in (0., 1/1.2, -1/1.2, 1/.6, -1/.6, 1/self.swing_radius, -1/self.swing_radius):
            swing = abs(curve) > 1/.4
            length = SWING_STEP * self.swing_radius if swing else STEP_M
            poses = []
            for part in (.5, 1.):
                s = length * part
                if swing and self.nav.pivot:
                    # Around the point where the real rover turns, which is not quite its middle.
                    cx, cy = self.nav.pivot_centre[1 if curve > 0 else -1]
                    co, si = math.cos(curve*s), math.sin(curve*s)
                    poses.append((cx - co*cx + si*cy, cy - si*cx - co*cy, curve*s))
                    continue
                poses.append((math.sin(curve*s)/curve if curve else s, (1-math.cos(curve*s))/curve if curve else 0., curve*s))
            self.shapes.append((length + (.08 if swing else 0.), poses))
        self.local = np.array([p for _, poses in self.shapes for p in poses])

    def reset(self):
        self.goal = self.search = None
        self.route, self.at = [], 0
        self.tight = False
        self.failed_at = self.blocked_since = None
        self.swinging = 0
        self.follower.reset()

    # ---- planning ----

    def _roomy_maps(self):
        """Cells where the chassis fits with room to spare, one map per heading."""
        maps = []
        for i in range(HEADINGS // 2):      # the footprint is the same turned by 180 degrees
            if i not in self.maps:
                self.maps[i] = self.grid.offsets([i * math.tau / HEADINGS])
            maps.append(self.grid.allowed_for_masks(self.maps[i]))
        return maps

    def _off_the_edge(self, maps):
        """The position can be some 10 cm wrong: beside the edge and craters count cells as crowded."""
        cfg, grid = self.cfg, self.grid
        if 'arena_width_m' not in cfg:
            return maps
        at = grid.origin + (np.arange(grid.n) + .5) * grid.res
        solid = np.ones((grid.n, grid.n), bool)
        reach = math.hypot(cfg['body_length_m'], cfg['body_width_m']) / 2 + EDGE_M - .08
        for x, y, radius in self.nav.mapper.craters:       # that radius includes 8 cm already
            solid &= (at[None] - x)**2 + (at[:, None] - y)**2 > (radius + reach)**2
        result = []
        for i, roomy in enumerate(maps):
            co, si = abs(math.cos(i * SWING_STEP)), abs(math.sin(i * SWING_STEP))
            half_l, half_w = cfg['body_length_m'] / 2, cfg['body_width_m'] / 2
            wide, high = co*half_l + si*half_w + EDGE_M, si*half_l + co*half_w + EDGE_M
            result.append(roomy & solid & ((at > wide) & (at < cfg['arena_width_m'] - wide))[None]
                          & ((at > high) & (at < cfg['arena_height_m'] - high))[:, None])
        return result

    def plan(self, start, goal, goal_yaw=None, *, extra_m=0., progress_m=None, spot=None):
        """Generator returning [(move, x, y, yaw), ...], or [] when there is no way.

        Yields None after every slice so the caller can keep its control cycle.
        With `progress_m`, getting that much nearer along the way is enough."""
        grid = self.grid
        finish = grid.cell(*goal[:2])
        begin_cell = grid.cell(*start[:2])
        if not grid.inside(finish) or not grid.inside(begin_cell):
            return []
        maps = self._roomy_maps()
        roomy = [m.tolist() for m in self._off_the_edge(maps)]
        half = max(1, int(self.cfg['body_width_m'] / 2 / grid.res))
        open_ground = np.logical_or.reduce(maps)
        # The rover may stand or stop where only the exact check still finds room.
        for cx, cy in (finish, begin_cell):
            open_ground[max(0, cy-half):cy+half+1, max(0, cx-half):cx+half+1] = True
        field = (grid.distance_field(open_ground, finish) * grid.res).tolist()
        n, res, origin = grid.n, grid.res, grid.origin

        def left(x, y):
            cx, cy = int((x-origin)//res), int((y-origin)//res)
            return field[cy][cx] if 0 <= cx < n and 0 <= cy < n else math.inf

        first = left(*start[:2])
        if not math.isfinite(first):
            return []
        enough = None if progress_m is None else max(.15, first - progress_m)
        pause, slices = time.perf_counter() + SLICE_S, LIMIT_S / SLICE_S
        queue, count, best = [(first, 0, 0., (*start, -1), None)], 0, {}
        while queue:
            _, _, cost, state, parent = heapq.heappop(queue)
            x, y, yaw, move = state
            key = int(x//.08), int(y//.08), round(yaw/SWING_STEP) % HEADINGS
            if best.get(key, math.inf) <= cost:
                continue
            best[key] = cost
            node = state, parent
            if (left(x, y) <= enough and move not in SWINGS if enough is not None else
                    aims_at(state, spot, AIMED) and grid.poses_clear(run_poses(state, spot), extra_m).all() if spot else
                    math.dist((x, y), goal[:2]) <= .13
                    and (goal_yaw is None or abs(math.remainder(yaw - goal_yaw, math.tau)) <= math.radians(14))):
                path = []
                while node[1] is not None:
                    path.append(node[0])
                    node = node[1]
                return [(m, px, py, pa) for px, py, pa, m in reversed(path)]
            if time.perf_counter() > pause:
                slices -= 1
                if slices <= 0:
                    return []
                yield None
                pause = time.perf_counter() + SLICE_S
            co, si = math.cos(yaw), math.sin(yaw)
            local = self.local
            wx, wy, wa = x+co*local[:, 0]-si*local[:, 1], y+si*local[:, 0]+co*local[:, 1], yaw+local[:, 2]
            points = list(zip(wx.tolist(), wy.tolist(), wa.tolist()))
            easy = []
            for px, py, pa in points:
                cx, cy = int((px-origin)//res), int((py-origin)//res)
                easy.append(0 <= cx < n and 0 <= cy < n and roomy[round(pa/SWING_STEP) % (HEADINGS//2)][cy][cx])
            exact = None
            for i, (length, _) in enumerate(self.shapes):
                extra = 0.
                if not (easy[2*i] and easy[2*i+1]):
                    if exact is None:
                        exact = grid.poses_clear(np.column_stack((wx, wy, wa)), extra_m).tolist()
                    if not (exact[2*i] and exact[2*i+1]):
                        continue
                    extra = CROWDED * length
                nx, ny, na = points[2*i+1]
                # Stopping for a swing costs time; so does changing sides.
                if i in SWINGS and move != i:
                    extra += .25
                total = cost + length + extra
                if best.get((int(nx//.08), int(ny//.08), round(na/SWING_STEP) % HEADINGS), math.inf) <= total:
                    continue
                ahead = left(nx, ny)
                if not math.isfinite(ahead):
                    continue
                if spot:
                    if ahead < 1.2:
                        aim = math.atan2(spot[1] - ny, spot[0] - nx)
                        ahead = max(ahead - .25, .55 * abs(math.remainder(na - aim, math.tau)), 0.)
                elif goal_yaw is not None and ahead < 1.:
                    ahead = max(ahead, .3 * abs(math.remainder(na - goal_yaw, math.tau)))
                count += 1
                heapq.heappush(queue, (total + 1.2*ahead, count, total, (nx, ny, na, i), node))
        return []

    # ---- driving ----

    def step(self, ekf, goal, goal_yaw, now, measured_v, measured_w, *, spot=None):
        """Wheel speeds toward the goal, and what the rover is doing."""
        current = tuple(ekf.state[:3])
        wanted = (*goal[:2], goal_yaw, spot)
        if wanted != self.goal:
            self.reset()
            self.goal = wanted
        if self.search is None and not self.route:
            if self.failed_at is not None and now - self.failed_at < .5:
                return (0., 0.), 'NO_ROUTE'
            self._look(current)
        if self.search is not None:
            self._continue_search(current, now)
            if not self.route:
                return (0., 0.), 'NO_ROUTE' if self.failed_at is not None else 'PLANNING'
        self._advance(current)
        if self.at >= len(self.route):
            self.route = []
            return (0., 0.), 'PLANNING'
        ahead = self.route[self.at:]
        self.nav.path = [current[:2]] + [p[1:3] for p in ahead]
        if self.search is None:
            clear = self.grid.poses_clear([p[1:] for p in ahead], self._extra())
            nearest = min(math.dist(current[:2], p[1:3]) for p in self.route[max(0, self.at-2):self.at+2])
            if not clear.all() or nearest > .25:
                self.near_block = nearest > .25 or math.dist(current[:2], ahead[int(np.argmin(clear))][1:3]) < .7
                self._look(current)
        if self.search is not None and self.near_block:
            self.follower.commit(0., 0., self.cfg)
            return (0., 0.), 'PLANNING'
        move = ahead[0][0]
        self.nav.watch_pivot(current, 0 if move not in SWINGS else 1 if move == SWINGS[0] else -1)
        if move in SWINGS:
            options, detail = [self.nav.turn_wheels(1 if move == SWINGS[0] else -1, SWING_MPS)], 'SWING'
            self.follower.commit(0., 0., self.cfg)
            shares = (1., .5, .35)
        else:
            count = next((i for i, p in enumerate(ahead) if p[0] in SWINGS), len(ahead))
            line = [current[:2]] + [p[1:3] for p in ahead[:count]]
            distance = sum(math.dist(a, b) for a, b in zip(line, line[1:]))
            options, detail = [self.follower.command(current, line, self.cfg, now, distance)], 'DRIVE'
            shares = (1., .75, .5, .3)
        for share in shares:
            wheels = tuple(v * share for v in options[0])
            speed = sum(wheels) / 2
            if share == shares[-1] and detail == 'DRIVE' and 0 < speed < CREEP_MPS:
                # Slowing an already slow command every cycle would fade to nothing.
                wheels = tuple(v * CREEP_MPS / speed for v in wheels)
            if any(wheels) and self.nav._inside_boundary(ekf, current, *wheels) and self._live_clear(
                    current, wheels, measured_v, measured_w, creep=share == shares[-1]):
                self.blocked_since = None
                if detail == 'DRIVE':
                    self.follower.commit(*wheels, self.cfg)
                return wheels, detail
        self.follower.commit(0., 0., self.cfg)
        self.blocked_since = self.blocked_since or now
        if now - self.blocked_since > .6 and self.search is None:
            self.blocked_since = None
            self.route = []     # plan again from where it stopped
        return (0., 0.), 'BLOCKED'

    def _extra(self):
        return TIGHT_M if self.tight else 0.

    def _look(self, current):
        self.tight = not self.grid.pose_clear(current)
        self.near_block = not self.route
        self._make_shapes()
        self.search = self.plan(current, self.goal[:2], self.goal[2], extra_m=self._extra(), spot=self.goal[3])

    def _continue_search(self, current, now):
        try:
            next(self.search)
            return
        except StopIteration as done:
            self.search, self.near_block = None, False
            self.route, self.at = done.value, 0
            self.failed_at = None if self.route else now
            self.follower.aligning = False

    def _advance(self, current):
        """Skip the part of the route already driven."""
        x, y, yaw = current
        while self.at < len(self.route):
            move, px, py, pa = self.route[self.at]
            if move in SWINGS:
                side = 1 if move == SWINGS[0] else -1
                # Ends when this heading is reached, or no longer within a swing of it.
                rest = side * math.remainder(pa - yaw, math.tau)
                if rest > math.radians(3):
                    return
            else:
                if (px-x)*math.cos(pa) + (py-y)*math.sin(pa) > .05:
                    return
            self.at += 1

    def _live_clear(self, current, wheels, measured_v, measured_w, *, creep=False):
        if self.nav._motion_clear(current, *wheels, measured_v, measured_w):
            return True
        if not (self.tight or creep):
            return False
        # The check covers the whole stopping time as if this motion never ended, which
        # vetoes the last degrees of a planned turn. At creeping speed keep 3 cm instead.
        # The same applies when it already stands inside the margin and must get out.
        nav, grid, cfg = self.nav, self.grid, self.cfg
        small = dict(cfg, margin_m=min(LIVE_TIGHT_M, max(.01, cfg['margin_m'] + TIGHT_M)))
        nav.cfg = grid.cfg = small
        try:
            return nav._motion_clear(current, *wheels, 0., 0.)
        finally:
            nav.cfg, grid.cfg = cfg, cfg
