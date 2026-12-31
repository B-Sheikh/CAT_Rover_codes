"""Where the course lies in the rover's own LiDAR map: decided once, from the tags.

While the rover makes its first full turn, every still sighting of a tag is noted as a place
in the LiDAR map. Both tags together give position and direction of the whole course, and
also show when they were put up on each other's side. From then on the map does not move:
the rover's place on the course is always its place in that one map.
"""
import math

import numpy as np

from arena_frame import rulebook_to_internal

ENOUGH = 4                  # still pictures of a tag before its place counts
NEAR_WALL = math.radians(6)
SPACING = .65, 1.5          # measured over planned distance between the tags
EXACT = .10                 # spacing this close to the plan: the tags were put up with care
MOST_WALL = math.radians(25)
SHIFT_M = .08               # a tag seen again this far off moves the map back
QUARTER = math.pi / 2


def compose(a, b):
    co, si = math.cos(a[2]), math.sin(a[2])
    return a[0] + co*b[0] - si*b[1], a[1] + si*b[0] + co*b[1], math.remainder(a[2] + b[2], math.tau)


def inverse(a):
    co, si = math.cos(a[2]), math.sin(a[2])
    return -co*a[0] - si*a[1], si*a[0] - co*a[1], -a[2]


def mean_angle(values):
    return math.atan2(sum(map(math.sin, values)), sum(map(math.cos, values)))


def map_direction(points):
    """Direction of the walls in a whole map, modulo a quarter turn, or None if unclear.

    Seen along a wall all its landmarks fall into one place. A map gathered over a full turn
    shows this even when each single revolution has too few returns for it."""
    p = np.asarray(points, float).reshape(-1, 2)
    if len(p) < 30:
        return None
    p = p - p.mean(axis=0)

    def score(angle):
        co, si = math.cos(angle), math.sin(angle)
        total = 0.
        for line in (co*p[:, 0] + si*p[:, 1], -si*p[:, 0] + co*p[:, 1]):
            for shift in (0., .5):      # a wall on the border between two bins counts as well
                total += float((np.bincount((line / .06 + shift + 1000).astype(int)).astype(float)**2).sum())
        return total
    angles = np.radians(np.arange(0., 90., 1.))
    scores = np.array([score(a) for a in angles])
    best = float(angles[int(scores.argmax())])
    away = np.abs((angles - best + QUARTER/2) % QUARTER - QUARTER/2)
    if scores.max() < 1.25 * scores[away > math.radians(12)].max():
        return None
    near = best + np.radians(np.arange(-3., 3.01, .25))
    fine = np.array([score(a) for a in near])
    weight = np.maximum(fine - .5 * (fine.max() + np.median(fine)), 0.)
    return float((near * weight).sum() / weight.sum()) % QUARTER if weight.sum() > 0 else best % QUARTER


class CourseFix:
    def __init__(self, cfg):
        self.size = cfg['arena_width_m'], cfg['arena_height_m']
        self.planned = {int(t['id']): rulebook_to_internal(t['x_rulebook'], t['y_rulebook'], self.size[1])
                        for t in cfg['assumed_samples']['tag_map']}
        self.sightings = {}         # tag: [(x, y, distance, direction of the course, rover x, rover y)]
        self.here = {}              # tag: sightings since the rover last moved
        self.mapped = None          # wall direction from the whole map
        self.walls = []             # wall directions in the LiDAR map, one per place looked from
        self.exchanged = False
        self.frozen = False
        self.message = ''

    # ---- collecting ----

    def moved(self):
        self.here = {}

    def see(self, odom, observations):
        for obs in observations:
            x, y, _ = compose(odom, (*obs['seen'], 0.))
            self.here.setdefault(obs['id'], []).append((x, y))
            self.sightings.setdefault(obs['id'], []).append(
                (x, y, obs['distance_m'], obs['pose'][2] - odom[2], *odom[:2]))

    def wall(self, direction, new_place):
        if new_place or not self.walls:
            self.walls.append(direction)
        else:
            self.walls[-1] = direction

    def seen_enough(self, tag):
        return len(self.here.get(tag, ())) >= ENOUGH + 1

    def _place(self, tag):
        """Median place of a tag, from the closer half of its sightings."""
        seen = sorted(self.sightings.get(tag, ()), key=lambda s: s[2])
        if len(seen) < ENOUGH:
            return None
        return np.median(np.array(seen[:max(ENOUGH, (len(seen) + 1) // 2)]), axis=0)

    # ---- deciding ----

    def _wall_direction(self):
        if self.mapped is not None:
            return self.mapped
        if not self.walls:
            return None
        # Looks from several headings must agree, otherwise these are rocks and not walls.
        x, y = (sum(f(4 * w) for w in self.walls) / len(self.walls) for f in (math.cos, math.sin))
        return math.atan2(y, x) / 4 if math.hypot(x, y) > .8 else None

    def both(self):
        """Course frame from LiDAR map frame, (x, y, turn), or None until both tags are known."""
        ids = sorted(self.planned)[:2]
        places = [self._place(i) for i in ids]
        if len(ids) < 2 or any(p is None for p in places):
            return None
        a, b = (p[:2] for p in places)
        rover = np.mean([p[4:6] for p in places], axis=0)
        want_a, want_b = (np.array(self.planned[i]) for i in ids)
        spacing = float(np.hypot(*(b - a)) / np.hypot(*(want_b - want_a)))
        if not SPACING[0] <= spacing <= SPACING[1]:
            self.message = f'The tags stand {np.hypot(*(b - a)):.2f} m apart instead of {np.hypot(*(want_b - want_a)):.2f} m'
            return None
        cross = lambda u, v: u[0]*v[1] - u[1]*v[0]
        # Seen from the course, one tag is always left of the other. The other way round means
        # that they were put up on each other's side.
        self.exchanged = bool(cross(b - a, rover - a) * cross(want_b - want_a, np.array(self.size)/2 - want_a) < 0)
        if self.exchanged:
            a, b = b, a
        turn = math.atan2(*(want_b - want_a)[::-1]) - math.atan2(*(b - a)[::-1])
        wall, off = self._wall_direction(), None
        if wall is not None:
            # The course is laid out along the walls. Tags 0.7 m apart, one of them 10 cm beside
            # its place, turn the course by 8 degrees: more than a metre at the far end. So the
            # tags only choose between the four directions, unless they clearly contradict.
            off = (-wall - turn + QUARTER/2) % QUARTER - QUARTER/2
            if abs(off) < MOST_WALL:
                turn += off
        self.message = ('Course fixed from both tags' + (', which are on each other\'s side' if self.exchanged else ''))
        if abs(spacing - 1) > EXACT or off is not None and NEAR_WALL < abs(off) < MOST_WALL:
            return self._around(a, want_a, turn)        # the first tag decides
        return self._around((a + b) / 2, (want_a + want_b) / 2, turn)

    def single(self):
        """The same from one tag: direction from the walls, the tag says which of the four."""
        found = [(p[2], i, p) for i in self.planned for p in [self._place(i)] if p is not None]
        if not found:
            return None
        _, tag, place = min(found, key=lambda f: f[0])
        facing = mean_angle([s[3] for s in self.sightings[tag]])
        wall, options = self._wall_direction(), [facing]
        if wall is not None:
            options = [q * QUARTER - wall for q in range(4)]
        frames = []
        for turn in options:
            frame = self._around(place[:2], self.planned[tag], turn)
            x, y, _ = compose(frame, (*place[4:6], 0.))
            if -.1 <= x <= self.size[0] + .1 and -.1 <= y <= self.size[1] + .1:
                frames.append((abs(math.remainder(turn - facing, math.tau)), frame))
        if not frames:
            return None
        self.message = f'Course fixed from tag {tag} alone: the other tag was not seen, the direction is less certain'
        return min(frames)[1]

    @staticmethod
    def _around(seen, planned, turn):
        co, si = math.cos(turn), math.sin(turn)
        return (float(planned[0] - co*seen[0] + si*seen[1]), float(planned[1] - si*seen[0] - co*seen[1]),
                math.remainder(turn, math.tau))

    def seen_again(self, frame):
        """Later, standing still at a tag: the frame moved so that the tag is where it belongs."""
        away = []
        for tag, places in self.here.items():
            if len(places) > ENOUGH and tag in self.planned:
                other = [i for i in sorted(self.planned)[:2] if i != tag]
                target = self.planned[other[0] if self.exchanged and other else tag]
                x, y, _ = compose(frame, (*np.median(np.array(places), axis=0), 0.))
                away.append((target[0] - x, target[1] - y))
        if not away:
            return None
        dx, dy = np.mean(away, axis=0)
        if not SHIFT_M < math.hypot(dx, dy) < 1.5:
            return None
        self.here = {}
        self.message = f'Map moved by {math.hypot(dx, dy):.2f} m: a tag was seen again'
        return float(frame[0] + dx), float(frame[1] + dy), frame[2]
