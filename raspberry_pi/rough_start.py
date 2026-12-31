"""Starting from approximate camera and tag values: let the walls and tag 0 decide.

A small tag fixes where the rover is quite well but its heading badly, and an approximate
camera angle adds to that. The LiDAR measures the direction of the walls to about a degree,
and the course is laid out along them, so the tag only has to tell which way is which.
"""
from collections import deque
import math

import numpy as np

REFERENCE = 0               # this tag defines the course
AGREE_M = .20               # another tag counts only when it puts the rover at the same place
NEAREST_RAD = math.radians(35)
QUARTER = math.pi / 2


def wall_direction(points):
    """Direction of the walls in the rover frame, modulo a quarter turn, or None if unclear."""
    p = np.asarray(points, float).reshape(-1, 2)
    if len(p) < 20:
        return None
    p = p[np.argsort(np.arctan2(p[:, 1], p[:, 0]))]
    angles, weights = [], []
    for gap in (3, 5, 8):
        step = p[gap:] - p[:-gap]
        size = np.hypot(*step.T)
        # Every point in between must lie on the same straight stretch.
        middle = np.stack([p[i:len(p) - gap + i] for i in range(1, gap)]) - p[:-gap]
        off = np.abs(middle[..., 0] * step[:, 1] - middle[..., 1] * step[:, 0]) / np.maximum(size, 1e-6)
        good = (size > .15) & (size < 3.) & (off.max(axis=0) < .03)
        angles.append(np.arctan2(step[good, 1], step[good, 0]))
        weights.append(np.minimum(size[good], 1.))
    angle, weight = np.concatenate(angles) % QUARTER, np.concatenate(weights)
    if weight.sum() < 6.:
        return None
    away = lambda centre: (angle - centre + QUARTER / 2) % QUARTER - QUARTER / 2
    tries = np.radians(np.arange(0, 90, 1.))
    support = [weight[np.abs(away(c)) < math.radians(4)].sum() for c in tries]
    best = float(tries[int(np.argmax(support))])
    if max(support) < .45 * weight.sum():
        return None
    for _ in range(3):
        near = np.abs(away(best)) < math.radians(4)
        best += float(np.average(away(best)[near], weights=weight[near]))
    return best % QUARTER


class TagsExchanged(RuntimeError):
    """Each tag stands where the other belongs."""


class RoughStart:
    """Corrects tag sightings while the rover stands still and has no position yet."""
    def __init__(self):
        self.walls, self.stamp = deque(maxlen=9), None
        self.looked = self.swapped = 0

    def look(self, scan, stationary):
        if not stationary:
            self.walls.clear()
            self.looked = 0
        elif scan.received != self.stamp:
            self.stamp = scan.received
            self.looked += 1
            direction = wall_direction(scan.points)
            if direction is not None:
                self.walls.append(direction)

    def walls_at(self):
        if len(self.walls) < 4:
            return None
        first = self.walls[0]
        return first + float(np.median([(w - first + QUARTER / 2) % QUARTER - QUARTER / 2 for w in self.walls]))

    def correct(self, observations):
        """Sightings with the heading taken from the walls. Tag 0 decides where the course is."""
        self._check_sides(observations)
        if self.looked < 5:
            return []           # the walls have not been measured from this spot yet
        walls = self.walls_at()
        fixed = [obs for obs in (self._along_walls(obs, walls) for obs in observations) if obs is not None]
        main = next((obs for obs in fixed if obs['id'] == REFERENCE), None)
        if main is None:
            return []
        return [obs for obs in fixed if math.dist(obs['pose'][:2], main['pose'][:2]) <= AGREE_M]

    def _check_sides(self, observations):
        """From anywhere on the course, tag 1 (short side) is to the left of tag 0 (long side)."""
        seen = {obs['id']: obs['seen'] for obs in observations}
        if len(seen) < 2:
            return
        (ax, ay), (bx, by) = seen[0], seen[1]
        turn = (ax * by - ay * bx) / max(1e-6, math.hypot(ax, ay) * math.hypot(bx, by))
        self.swapped = self.swapped + 1 if turn < -.08 else 0
        if self.swapped >= 3:
            raise TagsExchanged('Tags 0 and 1 stand on each other\'s side. Looking at the start corner from inside, '
                               'tag 1 belongs on the left and tag 0 on the right')

    @staticmethod
    def on_the_way(observations):
        """Once the position is known: only tag 0, and only its distance and rough direction."""
        return [dict(obs, std=(*obs['std'][:2], 1.), landmark_std=(.04 + .05 * obs['distance_m'], .035))
                for obs in observations if obs['id'] == REFERENCE]

    @staticmethod
    def _along_walls(obs, walls):
        if walls is None:
            return obs
        # The walls leave four headings. A small tag seen from afar can look tilted the wrong
        # way, so a heading counts only when it puts the rover on the course.
        (tx, ty), (sx, sy) = obs['landmark'], obs['seen']
        options = []
        for quarter in range(4):
            yaw = math.remainder(quarter * QUARTER - walls, math.tau)
            place = tx - math.cos(yaw) * sx + math.sin(yaw) * sy, ty - math.sin(yaw) * sx - math.cos(yaw) * sy
            if place[0] >= 0. and 0. <= place[1] <= (ty if obs['id'] == REFERENCE else math.inf):
                options.append((abs(math.remainder(yaw - obs['pose'][2], math.tau)), yaw, place))
        if not options:
            return None
        change, yaw, place = min(options)
        if change > NEAREST_RAD and len(options) > 1:
            return None
        sigma = max(.03, .03 * obs['distance_m'])
        return dict(obs, pose=(*place, yaw), std=(sigma, sigma, .025))
