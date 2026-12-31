"""Slow turn-and-look moves: find the AprilTags, and drive the camera calibration.

The camera blurs while turning, so the rover turns a little, stops, and looks.
Speeds are measured by the LiDAR; its view behind the rover is partly hidden by the
rover itself, so the ground around must be clear before starting.
"""
from collections import deque
import math

import numpy as np

PIVOT_MPS, SWING_MPS, STRAIGHT_MPS = .06, .14, .10
STEP_RAD = math.radians(35)     # the camera sees about 59 degrees
ROOM_M = .06
STRAY_SCANS = 3
LOOK_S = 3.                     # a picture must be judged within this time after stopping
AIM_RAD = math.radians(18)      # tag this far off the picture's middle, alternating sides
MOVE_M = .30


class TooClose(RuntimeError):
    """No room to turn here."""


class WheelsWeak(RuntimeError):
    """The motors ran, but the rover hardly moved."""


class NoTagFound(RuntimeError):
    """A full turn gave no usable tag."""


def turn_circle(cfg, side, pivot):
    """(x, y, radius) in the rover frame of the circle swept by turning (side 1 = left)."""
    # Without reverse the rover swings around its inside wheels.
    y = 0. if pivot else side * cfg['track_width_m'] / 2
    return 0., y, math.hypot(cfg['body_length_m'] / 2, cfg['body_width_m'] / 2 + abs(y)) + ROOM_M


def turn_room(points, cfg, side, pivot):
    """True when nothing seen is inside the circle swept by turning (side 1 = left)."""
    p = np.asarray(points, float).reshape(-1, 2)
    _, centre, radius = turn_circle(cfg, side, pivot)
    return not len(p) or bool(np.hypot(p[:, 0], p[:, 1] - centre).min() > radius)


def sweep_clear(points, cfg, turn, room, centre=(0., 0.)):
    """True when turning on the spot by exactly `turn` keeps `room` metres around the body.

    A short turn sweeps much less than the full circle of `turn_room`."""
    p = np.asarray(points, float).reshape(-1, 2) - centre
    if not len(p):
        return True
    half_l, half_w = cfg['body_length_m'] / 2 + room, cfg['body_width_m'] / 2 + room
    angles = np.linspace(0., turn, max(2, math.ceil(abs(turn) / .05) + 1))[:, None]
    co, si = np.cos(angles), np.sin(angles)
    ahead, across = p[:, 0]*co + p[:, 1]*si + centre[0], -p[:, 0]*si + p[:, 1]*co + centre[1]
    touched = (np.abs(ahead) < half_l) & (np.abs(across) < half_w)
    # What is that near already must not come nearer; turning away from it is allowed.
    depth = np.minimum(half_l - np.abs(ahead), half_w - np.abs(across))
    return not (touched & (depth > np.maximum(depth[0], 0.) + .003)).any()


class Beside:
    """Returns close to the rover, remembered for a few seconds of turning.

    One thin scan misses a small rock, and none sees what is behind the rover. A return
    counts once a second scan shows something at the same place: single ones are strays."""
    NEAR_M, SAME_M, SCANS = .55, .07, 50

    def __init__(self):
        self.views = deque(maxlen=self.SCANS)

    def add(self, points, pose):
        p = np.asarray(points, float).reshape(-1, 2)
        p = p[np.hypot(p[:, 0], p[:, 1]) < self.NEAR_M]
        co, si = math.cos(pose[2]), math.sin(pose[2])
        self.views.append(p @ np.array([[co, si], [-si, co]]) + pose[:2])

    def around(self, pose):
        """Rover-frame points seen at least twice."""
        world = np.concatenate(self.views) if self.views else np.zeros((0, 2))
        if not len(world):
            return world
        scan = np.repeat(np.arange(len(self.views)), [len(v) for v in self.views])
        same = ((world[:, None] - world[None])**2).sum(axis=2) < self.SAME_M**2
        world = world[(same & (scan[:, None] != scan[None])).any(axis=1)] - pose[:2]
        co, si = math.cos(pose[2]), math.sin(pose[2])
        return world @ np.array([[co, -si], [si, co]])


class Mover:
    """One measured move at a time: ('turn', radians, left positive) or ('go', metres)."""
    def __init__(self, cfg, *, pivot):
        self.cfg, self.pivot, self.job = cfg, pivot, None
        self.beside = Beside()

    def begin(self, kind, amount, pose, now):
        self.job, self.origin, self.began = (kind, amount), pose, now
        self.previous, self.turned = pose[2], 0.
        self.seen, self.close = None, 0

    def step(self, pose, motion, points, now):
        """Wheel speeds in m/s, or None once the move is finished."""
        kind, amount = self.job
        side = 1 if amount > 0 else -1
        self.turned += math.remainder(pose[2] - self.previous, math.tau)
        self.previous = pose[2]
        if kind == 'turn':
            done, lead = self.turned * side, max(0., motion[1] * side) * .2
            # The LiDAR throws single stray points: only what several scans in a row show is
            # real. The rover turns under 4 cm in that time, less than the room kept free.
            if points is not self.seen:
                self.seen = points
                self.beside.add(points, pose)
                self.close = (0 if turn_room(self.beside.around(pose), self.cfg, side, self.pivot)
                              else self.close + 1)
            if self.close >= STRAY_SCANS:
                raise TooClose('Something is too close to turn. Leave at least 0.6 m free around the rover')
            if self.close and done < math.radians(3):
                return 0., 0.       # look again before the first motion, or every new try creeps nearer
        else:
            dx, dy = pose[0] - self.origin[0], pose[1] - self.origin[1]
            done = (dx * math.cos(self.origin[2]) + dy * math.sin(self.origin[2])) * side
            lead = max(0., motion[0] * side) * .2
        if done >= abs(amount) - lead:
            self.job = None
            return None
        if now - self.began > 8. + 4. * (abs(amount) if kind == 'turn' else 0.):
            if done > .25 * abs(amount):    # slipping, but it moves: carry on from here
                self.job = None
                return None
            raise WheelsWeak('A short move did not finish. Check motor power and wheel grip')
        if kind == 'go':
            if side > 0 and front_room(points, self.cfg) < .20:
                self.job = None
                return None
            return side * STRAIGHT_MPS, side * STRAIGHT_MPS
        if self.pivot:
            return -side * PIVOT_MPS, side * PIVOT_MPS
        return (0., SWING_MPS) if side > 0 else (SWING_MPS, 0.)


def front_room(points, cfg, room=ROOM_M):
    p = np.asarray(points, float).reshape(-1, 2)
    ahead = p[(np.abs(p[:, 1]) <= cfg['body_width_m'] / 2 + room) & (p[:, 0] > 0), 0]
    return float(ahead.min()) - cfg['body_length_m'] / 2 if len(ahead) else math.inf


class TagSearch:
    """Turns in steps until the caller sees a tag; gives up after a full circle."""
    def __init__(self, cfg, *, pivot):
        self.cfg, self.mover, self.total, self.side = cfg, Mover(cfg, pivot=pivot), 0., 0
        self.seen = False

    def begin_turn(self, pose, points, now, amount=STEP_RAD):
        if self.total >= math.tau + STEP_RAD / 2:
            if self.seen:
                raise NoTagFound('AprilTags were seen in the full turn, but they do not agree with the entered tag '
                                   'positions. Measure both tag centres and the black tag width again')
            raise NoTagFound('No AprilTag was found in a full turn. Check that the tags are upright, lit, '
                               'at camera height and within 3 m')
        if not self.side:
            # Start toward the side where the LiDAR sees more, to keep track of the turn.
            seen = sum(1 if y > 0 else -1 for _, y in points)
            sides = (-1, 1) if seen < -.25 * len(points) else (1, -1)
            self.side = next((s for s in sides if turn_room(points, self.cfg, s, self.mover.pivot)), sides[0])
        self.mover.begin('turn', self.side * amount, pose, now)

    def step(self, pose, motion, points, now):
        wheels = self.mover.step(pose, motion, points, now)
        if wheels is None:
            self.total += abs(self.mover.turned)
        return wheels


class CalibrationDrive:
    """Drives an AutoCalibration: look, record, move, and repeat until it is solved."""
    # Turns fix where the camera sits, straight runs fix where it points. It only ever
    # reverses along the line it has just driven: the LiDAR cannot see behind the rover.
    PLAN = 'turn', 'turn', 'go', 'back'

    def __init__(self, calibration, cfg):
        from wheel_speed import WheelSpeedPwm
        self.calibration, self.cfg = calibration, cfg
        self.power = WheelSpeedPwm(cfg, 'LiDAR scans')
        self.search = TagSearch(cfg, pivot=True)
        self.mover = self.search.mover
        self.searching = self.found = False
        self.index = self.lost = 0
        self.aim, self.last = AIM_RAD, None
        self.crossed = 0.           # driven forward and known to be clear behind
        self.looking_since = None
        self.message = self.error = ''

    def pause(self):
        """An operator key takes over; plan afresh from wherever the rover ends up."""
        self.mover.job = self.last = self.looking_since = None
        self.crossed = 0.
        self.power.reset()
        self.message = 'Paused while you drive'

    def step(self, now):
        """(left, right) PWM."""
        if self.error or self.calibration.done.is_set():
            return 0, 0
        try:
            wheels = self._wheels(now)
            if not any(wheels):
                self.power.reset()
                return 0, 0
            odom = self.calibration.motion.odom
            return self.power.step(wheels, (odom.v, odom.w), now)
        except RuntimeError as exc:
            self.error = str(exc)
            return 0, 0

    def _wheels(self, now):
        calibration, still = self.calibration, (0., 0.)
        motion, recorder, scan = calibration.motion, calibration.recorder, calibration.scan
        if calibration.lidar_lost or motion.problem or not motion.started or scan is None or now - scan.received > .6:
            if self.mover.job:
                self.pause()
            self.message = 'Waiting for the LiDAR'
            return still
        pose, speed = motion.odom.pose, (motion.odom.v, motion.odom.w)
        if self.mover.job:
            wheels = (self.search if self.searching else self.mover).step(pose, speed, scan.points, now)
            if wheels is not None:
                return wheels
            if not self.searching and self.last[0] == 'go':
                dx, dy = pose[0] - self.mover.origin[0], pose[1] - self.mover.origin[1]
                self.crossed = max(0., self.crossed + math.copysign(math.hypot(dx, dy), self.last[1]))
            else:
                self.crossed = 0.
            self.looking_since = now
            recorder.look, recorder.recorded_here = None, False
            return still
        self.looking_since = self.looking_since or now
        look = recorder.look
        if look is None and now - self.looking_since < LOOK_S + 3.:
            self.message = 'Looking for a tag'
            return still
        if not look:
            return self._no_tag(pose, scan.points, now)
        self.found, self.searching, self.lost, self.search.total = True, False, 0, 0.
        self._next_move(look, pose, scan.points, now)
        return still

    def _no_tag(self, pose, points, now):
        if self.found and self.last and self.lost < 1:
            # The last move turned the tag out of the picture: undo it.
            self.lost += 1
            self.message = 'Tag left the picture: going back'
            self._begin(self.last[0], -self.last[1], pose, now)
        else:
            self.searching = True
            self.message = f'Searching for a tag: turned {math.degrees(self.search.total):.0f} of 360 degrees'
            self.search.begin_turn(pose, points, now)
        return 0., 0.

    def _begin(self, kind, amount, pose, now):
        self.last = kind, amount
        self.mover.begin(kind, amount, pose, now)

    def _next_move(self, look, pose, points, now):
        kind = self.PLAN[self.index % len(self.PLAN)]
        self.index += 1
        self.message = f'Calibration move {len(self.calibration.recorder.stops)}'
        if kind == 'go':
            room = min(MOVE_M, front_room(points, self.cfg) - .35)
            if room >= .12:
                return self._begin('go', room, pose, now)
        elif kind == 'back' and self.crossed >= .12:
            return self._begin('go', -min(MOVE_M, self.crossed), pose, now)
        # Turning left moves the tag to the right in the picture.
        middle = np.mean([np.mean(np.asarray(c, float), axis=0)[0] for c in look.values()])
        bearing = math.atan((middle - 320.) / 565.)
        turn = self.aim - bearing
        self.aim = -self.aim
        if abs(turn) < math.radians(10):
            turn = self.aim - bearing
            self.aim = -self.aim
        self._begin('turn', max(-.7, min(.7, turn)), pose, now)
