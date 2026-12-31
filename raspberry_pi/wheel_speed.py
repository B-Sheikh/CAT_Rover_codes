"""Wheel speed to USB PWM, using measured speed to overcome static friction."""
from collections import deque
import math


class WheelsStuck(RuntimeError):
    pass


class WheelSpeedPwm:
    """Open-loop estimate plus an encoder integral for each side of the rover.

    A fixed speed-to-PWM scale gives about 30/255 at cruise, too little to start
    a loaded rover. The integral raises PWM until the encoders (AprilTag mission)
    or LiDAR scan matching (LiDAR mode) show the speed.
    """
    INTEGRAL_GAIN = 400.  # PWM per (m/s error) per second
    STALL_S = 3.
    PUSH_S = 1.             # not moving for this long: allow full power to break loose
    REVERSED_S = .6
    TURN_GAIN = .6          # share of the turning power per rad/s added per second of error
    TURN_SHARE = .8         # of the power that should be enough; the integral adds the rest
    REVERSED_LIDAR_S = 1.   # only about 7 scans a second, and noisier than encoders

    def __init__(self, cfg, sensor='encoders'):
        self.sensor = sensor
        self.track = cfg['track_width_m']
        self.max_speed = cfg['max_wheel_mps']
        self.floor = cfg['camera_drive_min_pwm']
        self.ceiling = cfg['camera_drive_max_pwm']
        # Extra power per side to drag the wheels round in a curve, per rad/s.
        self.turn_limit = cfg.get('turn_pwm_per_radps') or 0.
        # How the rover answers is learned while driving, from this first guess (rad/s per PWM).
        self.answer = [900. * 20 / self.turn_limit * self.TURN_SHARE, 900. * 20] if self.turn_limit else None
        self.response = self.TURN_SHARE / self.turn_limit if self.turn_limit else None
        self.usual = None           # (average power that was enough to drive, the speed it gave)
        self.reset()

    def reset(self):
        self.integral = [0., 0.]
        self.direction = [0, 0]
        self.stalled = [None, None]
        self.reversed = [None, None]
        self.last = None
        self.applied = deque(maxlen=12)     # (time, half the power difference)

    def step(self, wheels, measured_motion, now):
        if self.last is not None and now - self.last > .4:
            self.reset()  # stopped or interrupted: old power and stall timers no longer apply
        dt = 0. if self.last is None else max(0., min(.1, now - self.last))
        self.last = now
        v, w = measured_motion
        measured = v - w*self.track/2, v + w*self.track/2
        wheels = self._makeable(wheels, w, now)
        # Turning faster than asked drags the inside wheel back; that is not a wiring fault.
        asked = (wheels[1] - wheels[0]) / self.track
        overturning = asked * w > 0 and abs(w) > abs(asked)
        # Scan matching sees the rover, not the wheels: an inside wheel dragged back a little in
        # a curve is normal. A wrong motor direction drives or turns the rover itself the wrong way.
        ahead = sum(wheels) / 2
        wrong_way = (self.sensor == 'encoders' or ahead * v < 0 and abs(v) > .02
                     or asked * w < .3 * w * w)
        # Both sides forward: on the real floor a curve needs far more difference in power
        # than in speed. Without this it got a third of the turn asked (31 Dec 2026).
        curve = self.turn_limit > 0 and min(wheels) >= 0 < max(wheels)
        turn_pwm = min(self.turn_limit, self.TURN_SHARE / self.response) if curve else 0.
        output = []
        for side, (target, actual) in enumerate(zip(wheels, measured)):
            direction = (target > .005) - (target < -.005)
            if direction != self.direction[side]:
                self.direction[side] = direction
                self.integral[side] = 0.
                self.stalled[side] = self.reversed[side] = None
            if not direction:
                output.append(0)
                continue
            along = actual * direction
            base = self.floor + (self.ceiling - self.floor) * .35 * abs(target) / self.max_speed
            # Scan matching sometimes reads backwards for a moment; that must not call full power.
            seen = along if self.sensor == 'encoders' else max(0., along)
            self.integral[side] += self.INTEGRAL_GAIN * (abs(target) - seen) * dt
            if curve:
                outward = 1 if side else -1
                base = max(0., base + outward * turn_pwm * asked)
                self.integral[side] += outward * self.TURN_GAIN * turn_pwm * (asked - w) * dt
            stuck = self.stalled[side] is not None and now - self.stalled[side] > self.PUSH_S
            self.integral[side] = max(-base, min((255 if stuck else self.ceiling) - base, self.integral[side]))
            # The inside wheel of an arc may be asked to creep too slowly to break friction.
            self._watch(self.stalled, side, abs(target) > .03 and abs(along) < .01, self.STALL_S, now,
                        f'{self.sensor} show no movement. Check motor power, {"encoder wiring" if self.sensor == "encoders" else "traction"} and wheel power limits')
            self._watch(self.reversed, side, along < -.03 and not overturning and wrong_way,
                        self.REVERSED_S if self.sensor == 'encoders' else self.REVERSED_LIDAR_S, now,
                        ('encoders count backwards. Run scripts/commission.py encoders' if self.sensor == 'encoders'
                         else f'{self.sensor} show backwards movement. Check motor direction'))
            output.append(int(direction * round(base + self.integral[side])))
        if curve:
            output = self._within_reason(output, wheels, v, now)
            self.applied.append((now, (output[1] - output[0]) / 2, sum(output) / 2))
        else:
            self.applied.clear()
        return tuple(output)

    def _within_reason(self, output, wheels, v, now):
        """Between plain walls scan matching can miss that the rover moves at all. Do not answer
        with much more power than driving needed so far, unless it really stands still."""
        past = [power for t, _, power in self.applied if .2 <= now - t <= .5]
        if len(past) >= 4 and v >= max(.08, .8 * sum(wheels) / 2):
            power = sum(past) / len(past)
            old = self.usual or (power, v)
            self.usual = old[0] + .03 * (power - old[0]), old[1] + .03 * (v - old[1])
        stuck = any(t is not None and now - t > self.PUSH_S for t in self.stalled)
        if self.usual is None or stuck:
            return output
        # A faster command than those driven so far needs more in proportion.
        needed = self.usual[0] * max(1., sum(wheels) / 2 / self.usual[1])
        excess = sum(output) / 2 - max(100., 1.4 * needed)
        if excess <= 0:
            return output
        self.integral = [i - excess for i in self.integral]
        return [max(0, round(o - excess)) for o in output]

    def _makeable(self, wheels, w, now):
        """Slow a curve down until its outer side needs no more than nearly full power.

        Both sides slow down alike, so the curve stays the same. Otherwise it runs wide."""
        if not self.turn_limit or min(wheels) < 0 or max(wheels) <= 0:
            return wheels
        self._learn_turning(w, now)
        ahead, turn = sum(wheels) / 2, abs(wheels[1] - wheels[0]) / self.track
        drive = self.usual[0] / self.usual[1] * ahead if self.usual else ahead * self.ceiling / self.max_speed
        needed = drive + turn / self.response
        share = min(1., .94 * self.ceiling / needed)
        return tuple(v * share for v in wheels)

    def _learn_turning(self, w, now):
        """How much the rover turns per power difference; never less than the first guess says."""
        # The measured turning belongs to the power of about a third of a second ago.
        past = [power for t, power, _ in self.applied if .2 <= now - t <= .5]
        if len(past) >= 4:
            power = sum(past) / len(past)
            if abs(power) > 12:
                self.answer = [.99 * self.answer[0] + power * w, .99 * self.answer[1] + power * power]
        self.response = max(self.TURN_SHARE / self.turn_limit, self.answer[0] / self.answer[1])

    def _watch(self, timers, side, active, limit, now, message):
        if not active:
            timers[side] = None
        elif timers[side] is None:
            timers[side] = now
        elif now - timers[side] > limit:
            raise (WheelsStuck if 'no movement' in message else RuntimeError)(f'{("Left", "Right")[side]} wheels are commanded but {message}')
