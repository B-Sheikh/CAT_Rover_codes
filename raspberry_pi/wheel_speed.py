"""Wheel speed to USB PWM, using measured speed to overcome static friction."""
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
    REVERSED_LIDAR_S = 1.   # only about 7 scans a second, and noisier than encoders

    def __init__(self, cfg, sensor='encoders'):
        self.sensor = sensor
        self.track = cfg['track_width_m']
        self.max_speed = cfg['max_wheel_mps']
        self.floor = cfg['camera_drive_min_pwm']
        self.ceiling = cfg['camera_drive_max_pwm']
        self.reset()

    def reset(self):
        self.integral = [0., 0.]
        self.direction = [0, 0]
        self.stalled = [None, None]
        self.reversed = [None, None]
        self.last = None

    def step(self, wheels, measured_motion, now):
        if self.last is not None and now - self.last > .4:
            self.reset()  # stopped or interrupted: old power and stall timers no longer apply
        dt = 0. if self.last is None else max(0., min(.1, now - self.last))
        self.last = now
        v, w = measured_motion
        measured = v - w*self.track/2, v + w*self.track/2
        # Turning faster than asked drags the inside wheel back; that is not a wiring fault.
        asked = (wheels[1] - wheels[0]) / self.track
        overturning = asked * w > 0 and abs(w) > abs(asked)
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
            self.integral[side] += self.INTEGRAL_GAIN * (abs(target) - along) * dt
            stuck = self.stalled[side] is not None and now - self.stalled[side] > self.PUSH_S
            self.integral[side] = max(-base, min((255 if stuck else self.ceiling) - base, self.integral[side]))
            # The inside wheel of an arc may be asked to creep too slowly to break friction.
            self._watch(self.stalled, side, abs(target) > .03 and abs(along) < .01, self.STALL_S, now,
                        f'{self.sensor} show no movement. Check motor power, {"encoder wiring" if self.sensor == "encoders" else "traction"} and wheel power limits')
            self._watch(self.reversed, side, along < -.03 and not overturning,
                        self.REVERSED_S if self.sensor == 'encoders' else self.REVERSED_LIDAR_S, now,
                        ('encoders count backwards. Run scripts/commission.py encoders' if self.sensor == 'encoders'
                         else f'{self.sensor} show backwards movement. Check motor direction'))
            output.append(int(direction * round(base + self.integral[side])))
        return tuple(output)

    def _watch(self, timers, side, active, limit, now, message):
        if not active:
            timers[side] = None
        elif timers[side] is None:
            timers[side] = now
        elif now - timers[side] > limit:
            raise (WheelsStuck if 'no movement' in message else RuntimeError)(f'{("Left", "Right")[side]} wheels are commanded but {message}')
