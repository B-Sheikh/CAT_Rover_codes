"""Route one controller API to two independently supervised USB ESP32 boards."""
from dataclasses import replace
import os
import time
from protocol import delta32
from serial_link import SerialLink

MAX_AGE = .25


class DualSerialLink:
    def __init__(self, wheel_port, excavator_port, *, link_factory=SerialLink, clock=time.monotonic):
        if not wheel_port or not excavator_port or os.path.realpath(wheel_port) == os.path.realpath(excavator_port):
            raise ValueError('Two distinct wheel/excavator USB ports are required')
        self.clock = clock
        self.wheels = link_factory(wheel_port)
        try:
            self.excavator = link_factory(excavator_port)
        except Exception:
            self.wheels.close()
            raise
        self.previous = None
        self.latest = None
        self.failure = None
        self.closed = False
        self.generation = 0
        self.signature = None
        self.requested_mode = None

    def _stop(self):
        # Attempt each board independently, even if the other USB write fails.
        for link in (self.wheels, self.excavator):
            try:
                packet = link.latest
                if packet:
                    if packet.mode == 3:
                        link.send_keyboard(packet)
                    link.request_mode(packet, 0)
            except Exception:
                pass # local 300 ms firmware watchdog remains the fallback

    def _fail(self, message):
        self.failure = str(message)
        self._stop()
        raise RuntimeError(self.failure)

    def get(self):
        if self.failure:
            raise RuntimeError(self.failure)
        try:
            pair = (self.wheels.get(), self.excavator.get())
        except Exception as exc:
            self._fail(exc)
        if any(p is None for p in pair):
            if self.previous:
                self._fail('One ESP32 stopped providing telemetry')
            return None
        now = self.clock()
        for role, packet in enumerate(pair, 1):
            if packet.controller_role != role:
                self._fail(f'USB role mismatch: expected {role}, received {packet.controller_role}; check ports/firmware')
            if not 0 <= now - packet.received <= MAX_AGE:
                self._fail(f'ESP32 role {role} telemetry lost; both controllers stopped')
        if self.previous:
            for old, packet in zip(self.previous, pair):
                if delta32(packet.ms, old.ms) < 0:
                    self._fail('An ESP32 restarted; both controllers stopped')
        w, a = pair
        # A valid receiver STOP/disarm on either board terminates keyboard control.
        if self.requested_mode in (None, 3) and self.previous and any(p.mode == 3 for p in self.previous):
            if any((p.fault or p.mode == 1 or old.mode == 3 and p.mode != 3)
                   and not (self.requested_mode == 3 and old.mode == p.mode == 0 and p.fault == 2)
                   for old, p in zip(self.previous, pair)):
                self._fail('An ESP32 faulted or radio took over; both controllers stopped')
        signature = (w.epoch, a.epoch)
        if self.signature != signature:
            self.generation = (self.generation + 1) & 0xffffffff
            self.signature = signature
        self.previous = pair
        # During staggered mode acknowledgements expose STOP until both are ready.
        mode = w.mode if w.mode == a.mode else (2 if w.mode == 2 and a.mode == 0 else 0)
        # Role 2 owns the quadrature counters. Keep its clock paired with those
        # counts; role 1 still supplies wheel outputs and the IMU sample.
        self.latest = replace(w, ms=a.ms, counts=a.counts, epoch=self.generation,
                              mode=mode, fault=w.fault | a.fault,
                              received=a.received,
                              implements_enabled=a.implements_enabled,
                              implements_armed=a.implements_armed,
                              implement_limits=a.implement_limits,
                              boom_output_pwm=a.boom_output_pwm, bucket_output_pwm=a.bucket_output_pwm,
                              hx711_raw=a.hx711_raw,hx711_valid=a.hx711_valid,
                              hx711_samples=a.hx711_samples,hx711_noise_raw=a.hx711_noise_raw,
                              hx711_age_ms=a.hx711_age_ms,
                              controller_role=0)
        return self.latest

    def _packets(self, packet, mode_request=None):
        previous, latest = self.previous, self.latest
        current = self.get()
        if (mode_request == self.requested_mode == 3 and latest is not None
                and packet.epoch == latest.epoch and latest.mode == 0 and current is not None
                and all(
                    (new.epoch == old.epoch and new.mode == old.mode
                     and (new.fault == 0 or new.mode == 0 and new.fault == 2))
                    or (old.mode == 0 and new.mode == 3 and not new.fault
                        and delta32(new.epoch, old.epoch) == 1)
                    for old, new in zip(previous, self.previous))):
            # A board acknowledged our pending arm between the read and write.
            # Repeat only the mode request, using each board's fresh epoch.
            return self.previous
        if current is None or packet.epoch != current.epoch:
            self._fail('Controller state changed before USB command; stopped both boards')
        return self.previous

    def request_mode(self, packet, mode):
        if mode not in (0, 1, 2, 3):
            raise ValueError('Invalid mode')
        w, a = self._packets(packet, mode_request=mode)
        try:
            self.requested_mode = mode
            self.wheels.request_mode(w, mode)
            self.excavator.request_mode(a, 0 if mode == 2 else mode)
        except Exception as exc:
            self._fail(exc)

    def request_competition_mode(self, packet):
        """Arm wheel AUTO and excavator USB control as separate board modes."""
        w, a = self._packets(packet)
        try:
            self.requested_mode = 3
            self.wheels.request_mode(w, 2)
            self.excavator.request_mode(a, 3)
        except Exception as exc:
            self._fail(exc)

    def send_keyboard(self, packet, left=0, right=0, boom=0, bucket=0, implements=False):
        w, a = self._packets(packet)
        if w.mode != 3 or a.mode != 3:
            self._fail('Both controllers must acknowledge keyboard mode')
        try:
            # Each board receives only the fields it owns, with its own clock/epoch.
            self.wheels.send_keyboard(w, left, right)
            self.excavator.send_keyboard(a, 0, 0, boom, bucket, implements)
        except Exception as exc:
            self._fail(exc)

    def send(self, packet, left_mps=0, right_mps=0):
        w, a = self._packets(packet)
        try:
            self.excavator.request_mode(a, 0)
            self.wheels.send(w, left_mps, right_mps)
        except Exception as exc:
            self._fail(exc)

    def send_competition(self, packet, left_mps, right_mps, boom, bucket):
        """Send closed-loop wheel speeds and bounded USB actuator PWM."""
        w, a = self._packets(packet)
        if w.mode != 2 or a.mode != 3:
            self._fail('Competition commands require wheel AUTO and excavator USB modes')
        if any(type(v) not in (int,float) for v in (left_mps,right_mps)):
            self._fail('Wheel speed command is not numeric')
        if any(type(v) is not int or abs(v)>255 for v in (boom,bucket)):
            self._fail('Excavator command outside +/-255 PWM')
        try:
            self.wheels.send(w,left_mps,right_mps)
            if (boom or bucket) and not a.implements_armed:
                # Firmware requires an explicit neutral arm transition before
                # accepting any nonzero implement command.
                self.excavator.send_keyboard(a,0,0,0,0,True)
            else:
                self.excavator.send_keyboard(a,0,0,boom,bucket,bool(boom or bucket))
        except Exception as exc:
            self._fail(exc)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self._stop()
        try:
            self.wheels.close()
        finally:
            self.excavator.close()
