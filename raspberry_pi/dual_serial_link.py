"""Route one controller API to two independently supervised USB ESP32 boards."""
from dataclasses import replace
import os
import threading
import time
from protocol import delta32
from serial_link import SerialLink

MAX_AGE = .25
# Both boards normally acknowledge within one 100 ms telemetry period. Must stay
# well below the 0.8 s arming limit so a wheel-only arm can still finish.
EXCAVATOR_ACK_S = .35
# Shorter wait once this board has already failed to answer on this connection.
EXCAVATOR_DEAF_ACK_S = .2
# The boards stop after 0.3 s without a command. Planning can hold up the control loop for
# longer now and then, so the last command is repeated, but only for this long: a control
# loop that has really stopped still stops the rover.
REPEAT_AFTER_S, REPEAT_UNTIL_S = .09, .5
REPEAT_ZERO_UNTIL_S = 3.    # "stand still" is safe to repeat for longer


class DualSerialLink:
    def __init__(self, wheel_port, excavator_port, *, link_factory=SerialLink, clock=time.monotonic, keep_alive=False):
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
        self.wheels_ready_at = None
        self.wheels_only = False
        self.excavator_answered = False
        self.excavator_deaf = False
        self.repeat = None          # (time, wheel epoch, arm epoch, wheel fields, arm fields)
        self.repeating = threading.Lock()
        if keep_alive:
            threading.Thread(target=self._keep_alive, daemon=True).start()

    def _keep_alive(self):
        while not self.closed and not self.failure:
            time.sleep(.04)
            self.repeat_last(self.clock())

    def repeat_last(self, now):
        with self.repeating:
            last = self.repeat
            if last is None:
                return
            moving = any(fields and any(fields.values()) for fields in last[3:])
            if not REPEAT_AFTER_S < now - last[0] < (REPEAT_UNTIL_S if moving else REPEAT_ZERO_UNTIL_S):
                return
            for link, epoch, fields in ((self.wheels, last[1], last[3]), (self.excavator, last[2], last[4])):
                packet = link.latest
                if fields is None or packet is None or packet.mode != 3 or packet.fault or packet.epoch != epoch:
                    continue
                try:
                    link.send_keyboard(packet, **fields)
                except (OSError, RuntimeError, ValueError):
                    pass        # the control loop reports a broken link

    def _forget_command(self):
        with self.repeating:    # waits for a repeat under way, so nothing follows a STOP
            self.repeat = None

    def stop_all(self):
        self._forget_command()
        self.requested_mode = 0
        # Issue neutral commands and STOP independently, including during mode changes.
        for link in (self.wheels, self.excavator):
            packet = link.latest
            if packet is None:
                continue
            try:
                if packet.mode == 3:
                    link.send_keyboard(packet)
                elif packet.mode == 2:
                    link.send(packet)
            except (OSError, RuntimeError):
                pass
            try:
                link.request_mode(packet, 0)
            except (OSError, RuntimeError):
                pass  # Each firmware watchdog remains the fallback.

    def _fail(self, message):
        self.failure = str(message)
        self.stop_all()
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
                names = {1: 'emergency stop', 2: 'switched to STOP', 4: 'setup fault', 8: 'no command for 0.3 s', 16: 'encoder fault'}
                why = '; '.join(f'{name}: ' + (', '.join(text for bit, text in names.items() if p.fault & bit)
                                               or f'mode {p.mode}') for name, p in (('wheels', w), ('excavator', a))
                                if p.fault or p.mode != 3)
                self._fail(f'An ESP32 faulted or radio took over; both controllers stopped ({why})')
        signature = (w.epoch, a.epoch)
        if self.signature != signature:
            self.generation = (self.generation + 1) & 0xffffffff
            self.signature = signature
        self.previous = pair
        self.excavator_answered |= a.mode == 3
        self.excavator_deaf &= a.mode != 3
        # A role-2 board that still reports STOP long after role 1 entered KEYBOARD
        # is not receiving USB commands. Its outputs are off and its encoder/IMU
        # telemetry is still good, so continue with wheels only.
        if self.requested_mode == 3 and w.mode == 3 and a.mode == 0 and a.fault in (0, 2):
            if self.wheels_ready_at is None:
                self.wheels_ready_at = now
            elif now - self.wheels_ready_at >= (EXCAVATOR_DEAF_ACK_S if self.excavator_deaf else EXCAVATOR_ACK_S):
                self.wheels_only = self.excavator_deaf = True
        elif w.mode != 3 or a.mode == 3:
            self.wheels_ready_at = None
            if w.mode == 3 or self.requested_mode == 3:
                self.wheels_only = False
        if self.wheels_only and w.mode == 3 and a.implements_armed:
            self._fail('Excavator reports armed while it is not accepting commands; both controllers stopped')
        degraded = self.wheels_only and w.mode == 3
        # During staggered mode acknowledgements expose STOP until both are ready.
        mode = w.mode if w.mode == a.mode or degraded else (2 if w.mode == 2 and a.mode == 0 else
                                                 2 if w.mode == 2 and a.mode == 3 else 0)
        # Wheel encoders are wired to role 2; wheel motor outputs remain on role 1.
        self.latest = replace(w, ms=a.ms, counts=a.counts, epoch=self.generation, mode=mode,
                              fault=w.fault if degraded else w.fault | a.fault,
                              received=a.received,
                              implements_enabled=a.implements_enabled and not self.wheels_only,
                              implements_armed=a.implements_armed,
                              implement_limits=a.implement_limits,
                              boom_output_pwm=a.boom_output_pwm, bucket_output_pwm=a.bucket_output_pwm,
                              imu_yaw_rate_radps=a.imu_yaw_rate_radps,imu_valid=a.imu_valid,
                              imu_age_ms=a.imu_age_ms,
                              controller_role=0)
        return self.latest

    def _packets(self, packet, mode_request=None):
        previous, latest = self.previous, self.latest
        current = self.get()
        expected = {3: (3, 3), 4: (2, 3)}.get(mode_request)
        if (expected and (mode_request != 3 or latest is not None and latest.mode == 0)
                and mode_request == self.requested_mode and latest is not None
                and packet.epoch == latest.epoch and current is not None
                and all(
                    (new.epoch == old.epoch and new.mode == old.mode
                     and (new.fault == 0 or new.mode == 0 and new.fault == 2))
                    or (old.mode == 0 and new.mode == mode and not new.fault
                        and delta32(new.epoch, old.epoch) == 1)
                    for old, new, mode in zip(previous, self.previous, expected))):
            # Only accept the exact expected staggered acknowledgement.
            return self.previous
        if current is None or packet.epoch != current.epoch:
            self._fail('Controller state changed before USB command; stopped both boards')
        return self.previous

    def request_mode(self, packet, mode):
        if mode not in (0, 1, 2, 3):
            raise ValueError('Invalid mode')
        self._forget_command()
        w, a = self._packets(packet, mode_request=mode)
        try:
            self.requested_mode = mode
            if mode == 3 and w.mode == 3:
                # Feed the 300 ms wheel watchdog while role 2 acknowledges.
                self.wheels.send_keyboard(w)
            else:
                self.wheels.request_mode(w, mode)
            self.excavator.request_mode(a, 0 if mode == 2 else mode)
        except Exception as exc:
            self._fail(exc)

    def request_competition_mode(self, packet):
        """Request wheel AUTO and role-2 USB control for tag-assisted navigation."""
        w, a = self._packets(packet, mode_request=4)
        try:
            self.requested_mode = 4
            if w.mode != 2:
                self.wheels.request_mode(w, 2)
            if a.mode != 3:
                self.excavator.request_mode(a, 3)
            else:
                self.excavator.send_keyboard(a)
        except Exception as exc:
            self._fail(exc)

    def send_competition(self, packet, left_mps, right_mps, *, boom=0, bucket=0, implements=False):
        w, a = self._packets(packet)
        if w.mode != 2 or a.mode != 3:
            self._fail('Camera navigation requires wheel AUTO and role-2 USB modes')
        if implements and (left_mps or right_mps or w.wheel_output_pwm != (0, 0, 0, 0)):
            self._fail('Wheel outputs must be verified zero before enabling autonomous implements')
        if (left_mps or right_mps) and (a.implements_armed or a.boom_output_pwm or a.bucket_output_pwm):
            self._fail('Excavator must be stopped and disarmed before driving')
        try:
            self.wheels.send(w, left_mps, right_mps)
            self.excavator.send_keyboard(a, boom=boom, bucket=bucket, implements=implements)
        except Exception as exc:
            self._fail(exc)

    def send_keyboard(self, packet, left=0, right=0, boom=0, bucket=0, implements=False):
        w, a = self._packets(packet)
        degraded = self.wheels_only and w.mode == 3 and a.mode == 0
        if w.mode != 3 or (a.mode != 3 and not degraded):
            self._fail('Both controllers must acknowledge keyboard mode')
        if degraded and (boom or bucket or implements):
            self._fail('Excavator board is not accepting USB commands')
        self._forget_command()
        try:
            # Each board receives only the fields it owns, with its own clock/epoch.
            self.wheels.send_keyboard(w, left, right)
            if degraded:
                return
            self.excavator.send_keyboard(a, 0, 0, boom, bucket, implements)
            with self.repeating:
                self.repeat = (self.clock(), w.epoch, a.epoch, {'left': left, 'right': right},
                               None if degraded else {'boom': boom, 'bucket': bucket, 'implements': implements})
        except Exception as exc:
            self._fail(exc)

    def send(self, packet, left_mps=0, right_mps=0):
        w, a = self._packets(packet)
        try:
            self.excavator.request_mode(a, 0)
            self.wheels.send(w, left_mps, right_mps)
        except Exception as exc:
            self._fail(exc)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.stop_all()
        try:
            self.wheels.close()
        finally:
            self.excavator.close()
