"""Browser keyboard and LiDAR navigation over USB to one S3 or separate wheel/excavator ESP32 boards."""
import argparse
import json
import os
from contextlib import ExitStack
from pathlib import Path
import signal
import threading
import time

from dashboard import Dashboard
from protocol import delta32
from serial_link import SerialLink, controller_link


# Browser hold-to-run deadline. 0.25 s left no room for one slow poll in a real
# browser on this Pi and disarmed the rover by itself. Released keys still stop
# at once, and the 0.30 s ESP32 USB watchdog is unchanged.
INPUT_TIMEOUT = 0.45
TELEMETRY_TIMEOUT = 0.25
EXCAVATOR_DEAF = ('Excavator ESP32 sends telemetry but does not accept USB commands; wheels only. '
                  'Remove anything wired to its RX0/GPIO3 pin, then try another USB cable or board.')


def pivot_mix(keys, effort):
    if not ('q' in keys or 'e' in keys):return None
    if 'w' in keys or 's' in keys:return (0,0)
    turn=int('e' in keys)-int('q' in keys)
    return turn*effort,-turn*effort


def mix(keys, effort, turn_effort=None):
    """Forward/reverse plus steering, normalized to bounded PWM effort."""
    pivot=pivot_mix(keys,effort)
    if pivot is not None:return pivot
    throttle = int('w' in keys) - int('s' in keys)
    turn = int('d' in keys) - int('a' in keys)
    steering = effort if turn_effort is None else min(effort, turn_effort)
    left, right = throttle*effort + turn*steering, throttle*effort - turn*steering
    scale = max(1., abs(left)/effort, abs(right)/effort)
    return round(left / scale), round(right / scale)


def arc_mix(keys, effort, turn_effort):
    """Rolling differential arcs with a powered inside side."""
    pivot=pivot_mix(keys,effort)
    if pivot is not None:return pivot
    turn = int('d' in keys)-int('a' in keys)
    throttle = int('w' in keys)-int('s' in keys)
    if 'w' in keys and 's' in keys:
        return 0, 0
    if not throttle:
        if not turn:
            return 0, 0
        throttle = 1
    inside = max(round(.3*effort), effort-turn_effort)
    if not turn:
        return throttle*effort, throttle*effort
    # Reverse arcs retain the same requested chassis yaw direction.
    left, right = (effort, inside) if turn*throttle > 0 else (inside, effort)
    return throttle*left, throttle*right


def forward_mix(keys, wheels):
    """Reverse is unavailable: S stops, and Q/E swing around the stopped side."""
    return (0, 0) if 's' in keys else tuple(max(0, value) for value in wheels)


class KeyboardControl:
    forward_only = False
    keyboard_reverse = False  # keys use reverse normally even while autonomy is forward-only

    def __init__(self, effort=200, boom_effort=255, bucket_effort=255, auto_arm=False, turn_effort=None, arc_steering=False):
        self.lock = threading.RLock()
        self.effort = effort
        self.turn_effort = turn_effort
        self.arc_steering = arc_steering
        self.shaped_wheels = (0., 0.)
        self.shaped_at = None
        self.boom_effort = boom_effort
        self.bucket_effort = bucket_effort
        self.implements_armed = self.implements_ready = False
        self.implements_armed_at = 0.
        self.owner = None
        self.sequences = {}
        self.keys = set()
        self.pilot = None           # drives while armed and no key is held (calibration only)
        self.armed = False
        self.ready = False
        self.last_input = 0.
        self.armed_at = 0.
        self.epoch = None
        self.last_packet = None
        self.packet = None
        self.link = None
        self.error = 'Disarmed. Check wiring, then click Arm with all keys released.'
        self.auto_arm=auto_arm
        self.startup_pending=auto_arm

    @property
    def keys_forward_only(self):
        return self.forward_only and not self.keyboard_reverse

    def disarm(self, reason):
        with self.lock:
            self.armed = self.ready = False
            self.implements_armed = self.implements_ready = False
            self.keys.clear()
            self.owner = None
            self.epoch = None
            self.shaped_wheels = (0., 0.)
            self.shaped_at = None
            self.startup_pending=self.auto_arm
            self.error = reason

    def accept(self, data):
        """Replace current state. Never queue drive actions for later execution."""
        now = time.monotonic()
        with self.lock:
            if not isinstance(data, dict):
                raise ValueError('Expected an input object')
            op, session, seq, stamp = (data.get(k) for k in ('op', 'session', 'seq', 'stamp'))
            keys = data.get('keys')
            if (op not in ('arm', 'state', 'stop', 'arm_implements', 'disarm_implements') or not isinstance(session, str)
                    or not 1 <= len(session) <= 64 or type(seq) is not int or not 0 <= seq <= 0xffffffff
                    or type(stamp) not in (int, float) or not 0 <= now - stamp <= INPUT_TIMEOUT
                    or not isinstance(keys, list) or len(keys) > 10
                    or any(type(k) is not str or k not in ('w', 'a', 's', 'd', 'q', 'e', 'i', 'k', 'j', 'l') for k in keys)):
                raise ValueError('Invalid or expired keyboard input')
            if seq <= self.sequences.get(session, -1):
                raise ValueError('Out-of-order keyboard input')
            if session not in self.sequences and len(self.sequences) >= 128:
                raise ValueError('Too many browser sessions; restart the application')
            self.sequences[session] = seq
            if op == 'stop':
                self.disarm('Stopped by operator. Release keys and Arm to drive again.')
                return
            handoff=self.owner=='__startup__' and op=='arm' and not keys and self.ready
            if self.owner is not None and self.owner != session and not handoff:
                raise ValueError('Another browser tab owns control')
            if op == 'arm':
                if (self.armed and not handoff) or keys:
                    raise ValueError('Release all keys before arming')
                pkt = self.packet
                if pkt is None or now - pkt.received > TELEMETRY_TIMEOUT:
                    raise ValueError('No fresh ESP32 telemetry')
                if pkt.fault & 4:
                    raise ValueError('Set HARDWARE_CONFIRMED after wiring checks, then upload the matching firmware')
                if pkt.mode in (1, 2):
                    raise ValueError('Stop radio/AUTO drive before selecting keyboard')
                self.armed = True
                self.owner = session
                self.armed_at = now
                self.error = ''
            if op in ('arm_implements', 'disarm_implements'):
                if not self.armed or not self.ready or self.owner != session:
                    raise ValueError('Arm keyboard and wait for KEYBOARD mode first')
                if op == 'arm_implements':
                    pkt = self.packet
                    if keys or self.implements_armed:
                        raise ValueError('Release all keys before arming excavator')
                    if pkt is None or now - pkt.received > TELEMETRY_TIMEOUT or not pkt.implements_enabled:
                        raise ValueError(EXCAVATOR_DEAF if getattr(self.link, 'wheels_only', False)
                                         else 'Excavator firmware not enabled or telemetry stale')
                    self.implements_armed = True
                    self.implements_ready = False
                    self.implements_armed_at = now
                else:
                    self.implements_armed = self.implements_ready = False
            if self.armed and self.owner == session:
                self.keys = set(keys)
                self.last_input = now

    def tick(self, link, pkt, now):
        with self.lock:
            self.packet = pkt
            self.link = link
            fresh = pkt is not None and now - pkt.received <= TELEMETRY_TIMEOUT
            if self.startup_pending and fresh and pkt.mode==0 and not pkt.fault & ~2:
                self.startup_pending=False
                self.armed=True;self.owner='__startup__';self.armed_at=now;self.error=''
            if self.armed and self.owner=='__startup__':
                self.keys.clear();self.last_input=now
                if self.ready and pkt and pkt.implements_enabled and not self.implements_armed:
                    self.implements_armed=True;self.implements_armed_at=now
            if self.armed:
                if not fresh:
                    self.disarm('USB telemetry lost. Re-arm after the connection recovers.')
                elif self.last_packet and (delta32(pkt.ms, self.last_packet.ms) < 0):
                    self.disarm('ESP32 restarted. Re-arm explicitly.')
                elif now - self.last_input > INPUT_TIMEOUT:
                    self.disarm('Keyboard heartbeat lost. Release keys and re-arm.')
                elif self.ready and (pkt.mode != 3 or pkt.epoch != self.epoch or pkt.fault):
                    self.disarm('Controller left keyboard mode or reported a fault. Re-arm explicitly.')
                elif not self.ready and now - self.armed_at > 0.8:
                    self.disarm('Keyboard mode rejected. Check firmware flags and physical radio switches.')
            if self.armed and self.implements_armed and fresh:
                if not pkt.implements_enabled or (self.implements_ready and not pkt.implements_armed):
                    self.disarm('Excavator controller disarmed. Release keys and re-arm.')
                elif not self.implements_ready and now - self.implements_armed_at > 0.8:
                    self.disarm('Excavator arming timed out. Release keys and re-arm.')
                elif pkt.implements_armed:
                    self.implements_ready = True
            self.last_packet = pkt
            left = right = boom = bucket = 0
            if fresh:
                if not self.armed:
                    # A zero K frame stops immediately; R0 leaves keyboard mode.
                    if pkt.mode == 3:
                        link.send_keyboard(pkt)
                    # Do not issue persistent holds while an operator uses radio MANUAL.
                    if pkt.mode != 1:
                        link.request_mode(pkt, 0)
                elif pkt.mode != 3:
                    link.request_mode(pkt, 3)
                else:
                    if not self.ready:
                        self.epoch = pkt.epoch
                        self.ready = True
                        self.zero_until = now + 0.15
                    if now >= self.zero_until:
                        if self.arc_steering:
                            target = arc_mix(self.keys, self.effort, self.turn_effort or self.effort)
                            if self.keys_forward_only:
                                target = forward_mix(self.keys, target)
                            dt = .05 if self.shaped_at is None else max(0., min(.1, now-self.shaped_at))
                            # A forward-only swing never passes through reverse: no neutral stop.
                            if (not self.keys_forward_only and ('q' in self.keys or 'e' in self.keys)
                                    and abs(sum(self.shaped_wheels))>1e-6):
                                # Neutral transition before starting a pivot.
                                self.shaped_wheels=(0.,0.)
                            elif target == (0, 0):
                                self.shaped_wheels = (0., 0.)
                            else:
                                # Stop before reversal; never ramp through a stale direction.
                                self.shaped_wheels = tuple(
                                    0. if old*new < 0 else old+max(-600*dt, min(600*dt,new-old))
                                    for old,new in zip(self.shaped_wheels,target))
                            self.shaped_at = now
                            left,right = map(round,self.shaped_wheels)
                        else:
                            left, right = mix(self.keys, self.effort, self.turn_effort)
                            if self.keys_forward_only:
                                left, right = forward_mix(self.keys, (left, right))
                    if self.pilot:
                        # Self-driving calibration. Any held key takes over; losing the page disarms.
                        if self.keys or self.implements_armed or now < self.zero_until + 2.:
                            self.pilot.pause()
                        else:
                            left, right = self.pilot.step(now)
                    if self.implements_armed:
                        if not self.implements_ready:
                            left = right = 0  # neutral excavator arming handshake
                        elif now >= self.zero_until:
                            boom = (int('i' in self.keys) - int('k' in self.keys)) * self.boom_effort
                            bucket = (int('j' in self.keys) - int('l' in self.keys)) * self.bucket_effort
                        link.send_keyboard(pkt, left, right, boom, bucket, True)
                    else:
                        link.send_keyboard(pkt, left, right)
            return {'state': 'DRIVING' if self.ready else 'ARMING' if self.armed else 'DISARMED',
                    'armed': self.armed, 'ready': self.ready, 'error': self.error,
                    'startup_armed': self.armed and self.owner=='__startup__',
                    'mode_name': ('STOP', 'MANUAL', 'AUTO', 'KEYBOARD')[pkt.mode] if pkt else 'UNKNOWN',
                    'fault': pkt.fault if pkt else None, 'telemetry_fresh': fresh,
                    'keys': sorted(self.keys), 'wheel_pwm': [left, right], 'effort': self.effort,
                    'forward_only': self.forward_only, 'keyboard_reverse': not self.keys_forward_only,
                    'reverse_refused': self.keys_forward_only and 's' in self.keys,
                    'rc': list(pkt.rc) if pkt else None,
                    'counts': list(pkt.counts) if pkt else None,
                    'imu_valid': bool(fresh and pkt.imu_valid) if pkt else False,
                    'imu_yaw_rate_radps': pkt.imu_yaw_rate_radps if fresh else None,
                    'imu_age_ms': pkt.imu_age_ms if fresh else None,
                    'wheel_output_pwm': pkt.wheel_output_pwm if fresh else None,
                    'front_enable_bits': pkt.front_enable_bits if fresh else None,
                    'implements_enabled': pkt.implements_enabled if fresh else False,
                    'implements_armed': self.implements_armed,
                    'implements_ready': self.implements_ready,
                    'implement_limits': pkt.implement_limits if fresh else 0,
                    'boom_command': boom, 'bucket_command': bucket,
                    'boom_output_pwm': pkt.boom_output_pwm if fresh else None,
                    'bucket_output_pwm': pkt.bucket_output_pwm if fresh else None,
                    'excavator_error': EXCAVATOR_DEAF if getattr(link, 'wheels_only', False) else '',
                    'boom_effort': self.boom_effort, 'bucket_effort': self.bucket_effort}


class KeyLog:
    """One log line per key hold: what was sent and what the wheel ESP32 put on its pins."""
    def __init__(self, write=lambda text: print(text, flush=True)):
        self.write, self.keys, self.arm_keys = write, [], []

    def update(self, status, now):
        self._excavator(status, now)
        keys = [k for k in status.get('keys') or [] if k in 'wasdqe'] if status.get('ready') else []
        if keys != self.keys:
            if self.keys:
                self.write(f"Key {'+'.join(self.keys).upper()} {now-self.since:.1f} s: sent L/R {self.sent}, "
                           f"ESP32 output FL/RL/FR/RR {self.output}"
                           + (f", ended by: {status['error']}" if status.get('error') else ''))
            self.keys, self.since = keys, now
            self.sent, self.output = [0, 0], [0]*4
        if keys:
            larger = lambda old, new: [b if abs(b) > abs(a) else a for a, b in zip(old, new)]
            self.sent = larger(self.sent, status.get('wheel_pwm') or [0, 0])
            # Latest, not largest: the first readings still show the previous key.
            self.output = list(status.get('wheel_output_pwm') or [0]*4)

    def _excavator(self, status, now):
        """Shows whether a dead boom or bucket key stopped in software or after the ESP32's pins."""
        keys = [k for k in status.get('keys') or [] if k in 'ikjl']
        if keys != self.arm_keys:
            if self.arm_keys:
                self.write(f"Key {'+'.join(self.arm_keys).upper()} {now-self.arm_since:.1f} s: "
                           + ('' if self.arm_ready else 'EXCAVATOR NOT ARMED, ') +
                           f"sent boom/bucket {self.arm_sent}, ESP32 output {self.arm_output}"
                           + (f", limit bits {self.arm_limits}" if self.arm_limits else '')
                           + (f", ended by: {status['error']}" if status.get('error') else ''))
            self.arm_keys, self.arm_since = keys, now
            self.arm_sent, self.arm_output, self.arm_ready, self.arm_limits = [0, 0], [0, 0], False, 0
        if keys:
            self.arm_ready |= bool(status.get('implements_ready'))
            self.arm_limits |= status.get('implement_limits') or 0
            self.arm_sent = [status.get('boom_command') or 0, status.get('bucket_command') or 0]
            self.arm_output = [status.get('boom_output_pwm') or 0, status.get('bucket_output_pwm') or 0]


def default_port():
    devices = sorted(Path('/dev/serial/by-id').glob('*Espressif*'))
    return str(devices[0]) if len(devices) == 1 else '/dev/ttyACM0'


def controller_port(device, config_path):
    if device:
        return device
    try:
        configured = json.loads(Path(config_path).read_text()).get('controller_port')
        if isinstance(configured, str) and configured and 'REPLACE_WITH' not in configured:
            return configured
    except (OSError, ValueError, AttributeError):
        pass
    return default_port()


def startup_telemetry(link):
    """Recover an S3 that enumerated at Pi boot but has not started telemetry."""
    if hasattr(link, 'wheels'):
        deadline=time.monotonic()+6.
        while time.monotonic()<deadline:
            if link.get() is not None:return
            time.sleep(.05)
        raise RuntimeError('Both ESP32 roles must provide fresh telemetry before arming')
    for attempt in range(2):
        deadline=time.monotonic()+(2. if attempt==0 else 3.)
        while time.monotonic()<deadline:
            pkt=link.get()
            if pkt is not None and 0<=time.monotonic()-pkt.received<=TELEMETRY_TIMEOUT:return
            time.sleep(.05)
        if attempt==0:
            print('ESP32 has no telemetry; resetting native USB controller before arming.',flush=True)
            link.ser.dtr=False;link.ser.rts=True;time.sleep(.1);link.ser.rts=False
    raise RuntimeError('ESP32 did not produce telemetry after startup reset')


def read_packet(link, start):
    """Newest telemetry and the time to judge it by.

    The reader thread runs on its own, so a packet can arrive after this cycle began.
    That packet is newer than `start`, not stale."""
    pkt = link.get()
    if pkt is None:
        return None, start
    now = max(start, pkt.received)
    if now-pkt.received > TELEMETRY_TIMEOUT or now-start > 1.:
        raise RuntimeError('ESP32 telemetry is stale; stopped and reconnecting USB')
    return pkt, now


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--device', help='ESP32 USB path; overrides controller_port in the configuration')
    parser.add_argument('--config', default=str(Path(__file__).with_name('config.json')),
                        help='Shared Pi configuration for the Autonomous tab')
    parser.add_argument('--auto-arm', action='store_true', help='Maintain neutral armed wheel/excavator readiness until the process is stopped')
    parser.add_argument('--port', type=int, default=8080, help='Loopback browser port')
    parser.add_argument('--effort', type=int, default=200, help='Open-loop wheel PWM, 1..255 (default 200)')
    parser.add_argument('--boom-effort', type=int, default=255, help='Boom PWM 1..255, default 255 (full power)')
    parser.add_argument('--bucket-effort', type=int, default=255, help='Bucket PWM 1..255, default 255 (full power)')
    parser.add_argument('--turn-effort', type=int, help='Keyboard steering PWM, 1..wheel effort; defaults to wheel effort')
    parser.add_argument('--arc-steering', action='store_true', help='Rolling arcs with gradual effort changes; A/D alone roll forward')
    args = parser.parse_args()
    if not 1 <= args.effort <= 255:
        parser.error('--effort must be 1..255')
    if args.turn_effort is not None and not 1 <= args.turn_effort <= args.effort:
        parser.error('--turn-effort must be 1..wheel effort')
    if not 1 <= args.boom_effort <= 255 or not 1 <= args.bucket_effort <= 255:
        parser.error('Require --boom-effort 1..255 and --bucket-effort 1..255')
    args.device = controller_port(args.device, args.config)
    from config import load_config
    connection_config = load_config(args.config)
    connection_config['controller_port'] = args.device
    configured = dict(connection_config)
    reopened = False
    def open_link():
        """Find the boards again on every attempt, so cables and boards can be swapped."""
        nonlocal connection_config, reopened
        if (control.camera_active and configured['controller_layout'] == 'dual' and not reopened
                and all(os.path.exists(connection_config[k]) for k in ('controller_port', 'excavator_port'))):
            # During a mission try the same ports first: identifying all devices takes 20 s.
            reopened = True
            return controller_link(connection_config, single_factory=SerialLink)
        reopened = False
        if configured['controller_layout'] == 'dual':
            from usb_roles import KEYS, apply_ports, detect
            found = detect()
            connection_config = apply_ports(configured, found)
            control.set_ports({key: connection_config[key] for key in KEYS.values()}, found)
            print('USB devices: ' + (', '.join(f'{role} = {port}' for role, port in found.items()) or 'none identified'), flush=True)
            if 'wheels' not in found:
                raise OSError('wheels ESP32 not found on any USB port')
            if 'excavator' not in found:
                # Wheels stay usable; Rescan USB picks the excavator up again.
                return SerialLink(connection_config['controller_port'])
        return controller_link(connection_config, single_factory=SerialLink)
    running = True
    def stop(*_):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    from autonomy_web import RoverControl
    control = RoverControl(KeyboardControl(args.effort, args.boom_effort, args.bucket_effort, auto_arm=args.auto_arm, turn_effort=args.turn_effort, arc_steering=args.arc_steering), args.config)
    control.keyboard.forward_only = connection_config['forward_only']
    control.keyboard.keyboard_reverse = connection_config['keyboard_reverse']
    with ExitStack() as stack:
        link = None
        controller_error = ''
        reconnect_delay = .5
        reconnect_at = 0.
        link_opened_at = 0.
        last_telemetry_at = 0.
        ports_checked_at = 0.
        logged_error = ''
        key_log = KeyLog()
        from usb_roles import serial_ports
        try:
            link = open_link()
            link_opened_at = last_telemetry_at = time.monotonic()
        except (OSError, ImportError) as exc:
            controller_error = f'ESP32 unavailable: {exc}. Mapping remains available; retrying USB connection, arm remains disabled.'
            reconnect_at = time.monotonic() + reconnect_delay
            print(controller_error, flush=True)
        if args.auto_arm and link is None:
            raise RuntimeError(controller_error)
        if args.auto_arm:startup_telemetry(link)
        controller_started=time.monotonic()
        stack.callback(control.close)
        dashboard = Dashboard(args.port, page_name='keyboard.html', input_handler=control.accept,
                              image_provider=control.camera_image)
        dashboard.lidar_wanted = control.want_lidar_view
        stack.callback(dashboard.close)
        print(f'Keyboard: http://127.0.0.1:{args.port} | wheel USB: {connection_config["controller_port"]}' +
              (f" | excavator USB: {connection_config['excavator_port']}" if connection_config['controller_layout']=='dual' else ''), flush=True)
        print('Autonomous tab: connect LiDAR, select a map destination, then Start navigation.', flush=True)
        print(('Persistent armed readiness enabled: focused dashboard claims WASD and I/K/J/L control automatically.' if args.auto_arm else
               'Arm keyboard: WASD. Arm excavator separately: I/K boom, J/L bucket. Space/Escape stops ALL.'),flush=True)
        try:
            while running:
                start = now = time.monotonic()
                pkt = None
                if link and configured['controller_layout'] == 'dual' and start >= ports_checked_at + 1.:
                    ports_checked_at = start
                    control.watch_ports(serial_ports(), start)
                if control.take_rescan() and link:
                    control.link_lost('Looking for USB devices again')
                    reopened = True         # not the same ports as before: look at all of them
                    print('USB rescan started', flush=True)
                    # Closing CP2102 ports can block for several seconds each.
                    text = 'Looking for USB devices. This takes about 20 seconds.'
                    dashboard.publish(dict(control.tick(None, None, start), controller_error=text, error=text,
                                           devices=control.devices(None, None)))
                    link.close()
                    link = None
                    reconnect_at = start
                if link:
                    try:
                        pkt, now = read_packet(link, start)
                        if pkt is not None:
                            last_telemetry_at = start
                            if controller_error:
                                controller_error = ''
                                if not control.keyboard.armed:
                                    control.keyboard.error = 'ESP32 telemetry restored. Click Arm keyboard to resume.'
                        elif start-last_telemetry_at > 1.0:
                            raise RuntimeError('No ESP32 telemetry for 1 second; stopped and reconnecting USB')
                    except RuntimeError as exc:
                        controller_error = str(exc)
                        control.link_lost(controller_error)
                        try:
                            link.close()
                        except Exception:
                            pass
                        link = pkt = None
                        reconnect_delay = .5
                        reconnect_at = start + reconnect_delay
                        if args.auto_arm:raise
                if link is None and start >= reconnect_at:
                    try:
                        link = open_link()
                        start = now = time.monotonic()
                        link_opened_at = last_telemetry_at = start
                        controller_error = 'USB reconnected; waiting for fresh ESP32 telemetry. Re-arm after it returns.'
                    except (OSError, ImportError, RuntimeError) as exc:
                        controller_error = f'ESP32 reconnect failed: {exc}; retrying.'
                        reconnect_delay = min(8., reconnect_delay*2)
                        reconnect_at = start + reconnect_delay
                if link and pkt is None and start-link_opened_at > 1.0 and start-last_telemetry_at > 1.0:
                    controller_error = 'USB is open but ESP32 telemetry is missing; stopped and retrying USB.'
                    try:
                        link.close()
                    except Exception:
                        pass
                    link = None
                    reconnect_delay = .5
                    reconnect_at = start + reconnect_delay
                if args.auto_arm and start-(pkt.received if pkt else controller_started)>5.:
                    raise RuntimeError('No fresh ESP32 telemetry for five seconds; restarting startup control')
                try:
                    status = control.tick(link, pkt, now)
                except (OSError, RuntimeError) as exc:
                    controller_error = str(exc)
                    control.link_lost(controller_error)
                    if args.auto_arm:
                        raise
                    status = control.tick(None, None, start)
                key_log.update(status, start)
                if controller_error != logged_error:
                    # Keep the reason for every dropout; the page only shows the latest one.
                    print('ESP32 link: ' + (controller_error or 'telemetry OK'), flush=True)
                    logged_error = controller_error
                if controller_error:
                    status.update(controller_error=controller_error, error=controller_error)
                status['devices'] = control.devices(link, pkt)
                dashboard.publish(status)
                time.sleep(max(0, 0.05 - (time.monotonic() - start)))
        finally:
            control.disarm('Application stopped')
            pkt = link.latest if link else None
            if pkt:
                try:
                    if pkt.mode == 3:
                        link.send_keyboard(pkt)
                    link.request_mode(pkt, 0)
                except Exception:
                    pass
            if link:
                try:
                    link.close()
                except Exception:
                    pass


if __name__ == '__main__':
    main()
