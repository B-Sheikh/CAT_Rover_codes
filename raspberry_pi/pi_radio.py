"""FlySky iBUS on the Pi 5 header UART, driving both ESP32s over USB."""
import argparse
import signal
import time
from config import load_config
from serial_link import controller_link
from dashboard import Dashboard
from pwm import running_pwm


class IBus:
    def __init__(self):
        self.pending = bytearray()
        self.channels = None
        self.received = None
        self.bytes = self.frames = self.bad = 0

    def feed(self, data, now):
        self.bytes += len(data)
        self.pending.extend(data)
        while len(self.pending) >= 32:
            if self.pending[:2] != b'\x20\x40':
                del self.pending[0]
                continue
            b = self.pending[:32]
            if 0xffff - sum(b[:30]) != int.from_bytes(b[30:], 'little'):
                self.bad += 1
                del self.pending[0]
                continue
            del self.pending[:32]
            c = tuple(int.from_bytes(b[i:i+2], 'little') for i in range(2, 30, 2))
            if not all(900 <= v <= 2100 for v in c[:6]):
                self.bad += 1
                continue
            self.channels, self.received = c[:6], now
            self.frames += 1

    def fresh(self, now):
        return self.received is not None and 0 <= now-self.received <= .12


def stick(v):
    d = v-1500
    return 0. if abs(d) < 50 else max(-1., min(1., (d-50 if d > 0 else d+50)/450))


def commands(c):
    turn, throttle, boom, bucket = map(stick, c[:4])
    left, right = throttle+turn, throttle-turn
    scale = max(1., abs(left), abs(right))
    return tuple(running_pwm(v) for v in (round(200*left/scale), round(200*right/scale), round(255*boom), round(255*bucket)))


class RadioControl:
    def __init__(self):
        self.phase = 'DISARMED'
        self.since = 0.
        self.epoch = None
        self.seen_disarm = False
        self.aux_since = [None, None]
        self.aux_blocked = [False, False]

    def reset(self):
        self.phase = 'DISARMED'
        self.epoch = None
        self.seen_disarm = False
        self.aux_since = [None, None]
        self.aux_blocked = [False, False]

    def tick(self, link, pkt, channels, fresh, now):
        output = (0, 0, 0, 0)
        previous = self.phase
        if not fresh or pkt is None or not 0 <= now-pkt.received <= .25:
            self.reset()
        else:
            c = channels
            neutral = all(stick(v) == 0 for v in c[:4])
            if c[5] < 1700:
                self.reset()
                self.seen_disarm = c[4] < 1250
            elif c[4] < 1250:
                self.phase = 'STOP_SEEN' if self.seen_disarm and neutral else 'DISARMED'
            elif not 1250 <= c[4] <= 1750:
                self.reset()
            elif self.phase == 'STOP_SEEN' and neutral:
                if pkt.mode != 0 or pkt.fault & ~2 or not pkt.implements_enabled:
                    self.reset()
                else:
                    self.phase = 'ARMING'
                    self.since = now
            if self.phase == 'ARMING':
                if not neutral or now-self.since > 1.:
                    self.reset()
                elif pkt.mode == 0:
                    link.request_mode(pkt, 3)
                elif pkt.mode == 3 and not pkt.fault:
                    self.phase = 'SETTLING'
                    self.epoch = pkt.epoch
                    self.since = now
                else:
                    self.reset()
            if self.phase in ('SETTLING', 'DRIVING'):
                if pkt.mode != 3 or pkt.epoch != self.epoch or pkt.fault:
                    self.reset()
                elif self.phase == 'SETTLING':
                    if not neutral:
                        self.reset()
                    elif now-self.since >= .2 and pkt.implements_armed:
                        self.phase = 'DRIVING'
                if self.phase in ('SETTLING', 'DRIVING'):
                    output = commands(c) if self.phase == 'DRIVING' else output
                    output = list(output)
                    for i in range(2):
                        if output[2+i] == 0:
                            self.aux_since[i] = None
                            self.aux_blocked[i] = False
                        else:
                            if self.aux_since[i] is None:self.aux_since[i] = now
                            if now-self.aux_since[i] >= 10:self.aux_blocked[i] = True
                            if self.aux_blocked[i]:output[2+i] = 0
                    output = tuple(output)
                    link.send_keyboard(pkt, *output, True)
        if self.phase in ('DISARMED', 'STOP_SEEN') and pkt and (pkt.mode != 0 or previous in ('ARMING', 'SETTLING', 'DRIVING')):
            if pkt.mode == 3:
                link.send_keyboard(pkt)
            link.request_mode(pkt, 0)
        return output


def main():
    import serial
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', default='raspberry_pi/config.dual.json')
    p.add_argument('--receiver-port', default='/dev/ttyAMA0')
    p.add_argument('--monitor', action='store_true', help='Print channels only; never open USB controllers')
    args = p.parse_args()
    run = True
    def stop(*_):
        nonlocal run
        run = False
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    cfg = load_config(args.config)
    if not args.monitor and not cfg['hardware_confirmed']:
        raise RuntimeError('Verify hardware configuration first')
    reader, control = IBus(), RadioControl()
    link = dash = None
    last_loop = time.monotonic()
    try:
        with serial.Serial(args.receiver_port, 115200, timeout=0, exclusive=True) as rx:
            rx.reset_input_buffer()
            if not args.monitor:
                link = controller_link(cfg)
                def dashboard_input(data):
                    if data.get('op') != 'stop':
                        raise ValueError('Transmitter-only mode; only Stop is accepted')
                    stop_requested[0] = True
                stop_requested = [False]
                dash = Dashboard(8080, page_name='radio.html', input_handler=dashboard_input)
            while run:
                now = time.monotonic()
                # After scheduler stalls discard buffered commands, then require
                # a new DISARM/STOP sequence. Never renew old commands' timestamps.
                if now-last_loop > .12:
                    rx.reset_input_buffer()
                    reader.pending.clear()
                    reader.received = None
                    control.reset()
                last_loop = now
                reader.feed(rx.read(min(rx.in_waiting, 4096)), now)
                if args.monitor:
                    print({'channels':reader.channels,'fresh':reader.fresh(now),'bytes':reader.bytes,'valid_frames':reader.frames,'invalid_frames':reader.bad}, flush=True)
                else:
                    pkt = link.get()
                    fresh = reader.fresh(now)
                    if stop_requested[0]:
                        control.reset()
                        fresh = False
                        stop_requested[0] = False
                    output = control.tick(link, pkt, reader.channels, fresh, now)
                    dash.publish(dict(state=control.phase, rc=reader.channels, receiver_fresh=fresh,
                                      receiver_bytes=reader.bytes, valid_frames=reader.frames,
                                      invalid_frames=reader.bad, wheel_pwm=output[:2],
                                      boom_command=output[2],bucket_command=output[3],
                                      fault=pkt.fault if pkt else None,
                                      mode=pkt.mode if pkt else None))
                time.sleep(.02 if not args.monitor else .1)
    finally:
        if link:
            try:
                pkt = link.get()
                if pkt:
                    if pkt.mode == 3:link.send_keyboard(pkt)
                    link.request_mode(pkt, 0)
            finally:link.close()
        if dash:dash.close()


if __name__ == '__main__':
    main()
