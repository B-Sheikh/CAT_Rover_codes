"""USB reader owns timestamps. No reconnect or simulated fallback on failure."""
import threading
import time
from protocol import parse_telemetry, command, frame, keyboard_command, pan_servo_command


class SerialLink:
    def __init__(self, port):
        import serial
        self.ser = serial.Serial(port, 115200, timeout=0.05, write_timeout=0.10, exclusive=True)
        self.latest = None
        self.error = None
        self.seq = 0
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()

    def _read(self):
        pending = bytearray()
        dropping = False
        try:
            while not self.done.is_set():
                for byte in self.ser.read(max(1, min(self.ser.in_waiting, 1024))):
                    if byte == 10:
                        if not dropping:
                            try:
                                pkt = parse_telemetry(bytes(pending) + b'\n', time.monotonic())
                                with self.lock:
                                    self.latest = pkt
                            except (ValueError, UnicodeError):
                                pass
                        pending.clear()
                        dropping = False
                    elif len(pending) >= 179:
                        dropping = True
                    elif not dropping:
                        pending.append(byte)
        except Exception as exc:
            self.error = exc

    def get(self):
        if self.error:
            raise RuntimeError(f'ESP32 serial failed: {self.error}')
        with self.lock:
            return self.latest

    def send(self, pkt, left_mps=0, right_mps=0):
        self.seq = (self.seq + 1) & 0xffffffff
        data = command(pkt, self.seq, round(left_mps * 1000), round(right_mps * 1000))
        if self.ser.write(data) != len(data):
            raise RuntimeError('Incomplete serial write')

    def close(self):
        try:
            if self.latest:
                if self.latest.controller_role == 2 and self.latest.mode in (2, 3):
                    try:
                        self.send_pan_servo(self.latest, 0)
                    except (OSError, RuntimeError, ValueError):
                        pass
                if self.latest.mode == 3:
                    self.send_keyboard(self.latest)
                    self.request_mode(self.latest, 0)
                else:
                    self.send(self.latest)
        finally:
            self.done.set()
            self.thread.join(timeout=0.3)
            self.ser.close()

    def request_mode(self, pkt, mode):
        if mode not in (0, 1, 2, 3):
            raise ValueError('Mode must be STOP, MANUAL, AUTO or KEYBOARD')
        self.seq = (self.seq + 1) & 0xffffffff
        data = frame(f'R,{pkt.epoch},{self.seq},{pkt.ms},{mode}')
        if self.ser.write(data) != len(data):
            raise RuntimeError('Incomplete mode request')

    def send_keyboard(self, pkt, left=0, right=0, boom=0, bucket=0, implements=False):
        self.seq = (self.seq + 1) & 0xffffffff
        data = keyboard_command(pkt, self.seq, left, right, boom, bucket, implements)
        if self.ser.write(data) != len(data):
            raise RuntimeError('Incomplete keyboard write')

    def send_pan_servo(self, pkt, pulse_us=0):
        self.seq = (self.seq + 1) & 0xffffffff
        data = pan_servo_command(pkt, self.seq, pulse_us)
        if self.ser.write(data) != len(data):
            raise RuntimeError('Incomplete pan servo write')


def controller_link(config, *, single_factory=SerialLink):
    """Keep legacy single-board operation explicit; never silently omit a dual board."""
    if config.get('controller_layout', 'single') == 'dual':
        from dual_serial_link import DualSerialLink
        return DualSerialLink(config['controller_port'], config['excavator_port'])
    return single_factory(config['controller_port'])
