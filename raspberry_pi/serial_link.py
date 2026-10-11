"""USB reader owns timestamps. No reconnect or simulated fallback on failure."""
import threading
import time
from protocol import parse_telemetry, command


class SerialLink:
    def __init__(self, port):
        import serial
        self.ser = serial.Serial(port, 115200, timeout=0.05, write_timeout=0.10)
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
            raise RuntimeError(f'Mega serial failed: {self.error}')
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
                self.send(self.latest)
        finally:
            self.done.set()
            self.thread.join(timeout=0.3)
            self.ser.close()
