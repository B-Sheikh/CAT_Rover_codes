"""Exercise the USB framing/thread through a real pseudoterminal, no hardware."""
import importlib.util
import os
from pathlib import Path
import select
import sys
import time
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from protocol import frame, unframe
from serial_link import SerialLink


@unittest.skipUnless(hasattr(os, 'openpty') and importlib.util.find_spec('serial'),
                     'POSIX pseudoterminal and pyserial required')
class SerialLinkTests(unittest.TestCase):
    def setUp(self):
        self.master, self.slave = os.openpty()
        self.addCleanup(os.close, self.master)
        self.addCleanup(os.close, self.slave)
        self.path = os.ttyname(self.slave)
        self.link = SerialLink(self.path)
        self.addCleanup(self.link.close)

    def telemetry(self):
        # Overlong garbage and corrupt CRC must not poison the following frame.
        os.write(self.master, b'x' * 250 + b'\nT,broken*0000\n' +
                 frame('T,1000,2,3,0,0,0,0,0,0,0,0,0'))
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            pkt = self.link.get()
            if pkt:
                return pkt
            time.sleep(.005)
        self.fail('No valid telemetry after corrupt input')

    def read_frames(self, count):
        data = b''
        deadline = time.monotonic() + 1
        while data.count(b'\n') < count and time.monotonic() < deadline:
            if select.select([self.master], [], [], .05)[0]:
                data += os.read(self.master, 1024)
        self.assertEqual(data.count(b'\n'), count)
        return [unframe(line + b'\n') for line in data.splitlines()]

    def test_corrupt_stream_recovery_and_keyboard_frames(self):
        pkt = self.telemetry()
        self.assertEqual((pkt.mode, pkt.epoch), (3, 2))
        self.link.request_mode(pkt, 3)
        self.link.send_keyboard(pkt, 64, 0)
        frames = self.read_frames(2)
        self.assertEqual(frames[0], ['R', '2', '1', '1000', '3'])
        self.assertEqual(frames[1], ['K', '2', '2', '1000', '64', '0'])

    def test_excavator_commands_use_one_atomic_crc_frame(self):
        pkt = self.telemetry()
        self.link.send_keyboard(pkt, 255, 0, 255, -255, True)
        self.assertEqual(self.read_frames(1)[0], ['K', '2', '1', '1000', '255', '0', '255', '-255', '1'])

    def test_reads_signed_actuator_feedback_from_usb(self):
        os.write(self.master, frame('T,1000,2,3,0,0,0,0,0,0,0,0,0,1,1,0,255,-255'))
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            pkt = self.link.get()
            if pkt is not None and pkt.bucket_output_pwm is not None:
                break
            time.sleep(.005)
        else:
            self.fail('No actuator readback received')
        self.assertEqual((pkt.boom_output_pwm, pkt.bucket_output_pwm), (255, -255))

    def test_second_controller_cannot_open_same_port(self):
        import serial
        with self.assertRaises(serial.SerialException):
            SerialLink(self.path)
