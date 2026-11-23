"""Excavator arming, transport, release and feedback tests; no hardware access."""
from dataclasses import replace
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from keyboard_drive import KeyboardControl
from protocol import Telemetry, frame, parse_telemetry, keyboard_command, unframe


class Link:
    def __init__(self): self.events = []
    def request_mode(self, pkt, mode): self.events.append(('R', mode))
    def send_keyboard(self, pkt, left=0, right=0, boom=0, bucket=0, implements=False):
        self.events.append(('K', left, right, boom, bucket, implements))


class ExcavatorTests(unittest.TestCase):
    def setUp(self):
        self.clock = patch('keyboard_drive.time.monotonic', return_value=10.)
        self.now = self.clock.start()
        self.addCleanup(self.clock.stop)
        self.control = KeyboardControl(effort=64, boom_effort=32, bucket_effort=70)
        self.link = Link()
        self.seq = 0
        self.control.tick(self.link, self.packet(mode=0), 10.)

    def packet(self, *, mode=3, ack=False, limits=0, enabled=True):
        now = self.now.return_value
        return Telemetry(int(now * 1000), 2, mode, 0, (0,) * 4, (0,) * 4,
                         now, enabled, ack, limits)

    def send(self, op='state', keys='', session='tab'):
        self.seq += 1
        self.control.accept(dict(op=op, keys=list(keys), session=session, seq=self.seq,
                                 stamp=self.now.return_value))

    def wheels_ready(self):
        self.send('arm')
        self.control.tick(self.link, self.packet(), 10.)
        self.now.return_value = 10.16
        self.send()
        self.control.tick(self.link, self.packet(), 10.16)

    def excavator_ready(self):
        self.wheels_ready()
        self.send('arm_implements')
        self.control.tick(self.link, self.packet(), 10.16)
        self.assertEqual(self.link.events[-1], ('K', 0, 0, 0, 0, True))
        self.now.return_value = 10.18
        self.send()
        self.control.tick(self.link, self.packet(ack=True), 10.18)
        self.assertTrue(self.control.implements_ready)

    def test_implements_need_separate_neutral_arm_and_firmware_ack(self):
        with self.assertRaises(ValueError): self.send('arm_implements')
        self.wheels_ready()
        self.send(keys='wij')
        self.control.tick(self.link, self.packet(), 10.16)
        self.assertEqual(self.link.events[-1], ('K', 64, 64, 0, 0, False))
        with self.assertRaises(ValueError): self.send('arm_implements', keys='i')
        self.send('arm_implements')
        self.send(keys='wij')
        self.control.tick(self.link, self.packet(), 10.16)
        self.assertEqual(self.link.events[-1], ('K', 0, 0, 0, 0, True))
        self.now.return_value = 10.18
        self.send(keys='wij')
        self.control.tick(self.link, self.packet(ack=True), 10.18)
        self.assertEqual(self.link.events[-1], ('K', 64, 64, 32, 70, True))

    def test_opposites_release_and_independent_disarm(self):
        self.excavator_ready()
        for keys, expected in [('ikjl', (0, 0)), ('i', (32, 0)), ('k', (-32, 0)),
                               ('j', (0, 70)), ('l', (0, -70)), ('', (0, 0))]:
            self.send(keys=keys)
            self.control.tick(self.link, self.packet(ack=True), 10.18)
            self.assertEqual(self.link.events[-1][3:5], expected)
        self.send('disarm_implements', keys='w')
        self.control.tick(self.link, self.packet(ack=True), 10.18)
        self.assertEqual(self.link.events[-1], ('K', 64, 64, 0, 0, False))
        self.assertTrue(self.control.armed)
        self.assertFalse(self.control.implements_armed)

    def test_stop_and_input_loss_disarm_everything(self):
        for stop in ('stop', 'timeout'):
            with self.subTest(stop=stop):
                self.now.return_value = 10.
                self.control = KeyboardControl(effort=64, boom_effort=32, bucket_effort=70)
                self.control.tick(self.link, self.packet(mode=0), 10.)
                self.excavator_ready()
                self.send(keys='wij')
                self.control.tick(self.link, self.packet(ack=True), 10.18)
                if stop == 'stop': self.send('stop')
                else: self.now.return_value = 10.5
                self.control.tick(self.link, self.packet(ack=True), self.now.return_value)
                self.assertFalse(self.control.armed)
                self.assertFalse(self.control.implements_armed)
                self.assertEqual(self.link.events[-2:], [('K', 0, 0, 0, 0, False), ('R', 0)])

    def test_controller_aux_disarm_and_missing_feature_are_rejected(self):
        self.wheels_ready()
        self.control.packet = self.packet(enabled=False)
        with self.assertRaises(ValueError): self.send('arm_implements')
        self.control.packet = self.packet()
        with self.assertRaises(ValueError): self.send('arm_implements', session='other')
        self.send('arm_implements')
        self.control.tick(self.link, self.packet(ack=True), 10.16)
        self.now.return_value = 10.18
        self.send(keys='i')
        self.control.tick(self.link, self.packet(ack=False), 10.18)
        self.assertFalse(self.control.armed)

    def test_arming_timeout_and_limit_status(self):
        self.excavator_ready()
        result = self.control.tick(self.link, self.packet(ack=True, limits=3), 10.18)
        self.assertEqual(result['implement_limits'], 3)
        self.send('disarm_implements')
        self.control.tick(self.link, self.packet(ack=False), 10.18)
        self.send('arm_implements')
        self.now.return_value = 11.
        self.send()
        self.control.tick(self.link, self.packet(), 11.)
        self.assertFalse(self.control.armed)

    def test_default_actuator_commands_reach_full_pwm_and_release_to_zero(self):
        self.control = KeyboardControl(effort=64)
        self.assertEqual((self.control.boom_effort, self.control.bucket_effort), (255, 255))
        self.control.tick(self.link, self.packet(mode=0), 10.)
        self.excavator_ready()
        for keys, expected in [('ij', (255, 255)), ('kl', (-255, -255)), ('', (0, 0))]:
            self.send(keys=keys)
            self.control.tick(self.link, self.packet(ack=True), 10.18)
            self.assertEqual(self.link.events[-1][3:5], expected)

    def test_pwm_readback_is_distinct_from_requested_effort(self):
        self.control = KeyboardControl(effort=64)
        self.control.tick(self.link, self.packet(mode=0), 10.)
        self.excavator_ready()
        self.send(keys='j')
        pkt = replace(self.packet(ack=True), boom_output_pwm=0, bucket_output_pwm=248)
        status = self.control.tick(self.link, pkt, 10.18)
        self.assertEqual(status['bucket_command'], 255)
        self.assertEqual(status['bucket_output_pwm'], 248)
        self.assertEqual(status['boom_output_pwm'], 0)
        self.now.return_value = 10.5
        status = self.control.tick(self.link, pkt, 10.5)
        self.assertIsNone(status['bucket_output_pwm'])

    def test_signed_pwm_feedback_and_legacy_formats(self):
        base = 'T,1000,2,3,0,0,0,0,0,0,0,0,0'
        legacy = parse_telemetry(frame(base), 1.)
        self.assertIsNone(legacy.bucket_output_pwm)
        p = parse_telemetry(frame(base + ',1,1,0,255,-255'), 1.)
        self.assertEqual((p.boom_output_pwm, p.bucket_output_pwm), (255, -255))
        for bad in ('256', '-256', '+1', '--1', 'x', ' 1'):
            with self.assertRaises(ValueError):
                parse_telemetry(frame(base + ',1,1,0,0,' + bad), 1.)

    def test_extended_frames_and_legacy_telemetry(self):
        pkt = self.packet()
        data = keyboard_command(pkt, 5, 64, -64, -255, 255, True)
        self.assertEqual(unframe(data), ['K', '2', '5', '10000', '64', '-64', '-255', '255', '1'])
        for kwargs in [dict(boom=256, implements=True), dict(bucket=-256, implements=True),
                       dict(boom=1), dict(boom=True, implements=True), dict(implements=1)]:
            with self.assertRaises(ValueError): keyboard_command(pkt, 1, **kwargs)
        base = 'T,1000,2,3,0,0,0,0,0,0,0,0,0'
        self.assertFalse(parse_telemetry(frame(base), 1.).implements_enabled)
        p = parse_telemetry(frame(base + ',1,1,3'), 1.)
        self.assertTrue(p.implements_enabled and p.implements_armed)
        self.assertEqual(p.implement_limits, 3)
        for suffix in (',0,1,0', ',1,2,0', ',1,1,4', ',1,1'):
            with self.assertRaises(ValueError): parse_telemetry(frame(base + suffix), 1.)
