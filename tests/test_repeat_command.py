"""The last wheel command is repeated briefly while the control loop is busy, never after a stop."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'raspberry_pi')]
from dual_serial_link import DualSerialLink


class Board:
    def __init__(self, _):
        self.latest, self.sent = SimpleNamespace(mode=3, fault=0, epoch=5), []

    def send_keyboard(self, packet, **fields):
        self.sent.append(fields)

    def request_mode(self, packet, mode):
        self.sent.append(mode)


class RepeatTests(unittest.TestCase):
    def setUp(self):
        self.link = DualSerialLink('/a', '/b', link_factory=Board, clock=lambda: 0.)
        self.link.repeat = (0., 5, 5, {'left': 90, 'right': 80}, {'boom': 0})

    def test_only_for_half_a_second(self):
        for t in (.05, .1, .3, .49, .51, .9):
            self.link.repeat_last(t)
        self.assertEqual(self.link.wheels.sent, [{'left': 90, 'right': 80}] * 3)

    def test_standing_still_is_repeated_for_longer(self):
        self.link.repeat = (0., 5, 5, {'left': 0, 'right': 0}, {'boom': 0, 'bucket': 0, 'implements': False})
        for t in (.9, 2.9, 3.1):
            self.link.repeat_last(t)
        self.assertEqual(self.link.wheels.sent, [{'left': 0, 'right': 0}] * 2)

    def test_not_after_a_fault_a_new_epoch_or_a_stop(self):
        for change in ({'fault': 8}, {'epoch': 6}, {'mode': 0}):
            self.link.wheels.latest = SimpleNamespace(**dict(mode=3, fault=0, epoch=5) | change)
            self.link.repeat_last(.2)
        self.assertEqual(self.link.wheels.sent, [])
        self.link.wheels.latest = SimpleNamespace(mode=3, fault=0, epoch=5)
        self.link.stop_all()
        self.link.wheels.sent.clear()
        self.link.repeat_last(.2)
        self.assertEqual(self.link.wheels.sent, [])


if __name__ == '__main__':
    unittest.main()
