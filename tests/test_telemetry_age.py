"""A packet that arrives while the control loop is already running is new, not stale."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from keyboard_drive import TELEMETRY_TIMEOUT, read_packet


def link(received):
    return SimpleNamespace(get=lambda: None if received is None else SimpleNamespace(received=received))


class TelemetryAgeTests(unittest.TestCase):
    def test_packet_received_after_the_cycle_began_is_accepted(self):
        packet, now = read_packet(link(100.02), 100.)
        self.assertEqual((packet.received, now), (100.02, 100.02))

    def test_old_packet_still_stops_the_rover(self):
        read_packet(link(100. - TELEMETRY_TIMEOUT + .01), 100.)
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            read_packet(link(100. - TELEMETRY_TIMEOUT - .01), 100.)

    def test_no_packet_yet(self):
        self.assertEqual(read_packet(link(None), 100.), (None, 100.))


if __name__ == '__main__':
    unittest.main()
