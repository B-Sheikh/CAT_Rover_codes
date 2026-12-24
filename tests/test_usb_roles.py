from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from protocol import frame
from usb_roles import LIDAR_REPLY, apply_ports, detect, identify


class Port:
    def __init__(self, stream=b'', reply=b''):
        self.stream, self.reply, self.sent = stream, reply, []

    @property
    def in_waiting(self):
        return len(self.stream)

    def read(self, n):
        out, self.stream = self.stream[:n], self.stream[n:]
        return out

    def write(self, data):
        self.sent.append(data)
        if data == b'\xa5\x50':
            self.stream += self.reply

    def reset_input_buffer(self):
        self.stream = b''

    def close(self):
        pass


class UsbRoleTests(unittest.TestCase):
    def test_identifies_boards_without_writing_and_lidar_only_when_silent(self):
        for role, name in ((1, 'wheels'), (2, 'excavator')):
            port = Port(b'boot noise\r\n' + frame(f'T,1000,1,0,2,0,0,0,0,0,0,0,0,0,0,0,0,0,{role}'))
            self.assertEqual(identify('x', .1, lambda *a, **k: port), name)
            self.assertEqual(port.sent, [])
        self.assertEqual(identify('x', .1, lambda *a, **k: Port(reply=LIDAR_REPLY)), 'lidar')
        self.assertEqual(identify('x', .1, lambda *a, **k: Port()), 'unknown')

    def test_swapped_cables_are_remapped_and_duplicates_are_not_guessed(self):
        config = {'controller_port': '/a', 'excavator_port': '/b', 'lidar_port': '/c'}
        roles = {'/a': 'excavator', '/b': 'wheels', '/c': 'lidar'}
        self.assertEqual(apply_ports(config, detect(list(roles), roles.get)),
                         {'controller_port': '/b', 'excavator_port': '/a', 'lidar_port': '/c'})
        self.assertEqual(detect(['/a', '/b'], lambda p: 'wheels'), {})
        only = apply_ports(config, {'excavator': '/a'})
        self.assertEqual(only['excavator_port'], '/a')
        self.assertNotIn(only['controller_port'], ('/a', '/b'))

    def test_plugging_in_a_missing_board_rescans_once_and_never_while_armed(self):
        from autonomy_web import RoverControl
        from keyboard_drive import KeyboardControl
        control = RoverControl(KeyboardControl(), 'unused.json')
        control.set_ports({}, {'wheels': '/a', 'lidar': '/c'})
        control.watch_ports(['/a', '/c'], 0.)
        control.keyboard.armed = True
        control.watch_ports(['/a', '/b', '/c'], 1.)
        control.watch_ports(['/a', '/b', '/c'], 5.)
        self.assertFalse(control.take_rescan())
        control.keyboard.armed = False
        control.watch_ports(['/a', '/b', '/c'], 6.)
        self.assertTrue(control.take_rescan())
        control.watch_ports(['/a', '/b', '/c'], 9.)
        self.assertFalse(control.take_rescan())

    def test_lidar_port_is_not_reopened_until_replugged(self):
        with tempfile.TemporaryDirectory() as folder:
            port = Path(folder) / 'usb'
            port.touch()
            opened = []
            def probe(name):
                opened.append(name)
                return 'lidar'
            for _ in range(3):
                self.assertEqual(detect([str(port)], probe), {'lidar': str(port)})
            self.assertEqual(len(opened), 1)
            other = Path(folder) / 'new'
            other.touch()
            other.replace(port)
            detect([str(port)], probe)
            self.assertEqual(len(opened), 2)


if __name__ == '__main__':
    unittest.main()
