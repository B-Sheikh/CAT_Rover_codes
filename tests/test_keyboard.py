import json
from pathlib import Path
import re
import sys
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'raspberry_pi'))
from dashboard import Dashboard
from keyboard_drive import KeyboardControl, mix, arc_mix
from protocol import Telemetry, frame, keyboard_command, parse_telemetry, unframe


def packet(now=10., mode=0, epoch=1, fault=0, ms=10000):
    return Telemetry(ms, epoch, mode, fault, (0,) * 4, (0,) * 4, now)


class FakeLink:
    def __init__(self):
        self.events = []
    def request_mode(self, pkt, mode):
        self.events.append(('R', mode))
    def send_keyboard(self, pkt, left=0, right=0):
        self.events.append(('K', left, right))


class KeyboardTests(unittest.TestCase):
    def test_status_exposes_fresh_role_two_imu_readings(self):
        self.control.tick(self.link, packet(), 10.)
        p = Telemetry(10000, 1, 0, 0, (0, 0, 0, 0), (1500,)*4, 10.,
                      controller_role=0, imu_yaw_rate_radps=0.012,
                      imu_valid=True, imu_age_ms=5)
        status = self.control.tick(self.link, p, 10.)
        self.assertTrue(status['imu_valid'])
        self.assertEqual(status['imu_yaw_rate_radps'], 0.012)
        self.assertEqual(status['imu_age_ms'], 5)

    def test_pivot_keys_have_zero_translation_and_require_released_throttle(self):
        self.assertEqual(arc_mix({'q'},200,140),(-200,200))
        self.assertEqual(arc_mix({'e'},200,140),(200,-200))
        self.assertEqual(arc_mix({'q','e'},200,140),(0,0))
        for key in ('q','e'):
            for throttle in ('w','s'):
                self.assertEqual(arc_mix({key,throttle},200,140),(0,0))
        self.ready();self.control.arc_steering=True;self.control.effort=200
        self.control.shaped_wheels=(120.,60.)
        self.send(keys='q')
        s=self.control.tick(self.link,packet(self.now.return_value,3,2),self.now.return_value)
        self.assertEqual(s['wheel_pwm'],[0,0])
        for _ in range(20):
            self.now.return_value+=.05;self.send(keys='q')
            s=self.control.tick(self.link,packet(self.now.return_value,3,2),self.now.return_value)
            self.assertEqual(sum(s['wheel_pwm']),0)
        self.assertEqual(s['wheel_pwm'],[-200,200])
        self.send(keys=())
        self.assertEqual(self.control.tick(self.link,packet(self.now.return_value,3,2),self.now.return_value)['wheel_pwm'],[0,0])

    def test_powered_arcs_mirror_and_keep_both_sides_moving(self):
        for prefix in ('', 'w', 's'):
            left=arc_mix(set(prefix+'a'),200,200)
            right=arc_mix(set(prefix+'d'),200,200)
            self.assertEqual(left,right[::-1])
            self.assertTrue(all(abs(v)>=60 for v in left+right))
        self.assertEqual(arc_mix({'w','d'},200,200),(200,60))
        self.assertEqual(arc_mix({'w','a'},200,200),(60,200))
        self.assertEqual(arc_mix({'w','s','d'},200,200),(0,0))

    def test_arc_ramps_both_turns_but_release_stops_immediately(self):
        self.ready()
        self.control.arc_steering=True
        self.control.effort=200
        self.control.turn_effort=200
        previous=(0,0)
        for keys in ('wd','wa','w','sd','a','d'):
            for _ in range(25):
                self.now.return_value+=.05
                self.send(keys=keys)
                status=self.control.tick(self.link,packet(self.now.return_value,3,2),self.now.return_value)
                current=tuple(status['wheel_pwm'])
                for old,new in zip(previous,current):
                    if old*new>=0 and new!=0:self.assertLessEqual(abs(new-old),30)
                previous=current
            self.assertEqual(current,arc_mix(set(keys),200,200))
        self.send(keys=())
        status=self.control.tick(self.link,packet(self.now.return_value,3,2),self.now.return_value)
        self.assertEqual(status['wheel_pwm'],[0,0])

    def setUp(self):
        self.clock = patch('keyboard_drive.time.monotonic', return_value=10.)
        self.now = self.clock.start()
        self.addCleanup(self.clock.stop)
        self.control = KeyboardControl(effort=64)
        self.link = FakeLink()
        self.control.tick(self.link, packet(), 10.)
        self.seq = 0

    def send(self, op='state', keys=(), session='tab1', stamp=None, seq=None):
        self.seq += 1
        self.control.accept(dict(op=op, keys=list(keys), session=session,
                                 seq=self.seq if seq is None else seq,
                                 stamp=self.now.return_value if stamp is None else stamp))

    def ready(self):
        self.send('arm')
        self.control.tick(self.link, packet(), 10.)
        self.control.tick(self.link, packet(mode=3, epoch=2), 10.)
        self.now.return_value = 10.16
        self.send()
        self.control.tick(self.link, packet(10.16, 3, 2), 10.16)

    def test_combined_keys_and_opposites(self):
        for keys, expected in [((), (0, 0)), ('w', (64, 64)), ('s', (-64, -64)),
                               ('a', (-64, 64)), ('d', (64, -64)), ('wa', (0, 64)),
                               ('wd', (64, 0)), ('ws', (0, 0)), ('ad', (0, 0))]:
            self.assertEqual(mix(keys, 64), expected)

    def test_arm_zero_handshake_and_release(self):
        self.send('arm')
        self.control.tick(self.link, packet(), 10.)
        self.assertEqual(self.link.events[-1], ('R', 3))
        self.send(keys='w')
        self.control.tick(self.link, packet(mode=3, epoch=2), 10.)
        self.assertEqual(self.link.events[-1], ('K', 0, 0))
        self.now.return_value = 10.16
        self.send(keys='wd')
        self.control.tick(self.link, packet(10.16, 3, 2), 10.16)
        self.assertEqual(self.link.events[-1], ('K', 64, 0))
        self.send(keys=())
        self.control.tick(self.link, packet(10.16, 3, 2), 10.16)
        self.assertEqual(self.link.events[-1], ('K', 0, 0))

    def test_dashboard_cannot_change_wheel_power(self):
        with self.assertRaises(ValueError):
            self.control.accept({'op': 'effort', 'session': 'power', 'seq': 1,
                                 'stamp': self.now.return_value, 'keys': [], 'value': 60})
        self.assertEqual(self.control.effort, 64)

    def test_heartbeat_timeout_latches_disarm(self):
        self.ready()
        # One slow browser poll is tolerated; losing the browser is not.
        self.assertTrue(self.control.tick(self.link, packet(10.55, 3, 2), 10.55)['armed'])
        self.now.return_value = 10.7
        status = self.control.tick(self.link, packet(10.7, 3, 2), 10.7)
        self.assertFalse(status['armed'])
        self.assertEqual(self.link.events[-2:], [('K', 0, 0), ('R', 0)])
        self.send(keys='w')
        self.assertFalse(self.control.armed)

    def test_telemetry_loss_restart_and_mode_override_disarm(self):
        for change in ('lost', 'restart', 'radio', 'fault', 'epoch'):
            with self.subTest(change=change):
                self.now.return_value = 10.
                self.control = KeyboardControl(effort=64)
                self.link = FakeLink()
                self.control.tick(self.link, packet(), 10.)
                self.ready()
                self.now.return_value = 10.2
                self.send(keys='w')
                pkt = {'lost': packet(9., 3, 2), 'restart': packet(10.2, 3, 1, ms=5),
                       'radio': packet(10.2, 1, 3), 'fault': packet(10.2, 3, 2, fault=8),
                       'epoch': packet(10.2, 3, 3)}[change]
                result = self.control.tick(self.link, pkt, 10.2)
                self.assertFalse(result['armed'])
                self.assertNotIn(('K', 64, 64), self.link.events)

    def test_reject_stale_out_of_order_invalid_and_second_tab(self):
        self.send('arm')
        for kwargs in [dict(stamp=9.), dict(stamp=11.), dict(seq=1),
                       dict(keys=['z']), dict(keys=[{}]), dict(session='tab2')]:
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                self.send(**kwargs)
        self.send('stop', session='tab2')
        self.assertFalse(self.control.armed)
        # An arm packet overtaken by stop must never re-arm the rover.
        with self.assertRaises(ValueError):
            self.send('arm', session='tab2', seq=self.seq - 1)

    def test_arm_requires_neutral_fresh_telemetry_and_hardware_gate(self):
        for pkt, keys in [(None, ()), (packet(fault=4), ()), (packet(mode=2), ()),
                          (packet(), ('w',))]:
            self.control.packet = pkt
            with self.assertRaises(ValueError):
                self.send('arm', keys=keys)

    def test_default_keyboard_effort_is_200_pwm(self):
        control = KeyboardControl()
        self.assertEqual(control.effort, 200)
        self.assertEqual(mix({'w'}, control.effort), (200, 200))
        self.assertEqual(mix({'s'}, control.effort), (-200, -200))
        self.assertEqual(mix({'w', 'd'}, control.effort), (200, 0))

    def test_keyboard_protocol_is_distinct_and_bounded(self):
        p = parse_telemetry(frame('T,100,1,3,0,0,0,0,0,0,0,0,0'), 1.)
        self.assertEqual(unframe(keyboard_command(p, 7, -255, 255)), ['K', '1', '7', '100', '-255', '255'])
        for value in (256, -256, 0.5, True):
            with self.assertRaises(ValueError):
                keyboard_command(p, 1, value, 0)


class KeyboardHTTPTests(unittest.TestCase):
    def test_http_auth_validation_and_latest_state(self):
        control = KeyboardControl(effort=64)
        control.packet = packet(time.monotonic())
        server = Dashboard(0, page_name='keyboard.html', input_handler=control.accept)
        self.addCleanup(server.close)
        base = f'http://127.0.0.1:{server.server.server_port}'
        with urlopen(base) as response:
            page = response.read().decode()
        token = re.search("const token='([^']+)'", page)[1]
        self.assertIn("window.addEventListener('keyup'", page)
        def post(data, auth=token, path='/input'):
            request = Request(base + path, data=json.dumps(data).encode(),
                              headers={'X-Rover-Token': auth, 'Content-Type': 'application/json'})
            with urlopen(request) as response:
                return response.status
        with urlopen(base + '/status') as response:
            stamp = json.load(response)['server_time']
        data = dict(op='arm', session='tab', seq=1, stamp=stamp, keys=[])
        with self.assertRaises(HTTPError) as error:
            post(data, auth='wrong')
        self.assertEqual(error.exception.code, 403)
        self.assertEqual(post(data), 200)
        self.assertTrue(control.armed)
        self.assertEqual(post(dict(data, op='state', seq=2, keys=['w', 'a'])), 200)
        self.assertEqual(control.keys, {'w', 'a'})
        self.assertEqual(post(dict(data, op='state', seq=3, keys=[])), 200)
        self.assertEqual(control.keys, set())
        with self.assertRaises(HTTPError):
            post(dict(data, seq=4, keys=[{}]))
        with self.assertRaises(HTTPError):
            post({'action': 'auto'}, path='/command')
        self.assertEqual(post(dict(data, op='stop', seq=5)), 200)
        self.assertFalse(control.armed)


class KeyLogTests(unittest.TestCase):
    def test_each_hold_is_logged_once_with_the_largest_output(self):
        from keyboard_drive import KeyLog
        lines = []
        log = KeyLog(lines.append)
        idle = {'ready': True, 'keys': [], 'error': ''}
        log.update(idle, 0.)
        for now, pwm in ((1., 0), (1.1, -80), (1.2, -200), (1.3, -150)):
            log.update(dict(idle, keys=['w'], wheel_pwm=[200, 200], wheel_output_pwm=[pwm]*4, front_enable_bits=15), now)
        log.update(dict(idle, ready=False, error='Stopped'), 1.5)
        log.update(idle, 1.6)
        self.assertEqual(lines, ['Key W 0.5 s: sent L/R [200, 200], ESP32 output FL/RL/FR/RR '
                                 '[-200, -200, -200, -200], front enables 1111, ended by: Stopped'])

if __name__ == '__main__':
    unittest.main()
