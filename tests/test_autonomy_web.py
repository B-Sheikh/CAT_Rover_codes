"""Shared-port autonomous selection, input ordering and stop interlocks."""
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
from autonomy_web import RoverControl, MappingWorker
from keyboard_drive import KeyboardControl
from protocol import Telemetry


class FakeWorker:
    def __init__(self, cfg):
        self.revision = 0
        self.snapshot = {'state': 'MONITOR', 'ready': True, 'error': '', 'revision': 0,
                         'computed': time.monotonic(), 'scan_received': time.monotonic(),
                         'localized': True, 'map_id': 'map1', 'map_version': 'map1:1', 'pose': (1., 2., math.pi/2), 'goal': None,
                         'pwm': (0, 0), 'complete': False, 'reachable': False, 'path': [],
                         'map': {'n': 20, 'origin': -5., 'resolution': .5,
                                 'cells': [1]*400, 'allowed': [1]*400}}
        self.closed = False

    def get(self):
        return copy.deepcopy(self.snapshot)

    def command(self, *, goal=None, running=False, reset=False, spin=False):
        self.revision += 1
        self.snapshot.update(revision=self.revision, goal=goal, reachable=goal is not None,
                             path=[self.snapshot['pose'][:2], goal] if goal else [],
                             pwm=(32, 32) if running else (0, 0), complete=False, rotation_complete=False, spin_requested=spin)
        if reset:
            self.snapshot['map_id'] = 'map2'
            self.snapshot['map_version'] = 'map2:1'
        return self.revision

    def close(self):
        self.closed = True


class SharedControlTests(unittest.TestCase):
    def setUp(self):
        self.clock = 10.
        self.patch = patch('autonomy_web.time.monotonic', side_effect=lambda: self.clock)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.path = Path(self.folder.name)/'config.json'
        cfg = json.loads((Path(__file__).resolve().parents[1]/'raspberry_pi/config.example.json').read_text())
        cfg['hardware_confirmed'] = True
        self.path.write_text(json.dumps(cfg))
        self.keyboard = KeyboardControl(64)
        self.control = RoverControl(self.keyboard, self.path, FakeWorker)
        self.link = Mock()
        self.seq = 0
        self.tick()

    def tick(self, mode=0, epoch=1, fault=0):
        pkt = Telemetry(int(self.clock*1000), epoch, mode, fault, (0,)*4, (0,)*4, self.clock)
        return self.control.tick(self.link, pkt, self.clock)

    def action(self, op, session='tab', **extra):
        self.seq += 1
        data = dict(op=op, session=session, seq=self.seq, stamp=self.clock, keys=[])
        data.update(extra)
        self.control.accept(data)
        return data

    def prepare(self):
        self.action('auto_map')
        self.action('auto_goal', map_id='map1', frame='relative', x=1., y=.5)
        self.action('auto_start', map_id='map1')

    def test_start_with_blocked_route_holds_zero_until_route_recovers(self):
        self.action('auto_map')
        self.action('auto_goal', map_id='map1', frame='map', x=1., y=0.)
        self.control.worker.snapshot.update(reachable=False, path=[])
        self.action('auto_start', map_id='map1')
        self.control.worker.snapshot.update(state='WAIT_ROUTE', reachable=False, pwm=(200, 200))
        self.tick()
        self.clock += .05
        self.tick(mode=3, epoch=2)
        self.clock += .25
        self.control.worker.snapshot.update(computed=self.clock, scan_received=self.clock)
        status = self.tick(mode=3, epoch=2)
        self.assertTrue(self.control.active)
        self.assertEqual(status['wheel_pwm'], [0, 0])
        self.link.send_keyboard.assert_called_with(self.control.packet, 0, 0)
        self.control.worker.snapshot.update(state='FOLLOW', reachable=True, pwm=(32, 32))
        status = self.tick(mode=3, epoch=2)
        self.assertEqual(status['wheel_pwm'], [32, 32])

    def test_save_and_select_excavation_and_drop_on_same_map(self):
        self.action('auto_map')
        self.action('auto_goal', map_id='map1', frame='map', x=1., y=0.)
        self.action('auto_save_point', map_id='map1', kind='pickup')
        self.action('auto_goal', map_id='map1', frame='map', x=2., y=-1.)
        self.action('auto_save_point', map_id='map1', kind='drop')
        self.action('auto_select_point', map_id='map1', kind='pickup')
        self.assertEqual(self.control.goal, (1., 0.))
        status = self.tick()
        self.assertEqual(status['autonomy']['work_points']['drop'], (2., -1.))
        self.action('auto_start', map_id='map1')
        with self.assertRaises(ValueError):
            self.action('auto_select_point', map_id='map1', kind='drop')
        self.control.worker.snapshot.update(complete=True, pwm=(0, 0))
        self.tick()
        self.assertFalse(self.control.active)
        self.assertIn('Excavation point reached', self.control.auto_error)
        self.action('auto_select_point', map_id='map1', kind='drop')
        self.assertEqual(self.control.goal, (2., -1.))
        self.clock += 1.1
        self.tick()
        self.action('auto_reset')
        self.assertEqual(self.control.work_points, {})

    def test_saved_work_point_rejects_wrong_map_and_new_obstacle(self):
        self.action('auto_map')
        self.action('auto_goal', map_id='map1', frame='map', x=1., y=0.)
        self.action('auto_save_point', map_id='map1', kind='pickup')
        with self.assertRaises(ValueError):
            self.action('auto_select_point', map_id='old', kind='pickup')
        grid = self.control.worker.snapshot['map']
        grid['cells'][10*20+12] = 2
        with self.assertRaisesRegex(ValueError, 'blocked'):
            self.action('auto_select_point', map_id='map1', kind='pickup')

    def test_relative_goal_uses_current_heading_and_remains_fixed(self):
        self.action('auto_map')
        self.action('auto_goal', map_id='map1', frame='relative', x=1., y=.5)
        self.assertAlmostEqual(self.control.goal[0], .5)
        self.assertAlmostEqual(self.control.goal[1], 3.)
        self.control.worker.snapshot['pose'] = (2., 2., 0.)
        self.tick()
        self.assertEqual(self.control.goal, (.5, 3.))

    def test_map_goal_bounds_unknown_clearance_and_stale_map(self):
        self.action('auto_map')
        for extra in [dict(frame='map', x=20, y=0, map_id='map1'),
                      dict(frame='map', x=0, y=0, map_id='old'),
                      dict(frame='map', x=float('nan'), y=0, map_id='map1')]:
            with self.assertRaises(ValueError):
                self.action('auto_goal', **extra)
        self.control.worker.snapshot['map']['cells'][10*20+10] = 2
        with self.assertRaisesRegex(ValueError, 'obstacle'):
            self.action('auto_goal', frame='map', x=0, y=0, map_id='map1')

    def test_navigation_is_sole_command_owner_and_has_zero_handshake(self):
        self.prepare()
        self.link.reset_mock()
        self.tick()
        self.link.request_mode.assert_called_once()
        self.link.send_keyboard.assert_not_called()
        self.clock += .1
        self.control.worker.snapshot.update(computed=self.clock, scan_received=self.clock)
        self.tick(mode=3, epoch=2)
        self.assertEqual(self.link.send_keyboard.call_args.args[1:], (0, 0))
        self.clock += .25
        self.action('auto_heartbeat')
        self.control.worker.snapshot.update(computed=self.clock, scan_received=self.clock)
        self.tick(mode=3, epoch=2)
        self.assertEqual(self.link.send_keyboard.call_args.args[1:], (32, 32))
        self.assertFalse(self.keyboard.armed)
        self.assertFalse(self.keyboard.implements_armed)
        with self.assertRaises(ValueError):
            self.action('arm')

    def test_stop_overtakes_start_and_never_rearms(self):
        self.prepare()
        stop = self.action('stop', session='other')
        with self.assertRaises(ValueError):
            self.control.accept(dict(stop, op='auto_start', map_id='map1', seq=stop['seq']-1))
        self.link.reset_mock()
        self.tick(mode=3, epoch=2)
        self.assertFalse(self.control.active)
        self.assertEqual(self.link.send_keyboard.call_args.args[1:], ())
        self.assertEqual(self.link.request_mode.call_args.args[1], 0)

    def test_browser_loss_tracking_failure_stale_output_and_completion_stop(self):
        for cause in ('heartbeat', 'tracking', 'complete'):
            with self.subTest(cause=cause):
                self.setUpScenario()
                self.prepare()
                snapshot = self.control.worker.snapshot
                if cause == 'heartbeat':
                    self.clock += 1.
                elif cause == 'tracking':
                    snapshot.update(state='FAULT', error='lost tracking', ready=False)
                elif cause == 'hold':
                    snapshot.update(state='TRACKING_HOLD',error='Noisy scan rejected',ready=False)
                elif cause == 'stale':
                    snapshot.update(computed=self.clock-1)
                else:
                    snapshot['complete'] = True
                self.link.reset_mock()
                self.tick(mode=3, epoch=2)
                self.assertFalse(self.control.active)
                self.assertEqual(self.link.send_keyboard.call_args.args[1:], ())
                self.assertEqual(self.link.request_mode.call_args.args[1], 0)
                if cause == 'complete':
                    self.assertEqual(self.control.auto_error, 'Destination reached')


    def test_transient_delay_holds_zero_then_resumes_only_with_fresh_registered_data(self):
        self.prepare()
        self.tick()
        self.clock+=.1
        self.control.worker.snapshot.update(computed=self.clock,scan_received=self.clock)
        self.tick(mode=3,epoch=2)
        self.clock+=.25
        self.action('auto_heartbeat')
        self.control.worker.snapshot.update(computed=self.clock,scan_received=self.clock)
        self.tick(mode=3,epoch=2)
        self.assertEqual(self.link.send_keyboard.call_args.args[1:],(32,32))
        # Recent publication cannot make an expired measurement safe.
        self.control.worker.snapshot.update(computed=self.clock,scan_received=self.clock-.4)
        status=self.tick(mode=3,epoch=2)
        self.assertTrue(self.control.active)
        self.assertTrue(status['autonomy']['navigation_hold'])
        self.assertEqual(self.link.send_keyboard.call_args.args[1:],(0,0))
        self.assertEqual(status['wheel_pwm'],[0,0])
        self.clock+=.1
        self.control.worker.snapshot.update(state='TRACKING_HOLD',ready=False,error='Noisy registration')
        self.tick(mode=3,epoch=2)
        self.assertEqual(self.link.send_keyboard.call_args.args[1:],(0,0))
        self.clock+=.1
        self.control.worker.snapshot.update(state='FOLLOW',ready=True,error='',computed=self.clock,scan_received=self.clock)
        status=self.tick(mode=3,epoch=2)
        self.assertTrue(self.control.active)
        self.assertFalse(status['autonomy']['navigation_hold'])
        self.assertEqual(self.link.send_keyboard.call_args.args[1:],(32,32))

    def test_recovery_timeout_cancels_trip_and_operator_stop_cannot_be_undone(self):
        self.prepare()
        self.tick()
        self.clock+=.1
        self.tick(mode=3,epoch=2)
        self.control.worker.snapshot.update(ready=False,state='TRACKING_HOLD',error='Rejected scan')
        self.tick(mode=3,epoch=2)
        self.assertTrue(self.control.active)
        self.clock+=.61
        self.action('auto_heartbeat')
        self.link.reset_mock()
        self.tick(mode=3,epoch=2)
        self.assertFalse(self.control.active)
        self.assertIn('recovery timeout',self.control.auto_error)
        self.assertEqual(self.link.request_mode.call_args.args[1],0)
        self.control.worker.snapshot.update(ready=True,computed=self.clock,scan_received=self.clock)
        self.link.reset_mock()
        self.tick(mode=0,epoch=3)
        self.assertFalse(self.control.active)
        self.link.send_keyboard.assert_not_called()

    def test_stop_and_radio_takeover_win_during_a_temporary_hold(self):
        for stop in ('browser','radio'):
            self.setUpScenario()
            self.prepare()
            self.tick()
            self.clock+=.1
            self.tick(mode=3,epoch=2)
            self.control.worker.snapshot.update(ready=False,state='TRACKING_HOLD')
            self.tick(mode=3,epoch=2)
            self.assertTrue(self.control.active)
            if stop=='browser':
                self.action('stop')
            self.tick(mode=1 if stop=='radio' else 0,epoch=3)
            self.assertFalse(self.control.active)
            self.control.worker.snapshot.update(ready=True,computed=self.clock,scan_received=self.clock)
            self.tick(mode=0,epoch=4)
            self.assertFalse(self.control.active)

    def test_freshness_uses_measurement_budget_without_the_extra_250ms_cutoff(self):
        self.action('auto_map')
        snapshot=self.control.worker.get()
        snapshot.update(computed=self.clock-.30,scan_received=self.clock-.32)
        self.assertTrue(self.control._fresh(snapshot,self.clock))
        snapshot['scan_received']=self.clock-.36
        self.assertFalse(self.control._fresh(snapshot,self.clock))

    def setUpScenario(self):
        self.keyboard = KeyboardControl(64)
        self.control = RoverControl(self.keyboard, self.path, FakeWorker)
        self.tick()

    def test_takeover_and_receiver_stop_terminate_navigation_without_rearming(self):
        for mode in (0, 1):
            self.setUpScenario()
            self.prepare()
            self.tick()
            self.clock += .1
            self.tick(mode=3, epoch=2)
            self.link.reset_mock()
            self.tick(mode=mode, epoch=3)
            self.assertFalse(self.control.active)
            if mode == 1:
                self.link.request_mode.assert_not_called()

    def test_goal_or_reset_cannot_change_during_navigation(self):
        self.prepare()
        for op in ('auto_goal', 'auto_reset', 'auto_map'):
            with self.assertRaises(ValueError):
                self.action(op, map_id='map1', frame='map', x=1, y=1)
        with self.assertRaises(ValueError):
            self.action('auto_heartbeat', session='other')

    def test_map_reset_requires_stopped_and_invalidates_old_selection(self):
        self.action('auto_map')
        with self.assertRaises(ValueError):
            self.action('auto_reset')
        self.clock += 1.1
        self.tick()
        self.action('auto_reset')
        self.assertIsNone(self.control.goal)
        with self.assertRaises(ValueError):
            self.action('auto_goal', map_id='map1', frame='map', x=1, y=1)

    def test_pending_reset_or_goal_cannot_use_previous_map_snapshot(self):
        self.action('auto_map')
        self.control.revision += 1
        self.control.map_reset_pending=True
        with self.assertRaisesRegex(ValueError, 'reset'):
            self.action('auto_goal', map_id='map1', frame='map', x=1, y=1)

    def test_hardware_configuration_and_stale_localization_block_start(self):
        self.action('auto_map')
        self.action('auto_goal', map_id='map1', frame='map', x=1, y=1)
        self.control.cfg['hardware_confirmed'] = False
        with self.assertRaisesRegex(ValueError, 'physical settings'):
            self.action('auto_start', map_id='map1')
        self.control.cfg['hardware_confirmed'] = True
        self.control.worker.snapshot['computed'] -= 1
        with self.assertRaises(ValueError):
            self.action('auto_start', map_id='map1')

    def test_keyboard_does_not_require_lidar_or_config(self):
        self.path.unlink()
        self.action('arm')
        self.assertTrue(self.keyboard.armed)
        self.assertIsNone(self.control.worker)
        self.action('stop')
        with self.assertRaisesRegex(ValueError, 'Cannot start mapping'):
            self.action('auto_map')

    def test_slow_worker_does_not_hold_keyboard_or_stop_path(self):
        self.prepare()
        self.control.worker.snapshot['revision'] -= 1
        self.tick()  # Zero-only arming while waiting for mapper acknowledgement.
        self.clock += .6
        self.action('auto_heartbeat')
        self.link.reset_mock()
        self.tick(mode=3, epoch=2)
        self.assertTrue(self.control.active)
        self.assertEqual(self.link.send_keyboard.call_args.args[1:], (0,0))
        self.clock += 1.5
        self.action('auto_heartbeat')
        self.tick(mode=3,epoch=2)
        self.assertFalse(self.control.active)
        self.assertIn('acknowledge', self.control.auto_error)
        self.assertEqual(self.link.send_keyboard.call_args.args[1:], ())

    def test_new_request_wait_budget_does_not_use_original_drive_start(self):
        self.prepare();self.tick()
        self.clock+=.1;self.tick(mode=3,epoch=2)
        self.clock+=10;self.action('auto_heartbeat')
        self.control.revision+=1
        self.control.worker.snapshot.update(computed=self.clock,scan_received=self.clock)
        status=self.tick(mode=3,epoch=2)
        self.assertTrue(self.control.active,self.control.auto_error)
        self.assertEqual(status['state'],'WAIT_PLANNER')
        self.assertEqual(self.link.send_keyboard.call_args.args[1:],(0,0))
        self.clock+=.8;self.action('auto_heartbeat')
        self.control.worker.snapshot.update(revision=self.control.revision,state='PLANNING',pwm=(200,200))
        self.tick(mode=3,epoch=2)
        self.assertTrue(self.control.active)
        self.assertEqual(self.link.send_keyboard.call_args.args[1:],(0,0))
        self.clock+=.1;self.action('auto_heartbeat')
        self.control.worker.snapshot.update(state='FOLLOW',ready=True,computed=self.clock,scan_received=self.clock,pwm=(32,32))
        self.tick(mode=3,epoch=2)
        self.assertTrue(self.control.active)
        self.assertEqual(self.link.send_keyboard.call_args.args[1:],(32,32))


class RealMappingWorkerTests(unittest.TestCase):
    def test_scan_only_worker_follows_selected_destination_then_reports_arrival(self):
        from simulate import scene_scan
        cfg = json.loads((Path(__file__).resolve().parents[1]/'raspberry_pi/config.example.json').read_text())
        cfg['lidar_angle_sign'] = 1
        truth = [0., 0., 0.]
        sensors = []
        class Sensor:
            def __init__(self, _):
                self.closed = False
                sensors.append(self)
            def get(self):
                return scene_scan(tuple(truth), cfg, time.monotonic()-.08, [])
            def close(self):
                self.closed = True
        with patch('lidar.Lidar', Sensor):
            worker = MappingWorker(cfg)
            try:
                def until(predicate, timeout=4):
                    end = time.monotonic()+timeout
                    while time.monotonic() < end:
                        snapshot = worker.get()
                        if snapshot.get('state') == 'FAULT':
                            self.fail(snapshot['error'])
                        if predicate(snapshot):
                            return snapshot
                        time.sleep(.02)
                    self.fail(f'Worker timed out: {worker.get()}')
                until(lambda s: s.get('ready'))
                revision = worker.command(goal=(.55, 0.))
                until(lambda s: s.get('revision') == revision and s.get('reachable'))
                revision = worker.command(goal=(.55, 0.), running=True)
                deadline = time.monotonic()+12
                last = time.monotonic()
                while time.monotonic() < deadline:
                    snapshot = worker.get()
                    self.assertNotEqual(snapshot.get('state'), 'FAULT', snapshot.get('error'))
                    if snapshot.get('revision') == revision and snapshot.get('complete'):
                        break
                    now = time.monotonic()
                    dt = now-last
                    last = now
                    pwm = snapshot.get('pwm', (0, 0)) if snapshot.get('revision') == revision else (0, 0)
                    l = pwm[0]/64*cfg['max_wheel_mps']*.92
                    r = pwm[1]/64*cfg['max_wheel_mps']*.97
                    v, w = (l+r)/2, (r-l)/cfg['track_width_m']
                    truth[0] += v*math.cos(truth[2]+w*dt/2)*dt
                    truth[1] += v*math.sin(truth[2]+w*dt/2)*dt
                    truth[2] += w*dt
                    time.sleep(.05)
                self.assertTrue(snapshot.get('complete'), snapshot)
                self.assertEqual(snapshot['pwm'], (0, 0))
                self.assertLess(math.dist(truth[:2], (.55, 0.)), cfg['goal_tolerance_m']+.02)
                self.assertLess(math.dist(truth[:2], snapshot['pose'][:2]), .025)
            finally:
                worker.close()
        self.assertTrue(sensors[0].closed)
        self.assertFalse(worker.thread.is_alive())
