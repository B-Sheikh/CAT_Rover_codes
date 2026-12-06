"""Timed station actions stop on loss of acknowledgement and hand off to drop."""
import unittest
from dataclasses import replace
import test_autonomy_web as fixtures
from excavation_cycle import validate_recipe, validate_drop_recipe, ExcavationCycle
from protocol import Telemetry

RECIPE={'verified':True,'lower':{'key':'k','seconds':2},'close':{'key':'j','seconds':2},'raise':{'key':'i','seconds':2}}

class CycleTests(unittest.TestCase):
    def test_drop_direction_and_duration_validation(self):
        self.assertIsNone(validate_drop_recipe(RECIPE))
        r=dict(RECIPE,open={'key':'l','seconds':2})
        self.assertEqual(validate_drop_recipe(r),[('open','l',2.)])
        for step in ({'key':'j','seconds':2},{'key':'l','seconds':0},{'key':'i','seconds':2}):
            with self.assertRaises(ValueError):validate_drop_recipe(dict(RECIPE,open=step))

    def packet(self,now,ack=True):
        return Telemetry(int(now*1000),2,3,0,(0,)*4,(0,)*4,now,True,ack)

    def test_durations_order_and_neutral_boundaries(self):
        c=ExcavationCycle(validate_recipe(RECIPE))
        self.assertEqual(c.tick(self.packet(0,False),0),((0,0),False))
        self.assertEqual(c.tick(self.packet(.1),.1),((0,0),False))
        self.assertEqual(c.tick(self.packet(.6),.6),((-255,0),False))
        self.assertEqual(c.tick(self.packet(2.61),2.61),((0,0),False))
        self.assertEqual(c.tick(self.packet(2.87),2.87),((0,255),False))
        self.assertEqual(c.tick(self.packet(4.88),4.88),((0,0),False))
        self.assertEqual(c.tick(self.packet(5.14),5.14),((255,0),False))
        self.assertEqual(c.tick(self.packet(7.15),7.15),((0,0),False))
        self.assertEqual(c.tick(self.packet(7.41),7.41),((0,0),True))

    def test_missing_confirmation_bad_times_and_same_direction_rejected(self):
        import copy
        for change in ('unverified','duration','direction'):
            r=copy.deepcopy(RECIPE)
            if change=='unverified':r['verified']=False
            if change=='duration':r['lower']['seconds']=float('nan')
            if change=='direction':r['raise']['key']='k'
            with self.assertRaises(ValueError):validate_recipe(r)

    def test_ack_loss_stops_instead_of_resuming_action(self):
        c=ExcavationCycle(validate_recipe(RECIPE));c.tick(self.packet(0),0)
        with self.assertRaisesRegex(RuntimeError,'disarmed'):c.tick(self.packet(.2,False),.2)

    def test_browser_pickup_sequence_holds_wheels_then_selects_drop(self):
        f=fixtures.SharedControlTests();f.setUp()
        try:
            f.action('auto_map');f.action('auto_goal',map_id='map1',frame='map',x=1,y=0)
            f.control.work_points={'pickup':(1,0),'drop':(2,0)}
            f.control.selected_work_point='pickup'
            f.control.packet=replace(f.control.packet,implements_enabled=True)
            f.action('auto_start',map_id='map1',excavation_recipe=dict(RECIPE,open={'key':'l','seconds':2}))
            f.tick();f.clock+=.1;f.tick(mode=3,epoch=2)
            f.control.worker.snapshot.update(complete=True)
            f.clock+=.25
            f.control.worker.snapshot.update(computed=f.clock,scan_received=f.clock)
            p=Telemetry(int(f.clock*1000),2,3,0,(0,)*4,(0,)*4,f.clock,True,False)
            f.action('auto_heartbeat');f.control.tick(f.link,p,f.clock)
            self.assertIsNotNone(f.control.excavation_cycle)
            for i in range(85):
                f.clock+=.1;f.action('auto_heartbeat')
                f.control.worker.snapshot.update(computed=f.clock,scan_received=f.clock)
                p=replace(p,ms=int(f.clock*1000),received=f.clock,implements_armed=True)
                f.control.tick(f.link,p,f.clock)
                if f.control.selected_work_point=='drop':break
                self.assertTrue(f.control.active,f.control.auto_error)
                self.assertEqual(f.link.send_keyboard.call_args.args[1:3],(0,0))
            self.assertEqual(f.control.goal,(2,0))
            self.assertEqual(f.control.selected_work_point,'drop')
            self.assertTrue(f.control.active)
            # Arrival at drop starts a new neutral handshake, then opens bucket
            # with wheels and boom stationary, and finishes disarmed.
            f.clock+=.1;f.action('auto_heartbeat')
            f.control.worker.snapshot.update(complete=True,computed=f.clock,scan_received=f.clock)
            p=replace(p,ms=int(f.clock*1000),received=f.clock,implements_armed=False)
            f.control.tick(f.link,p,f.clock)
            self.assertEqual(f.control.cycle_kind,'drop')
            opening=[]
            for _ in range(40):
                f.clock+=.1;f.action('auto_heartbeat')
                f.control.worker.snapshot.update(computed=f.clock,scan_received=f.clock)
                p=replace(p,ms=int(f.clock*1000),received=f.clock,implements_armed=True)
                f.control.tick(f.link,p,f.clock)
                if not f.control.active:break
                args=f.link.send_keyboard.call_args.args
                self.assertEqual(args[1:4],(0,0,0))
                opening.append(args[4])
            self.assertIn(-255,opening)
            self.assertFalse(f.control.active)
            self.assertIn('Mission complete',f.control.auto_error)
            self.assertEqual(f.link.request_mode.call_args.args[1],0)
        finally:f.doCleanups()
