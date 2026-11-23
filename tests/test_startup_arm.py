"""Persistent neutral startup readiness and explicit browser ownership."""
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
from keyboard_drive import KeyboardControl, startup_telemetry
from protocol import Telemetry


class Link:
    def __init__(self):self.events=[]
    def request_mode(self,pkt,mode):self.events.append(('R',mode))
    def send_keyboard(self,pkt,left=0,right=0,boom=0,bucket=0,implements=False):
        self.events.append(('K',left,right,boom,bucket,implements))


class StartupArmTests(unittest.TestCase):
    def setUp(self):
        self.clock=patch('keyboard_drive.time.monotonic',return_value=10.)
        self.now=self.clock.start();self.addCleanup(self.clock.stop)
        self.control=KeyboardControl(auto_arm=True);self.link=Link();self.seq=0

    def tick(self,now,mode=3,ack=True,fault=0):
        self.now.return_value=now
        pkt=Telemetry(int(now*1000),2 if mode==3 else 1,mode,fault,(0,)*4,(0,)*4,now,True,ack,0)
        return self.control.tick(self.link,pkt,now)

    def ready(self):
        self.tick(10.,mode=0,ack=False,fault=2)
        self.tick(10.05,ack=False)
        self.tick(10.10,ack=False)
        return self.tick(10.15)

    def send(self,op,keys=()):
        self.seq+=1
        self.control.accept(dict(op=op,keys=list(keys),session='browser',seq=self.seq,stamp=self.now.return_value))

    def test_boot_arms_both_and_holds_zero_without_browser(self):
        self.control.tick(self.link,None,9.)
        s=self.ready()
        self.assertTrue(s['ready'] and s['implements_ready'] and s['startup_armed'])
        for now in (11.,15.,25.):self.tick(now)
        self.assertTrue(self.control.armed)
        self.assertTrue(all(not any(e[1:5]) for e in self.link.events if e[0]=='K'))

    def test_browser_claim_requires_neutral_then_controls_both(self):
        self.ready()
        with self.assertRaises(ValueError):self.send('arm','j')
        with self.assertRaises(ValueError):self.send('state','w')
        self.send('arm');self.send('state','wj')
        s=self.tick(10.35)
        self.assertFalse(s['startup_armed'])
        self.assertEqual(self.link.events[-1],('K',255,255,0,255,True))

    def test_browser_loss_stops_outputs_then_restores_neutral_readiness(self):
        self.ready();self.send('arm');self.send('state','j')
        self.tick(10.2)
        s=self.tick(10.5)
        self.assertFalse(s['armed'])
        self.assertTrue(self.control.startup_pending)
        self.tick(10.55,mode=0,ack=False,fault=2)
        self.tick(10.6,ack=False);self.tick(10.65,ack=False)
        s=self.tick(10.7)
        self.assertTrue(s['startup_armed'] and s['implements_ready'])
        self.assertEqual(self.link.events[-1],('K',0,0,0,0,True))

    def test_hardware_fault_prevents_startup_arming(self):
        s=self.tick(10.,mode=0,fault=4)
        self.assertFalse(s['armed'])
        self.assertNotIn(('R',3),self.link.events)

    def test_startup_reset_recovers_an_enumerated_but_silent_controller(self):
        from types import SimpleNamespace
        clock=[0.]
        serial=SimpleNamespace(dtr=True,rts=None)
        class SilentUntilReset:
            ser=serial
            def get(self):
                return SimpleNamespace(received=clock[0]) if serial.rts is False else None
        with patch('keyboard_drive.time.monotonic',side_effect=lambda:clock[0]),patch('keyboard_drive.time.sleep',side_effect=lambda dt:clock.__setitem__(0,clock[0]+dt)):
            startup_telemetry(SilentUntilReset())
        self.assertFalse(serial.dtr)
        self.assertFalse(serial.rts)
        self.assertGreaterEqual(clock[0],2.)
