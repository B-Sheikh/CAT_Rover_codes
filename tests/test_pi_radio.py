import unittest
from unittest.mock import Mock
from dataclasses import replace
from protocol import Telemetry
from pi_radio import IBus, RadioControl, commands


def frame(c):
    b=bytearray([32,64])
    for v in list(c)+[1500]*8:b.extend(v.to_bytes(2,'little'))
    b.extend((0xffff-sum(b)).to_bytes(2,'little'))
    return b


class PiRadioTests(unittest.TestCase):
    def test_fragmented_noisy_stream_and_bad_checksum(self):
        r=IBus(); c=(1500,1500,1500,1500,1000,1000); b=frame(c)
        bad=bytearray(b);bad[8]^=1
        r.feed(b'noise'+bad+b[:13],1)
        self.assertIsNone(r.channels)
        r.feed(b[13:],1.01)
        self.assertEqual(r.channels,c)
        self.assertTrue(r.fresh(1.1));self.assertFalse(r.fresh(1.14))
        self.assertEqual(r.frames,1);self.assertGreater(r.bad,0)

    def test_neutral_interlock_ack_simultaneous_axes_and_loss_latch(self):
        r=RadioControl(); link=Mock()
        p=Telemetry(1000,1,0,2,(0,)*4,(0,)*4,1,True)
        def tick(c,t=1,pkt=None,fresh=True):
            return r.tick(link,replace(pkt or p,received=t),c,fresh,t)
        neutral=[1500]*4
        tick(neutral+[1500,2000]);self.assertEqual(r.phase,'DISARMED')
        tick(neutral+[1000,1000]);tick(neutral+[1000,2000])
        self.assertEqual(r.phase,'STOP_SEEN')
        tick(neutral+[1500,2000]);link.request_mode.assert_called_with(p,3)
        q=replace(p,mode=3,fault=0,epoch=2)
        tick(neutral+[1500,2000],1.1,q)
        self.assertEqual(link.send_keyboard.call_args.args[1:],(0,0,0,0,True))
        q=replace(q,implements_armed=True)
        tick(neutral+[1500,2000],1.4,q);self.assertEqual(r.phase,'DRIVING')
        self.assertEqual(tick([1500,2000,2000,1000,1500,2000],1.45,q),(200,200,255,-255))
        tick(neutral+[1500,2000],1.5,q,False)
        self.assertEqual(r.phase,'DISARMED');link.request_mode.assert_called_with(replace(q,received=1.5),0)
        tick(neutral+[1500,2000],1.6);self.assertEqual(r.phase,'DISARMED')

    def test_non_neutral_arming_and_epoch_change_stop(self):
        r=RadioControl(); link=Mock()
        p=Telemetry(1,1,0,2,(0,)*4,(0,)*4,1,True)
        for c in ((1500,1500,1500,1500,1000,1000),(1500,1500,1500,1500,1000,2000),(1500,2000,1500,1500,1500,2000)):
            r.tick(link,p,c,True,1)
        self.assertNotEqual(r.phase,'ARMING')
        r.phase='DRIVING';r.epoch=2
        r.tick(link,replace(p,mode=3,fault=0,epoch=3),(1500,)*4+(1500,2000),True,1)
        self.assertEqual(r.phase,'DISARMED')
        self.assertEqual(commands((2000,1500,1500,1500,1500,2000)),(200,-200,0,0))

    def test_actuator_hold_limit_requires_recentring(self):
        r=RadioControl();r.phase='DRIVING';r.epoch=2
        link=Mock()
        p=Telemetry(1,2,3,0,(0,)*4,(0,)*4,1,True,True)
        c=(1500,1500,2000,2000,1500,2000)
        self.assertEqual(r.tick(link,p,c,True,1)[2:],(255,255))
        self.assertEqual(r.tick(link,replace(p,received=11),c,True,11)[2:],(0,0))
        self.assertEqual(r.tick(link,replace(p,received=12),c,True,12)[2:],(0,0))
        r.tick(link,replace(p,received=13),(1500,)*4+(1500,2000),True,13)
        self.assertEqual(r.tick(link,replace(p,received=14),c,True,14)[2:],(255,255))
