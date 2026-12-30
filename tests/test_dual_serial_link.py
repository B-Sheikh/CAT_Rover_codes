from dataclasses import replace
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
from dual_serial_link import DualSerialLink
from keyboard_drive import KeyboardControl
from protocol import Telemetry, frame, parse_telemetry

class Link:
 def __init__(self,role):
  self.latest=Telemetry(1000 if role==1 else 90000,2 if role==1 else 7,0,2,
   (11,12,13,14) if role==1 else (21,22,23,24),(0,0,0,0),100.,role==2,False,0,0,0,role)
  self.events=[];self.failure=False;self.closed=False
 def get(self):
  if self.failure:raise RuntimeError('USB disconnected')
  return self.latest
 def request_mode(self,p,mode):
  assert p.epoch==self.latest.epoch and p.ms==self.latest.ms
  self.events.append(('R',mode))
 def send_keyboard(self,p,left=0,right=0,boom=0,bucket=0,implements=False):
  assert p.epoch==self.latest.epoch and p.ms==self.latest.ms
  self.events.append(('K',left,right,boom,bucket,implements))
  if self.failure:raise RuntimeError('write failed')
 def send(self,p,l=0,r=0):self.events.append(('C',l,r))
 def close(self):self.closed=True

class DualSerialTests(unittest.TestCase):
 def setUp(self):
  self.w=Link(1);self.a=Link(2);self.links=iter((self.w,self.a));self.now=100.
  self.link=DualSerialLink('/wheel','/aux',link_factory=lambda _:next(self.links),clock=lambda:self.now)
  self.addCleanup(self.link.close)
 def keyboard(self):
  for l in (self.w,self.a):l.latest=replace(l.latest,mode=3,fault=0)
  return self.link.get()
 def test_merge_and_role_tag_parser(self):
  p=self.link.get();self.assertEqual(p.counts,(21,22,23,24));self.assertTrue(p.implements_enabled)
  self.a.latest=replace(self.a.latest,boom_output_pwm=255,bucket_output_pwm=-255)
  self.assertEqual(self.link.get().bucket_output_pwm,-255)
  p=parse_telemetry(frame('T,1000,7,3,0,0,0,0,0,0,0,0,0,1,1,0,255,-255,2'),100.)
  self.assertEqual(p.controller_role,2)
  with self.assertRaises(ValueError):parse_telemetry(frame('T,1000,7,3,0,0,0,0,0,0,0,0,0,1,1,0,255,-255,9'),100.)
 def test_routes_using_each_board_clock_and_epoch(self):
  p=self.keyboard();self.link.send_keyboard(p,255,-255,80,-90,True)
  self.assertEqual(self.w.events[-1],('K',255,-255,0,0,False))
  self.assertEqual(self.a.events[-1],('K',0,0,80,-90,True))
  self.link.request_mode(p,0)
  self.assertEqual(self.w.events[-1],('R',0));self.assertEqual(self.a.events[-1],('R',0))
 def test_waits_for_both_mode_acknowledgements(self):
  p=self.link.get();self.link.request_mode(p,3)
  self.w.latest=replace(self.w.latest,mode=3,fault=0,epoch=3)
  self.assertEqual(self.link.get().mode,0)
  self.a.latest=replace(self.a.latest,mode=3,fault=0,epoch=8)
  self.assertEqual(self.link.get().mode,3)
 def test_pending_arm_accepts_staggered_ack_with_receiver_absent(self):
  p=self.link.get();self.link.request_mode(p,3)
  self.w.latest=replace(self.w.latest,mode=3,fault=0,epoch=3)
  self.link.request_mode(p,3)
  p=self.link.get()
  self.assertEqual(p.mode,0)
  self.a.latest=replace(self.a.latest,mode=3,fault=0,epoch=8)
  self.link.request_mode(p,3)
  p=self.link.get()
  self.assertEqual(p.mode,3)
  self.link.send_keyboard(p,0,0,0,0,True)
  self.assertEqual(self.a.events[-1],('K',0,0,0,0,True))
 def wheels_only(self):
  p=self.link.get();self.link.request_mode(p,3)
  self.w.latest=replace(self.w.latest,mode=3,fault=0,epoch=3)
  p=self.link.get();self.assertEqual(p.mode,0)
  self.link.request_mode(p,3)
  # The waiting wheel board is fed zero commands so its watchdog stays quiet.
  self.assertEqual(self.w.events[-1],('K',0,0,0,0,False))
  self.now+=.4
  for l in (self.w,self.a):l.latest=replace(l.latest,received=self.now)
  return self.link.get()
 def test_deaf_excavator_board_leaves_wheels_usable_and_keeps_its_telemetry(self):
  p=self.wheels_only()
  self.assertEqual((p.mode,p.fault,p.implements_enabled,p.counts),(3,0,False,(21,22,23,24)))
  before=len(self.a.events);self.link.send_keyboard(p,50,60)
  self.assertEqual(self.w.events[-1],('K',50,60,0,0,False));self.assertEqual(len(self.a.events),before)
  with self.assertRaisesRegex(RuntimeError,'not accepting USB'):self.link.send_keyboard(p,0,0,10,0,True)
 def test_wheels_only_still_stops_when_excavator_telemetry_is_lost_or_wheels_stop(self):
  self.wheels_only();self.now+=.3
  self.w.latest=replace(self.w.latest,received=self.now)
  with self.assertRaisesRegex(RuntimeError,'telemetry lost'):self.link.get()
  self.assertEqual(self.w.events[-1],('R',0))
 def test_wheels_only_recovers_when_excavator_answers(self):
  p=self.wheels_only();self.link.request_mode(p,0)
  self.w.latest=replace(self.w.latest,mode=0,fault=2,epoch=4)
  p=self.link.get();self.link.request_mode(p,3)
  for l in (self.w,self.a):l.latest=replace(l.latest,mode=3,fault=0,epoch=l.latest.epoch+1)
  p=self.link.get();self.assertEqual(p.mode,3);self.assertTrue(p.implements_enabled)
 def test_competition_handles_staggered_ack_and_routes_implements_only_to_role_two(self):
  packet = self.link.get()
  self.link.request_competition_mode(packet)
  self.a.latest = replace(self.a.latest, mode=3, fault=0, epoch=8)
  self.link.request_competition_mode(packet)
  packet = self.link.get()
  self.w.latest = replace(self.w.latest, mode=2, fault=0, epoch=3, wheel_output_pwm=(0,)*4)
  self.link.request_competition_mode(packet)
  packet = self.link.get()
  self.link.send_competition(packet, 0, 0, boom=100, implements=True)
  self.assertEqual(self.w.events[-1], ('C', 0, 0))
  self.assertEqual(self.a.events[-1], ('K', 0, 0, 100, 0, True))
 def test_competition_blocks_both_directions_of_motion_interlock(self):
  for wheel_pwm, armed, wheel, boom in (((40,)*4, False, 0, 100), ((0,)*4, True, .1, 0)):
   with self.subTest(wheel_pwm=wheel_pwm, armed=armed):
    self.link.failure = None
    self.w.latest = replace(self.w.latest, mode=2, fault=0, wheel_output_pwm=wheel_pwm)
    self.a.latest = replace(self.a.latest, mode=3, fault=0, implements_armed=armed)
    packet = self.link.get()
    with self.assertRaises(RuntimeError):
     self.link.send_competition(packet, wheel, wheel, boom=boom, implements=bool(boom))
    self.assertEqual(self.w.events[-1], ('R', 0))
    self.assertEqual(self.a.events[-1], ('R', 0))
 def test_wrong_port_role_fails_closed(self):
  self.w.latest=replace(self.w.latest,controller_role=2)
  with self.assertRaisesRegex(RuntimeError,'role mismatch'):self.link.get()
  self.assertIn(('R',0),self.a.events)
 def test_legacy_firmware_rejected(self):
  self.w.latest=replace(self.w.latest,controller_role=0)
  with self.assertRaisesRegex(RuntimeError,'role mismatch'):self.link.get()
 def test_missing_initial_board_never_reports_ready(self):
  self.a.latest=None;self.assertIsNone(self.link.get())
 def test_loss_of_either_board_stops_other(self):
  for role in ('w','a'):
   with self.subTest(role=role):
    self.link.failure=None;self.w.failure=self.a.failure=False;self.keyboard()
    getattr(self,role).failure=True
    with self.assertRaises(RuntimeError):self.link.get()
    other=self.a if role=='w' else self.w
    self.assertIn(('K',0,0,0,0,False),other.events)
    self.assertEqual(other.events[-1],('R',0))
 def test_stale_telemetry_and_restart_latch_failure(self):
  self.keyboard();self.a.latest=replace(self.a.latest,received=99.)
  with self.assertRaisesRegex(RuntimeError,'telemetry lost'):self.link.get()
  self.a.latest=replace(self.a.latest,received=100.)
  with self.assertRaises(RuntimeError):self.link.get()
 def test_auxiliary_restart_detected_even_when_wheel_clock_increases(self):
  self.keyboard();self.a.latest=replace(self.a.latest,ms=10)
  with self.assertRaisesRegex(RuntimeError,'restarted'):self.link.get()
 def test_write_failure_stops_already_commanded_wheels(self):
  p=self.keyboard();self.a.failure=True
  # Simulate a write-only failure; telemetry remains valid.
  self.a.get=lambda:self.a.latest
  with self.assertRaises(RuntimeError):self.link.send_keyboard(p,255,255,255,255,True)
  self.assertEqual(self.w.events[-1],('R',0))
  self.assertIn(('K',0,0,0,0,False),self.w.events)
 def test_closed_loop_auto_keeps_excavator_stopped(self):
  p=self.link.get();self.link.request_mode(p,2)
  self.assertEqual(self.w.events[-1],('R',2));self.assertEqual(self.a.events[-1],('R',0))
 def test_requested_stop_allows_normal_receiver_absent_fault_and_rearm(self):
  p=self.keyboard();self.link.request_mode(p,0)
  for l in (self.w,self.a):l.latest=replace(l.latest,mode=0,fault=2,epoch=l.latest.epoch+1)
  stopped=self.link.get();self.assertEqual(stopped.mode,0)
  self.link.request_mode(stopped,3)
  self.assertEqual(self.w.events[-1],('R',3));self.assertEqual(self.a.events[-1],('R',3))
 def test_spontaneous_radio_stop_during_keyboard_stops_pair(self):
  self.keyboard();self.a.latest=replace(self.a.latest,mode=0,fault=2)
  with self.assertRaises(RuntimeError):self.link.get()
  self.assertEqual(self.w.events[-1],('R',0))
 def test_duplicate_port_rejected(self):
  with self.assertRaises(ValueError):DualSerialLink('/same','/same')
 def test_second_open_failure_closes_first(self):
  def factory(port):
   if port=='/aux':raise OSError('missing')
   return self.w
  with self.assertRaises(OSError):DualSerialLink('/wheel','/aux',link_factory=factory)
  self.assertTrue(self.w.closed)
 def test_keyboard_control_complete_handshake_and_neutral_aux_arm(self):
  c=KeyboardControl(auto_arm=True)
  # Respond to mode requests like two independent boards on different clocks.
  for l in (self.w,self.a):
   def request(p,mode,l=l):
    l.events.append(('R',mode))
    l.latest=replace(l.latest,mode=mode,epoch=l.latest.epoch+(mode!=l.latest.mode),fault=0)
   l.request_mode=request
  original=self.a.send_keyboard
  def aux_send(p,*args):
   original(p,*args)
   self.a.latest=replace(self.a.latest,implements_armed=args[-1] if args else False)
  self.a.send_keyboard=aux_send
  with patch('keyboard_drive.time.monotonic',side_effect=lambda:self.now):
   for _ in range(8):
    for l in (self.w,self.a):l.latest=replace(l.latest,received=self.now)
    status=c.tick(self.link,self.link.get(),self.now);self.now+=.05
   self.assertTrue(status['ready']);self.assertTrue(status['implements_ready'])
   c.owner='test';c.keys={'w','j'};c.last_input=self.now
   for l in (self.w,self.a):l.latest=replace(l.latest,received=self.now)
   c.tick(self.link,self.link.get(),self.now)
   self.assertEqual(self.w.events[-1],('K',200,200,0,0,False))
   self.assertEqual(self.a.events[-1],('K',0,0,0,255,True))
   c.disarm('stop');c.tick(self.link,self.link.get(),self.now)
   self.assertEqual(self.w.events[-1],('R',0));self.assertEqual(self.a.events[-1],('R',0))

# Verify the real serial reader and actual encoded output on two independent PTYs.
import importlib.util
import os
import select
import time
from protocol import unframe

@unittest.skipUnless(hasattr(os,'openpty') and importlib.util.find_spec('serial'),'PTY and pyserial required')
class DualPtyTests(unittest.TestCase):
 def test_real_usb_framing_routes_roles_and_independent_clocks(self):
  ports=[];masters=[]
  for _ in range(2):
   master,slave=os.openpty();self.addCleanup(os.close,master);self.addCleanup(os.close,slave)
   masters.append(master);ports.append(os.ttyname(slave))
  link=DualSerialLink(*ports);self.addCleanup(link.close)
  for master,body in zip(masters,('T,1000,2,3,0,1,2,3,4,0,0,0,0,0,0,0,0,0,1',
                                  'T,90000,7,3,0,0,0,0,0,0,0,0,0,1,1,0,0,0,2')):
   os.write(master,frame(body))
  deadline=time.monotonic()+1
  while time.monotonic()<deadline:
   p=link.get()
   if p:break
   time.sleep(.005)
  else:self.fail('Both role telemetry frames were not decoded')
  link.send_keyboard(p,200,-200,255,-255,True)
  output=[]
  for master in masters:
   raw=b'';deadline=time.monotonic()+1
   while b'\n' not in raw and time.monotonic()<deadline:
    if select.select([master],[],[],.05)[0]:raw+=os.read(master,1024)
   output.append(unframe(raw))
  self.assertEqual(output[0],['K','2','1','1000','200','-200'])
  self.assertEqual(output[1],['K','7','1','90000','0','0','255','-255','1'])

class DualConfigTests(unittest.TestCase):
 def test_examples_validate_and_single_profile_remains_compatible(self):
  from config import load_config
  root=Path(__file__).resolve().parents[1]
  self.assertEqual(load_config(root/'raspberry_pi/config.example.json')['controller_layout'],'single')
  dual=load_config(root/'raspberry_pi/config.dual.example.json')
  self.assertEqual(dual['controller_layout'],'dual')
  self.assertNotEqual(dual['controller_port'],dual['excavator_port'])
 def test_invalid_layout_and_same_ports_rejected(self):
  from config import load_config,validate
  root=Path(__file__).resolve().parents[1]
  cfg=load_config(root/'raspberry_pi/config.dual.example.json')
  with self.assertRaises(ValueError):validate(dict(cfg,controller_layout='guess'))
  with self.assertRaises(ValueError):validate(dict(cfg,excavator_port=''))
  with self.assertRaises(ValueError):validate(dict(cfg,excavator_port=cfg['controller_port']))
