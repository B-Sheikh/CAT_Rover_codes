import json
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
from config import validate,body_radius
from protocol import frame,unframe,parse_telemetry,Telemetry,delta32,command
from odometry import Odometry
from lidar import convert_scan,scan_usable
from navigation import Grid,follow,collision_free
from simulate import scene_scan


def config():
    return json.loads((Path(__file__).resolve().parents[1]/'raspberry_pi/config.example.json').read_text())


class ProtocolTests(unittest.TestCase):
    def test_known_crc(self):
        self.assertEqual(frame('123456789'),b'123456789*29B1\n')

    def test_corruption_and_truncation(self):
        for raw in (b'C,2,1,100,0,0*0000\n',frame('hello')[:-1],b'x*zzzz\n'):
            with self.assertRaises(ValueError):unframe(raw)

    def test_packet_and_bounds(self):
        p=parse_telemetry(frame('T,100,1,2,0,0,4294967295,0,0,1500,1500,2000,2000'),1)
        self.assertEqual(p.counts,(0,4294967295,0,0))
        self.assertEqual(unframe(command(p,4,-100,100))[:4],['C','1','4','100'])
        with self.assertRaises(ValueError):command(p,5,301,0)
        with self.assertRaises(ValueError):parse_telemetry(frame('T,100,1,3,0,0,0,0,0,1500,1500,2000,2000'),1)

    def test_wrap(self):
        self.assertEqual(delta32(3,0xfffffffe),5)
        self.assertEqual(delta32(0xfffffffe,3),-5)


class OdometryTests(unittest.TestCase):
    def test_forward_reverse_manual_and_duplicate(self):
        od=Odometry(config())
        def p(ms,n):return Telemetry(ms,1,1,0,(n,)*4,(1500,)*4,ms/1000)
        od.update(p(100,0));od.update(p(200,60))
        self.assertAlmostEqual(od.pose[0],math.pi*.12*.1)
        self.assertFalse(od.update(p(200,60)))
        od.update(p(300,0));self.assertAlmostEqual(od.pose[0],0)
        od.update(p(400,0xffffffc4));self.assertLess(od.pose[0],0)

    def test_reset_rejected(self):
        od=Odometry(config())
        od.update(Telemetry(1000,1,0,0,(0,)*4,(0,)*4,1))
        with self.assertRaises(RuntimeError):od.update(Telemetry(10,1,0,0,(0,)*4,(0,)*4,2))


class NavigationTests(unittest.TestCase):
    def setUp(self):self.c=config();self.c['lidar_angle_sign']=1;self.c['lidar_max_m']=8

    def test_scan_fail_closed(self):
        self.assertFalse(scan_usable(None,self.c,0))
        s=convert_scan([(15,i,2000) for i in range(360)],self.c,0)
        self.assertTrue(scan_usable(s,self.c,0.1))
        self.assertFalse(scan_usable(s,self.c,1))
        sparse=convert_scan([(15,i,2000) for i in range(180)],self.c,0)
        self.assertFalse(scan_usable(sparse,self.c,0))

    def test_turn_sign(self):
        l,r=follow((0,0,0),[(0,0),(0,1)],self.c)
        self.assertLess(l,0);self.assertGreater(r,0)

    def test_unknown_blocked_and_wall_detour(self):
        g=Grid(self.c)
        self.assertEqual(g.plan((0,0,0),(2,0)),[])
        g.free[:]=True
        for y in (-0.2,-0.1,0,0.1,0.2):
            cx,cy=g.cell(1,y);g.occupied[cy,cx]=True
        g.inflate();path=g.plan((0,0,0),(2,0))
        self.assertTrue(path);self.assertGreater(max(abs(y) for x,y in path),.4)
        self.assertTrue(all(g.clear(g.cell(*p)) for p in path))

    def test_no_corner_cut(self):
        g=Grid(self.c);g.allowed[:]=False
        g.allowed[50,50]=True;g.allowed[51,51]=True
        self.assertEqual(g.plan((*g.world((50,50)),0),g.world((51,51))),[])

    def test_live_obstacle_veto_and_map_bounds(self):
        g=Grid(self.c);g.free[:]=True;g.inflate()
        s=convert_scan([(15,i,200) for i in range(360)],self.c,0)
        self.assertFalse(collision_free((0,0,0),.1,.1,s,g,self.c))
        self.assertFalse(g.clear((-1,0)))

    def test_mapping_and_path(self):
        g=Grid(self.c);s=scene_scan((0,0,0),self.c,0,[])
        g.update((0,0,0),s)
        self.assertTrue(g.plan((0,0,0),(2,0)))

    def test_bad_config(self):
        self.c['counts_per_rev'][0]=0
        with self.assertRaises(ValueError):validate(self.c)


if __name__=='__main__':unittest.main()
