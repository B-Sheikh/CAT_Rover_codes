import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
import checkpoint_drive as drive
from protocol import Telemetry

class RecoveryTests(unittest.TestCase):
    def run_main(self,actions,*,bad_open=False,reset_clock=False):
        clock=[1.];mode=[0];epoch=[1];statuses=[];requests=[];events=list(actions)
        cfg=json.loads((Path(__file__).resolve().parents[1]/'raspberry_pi/config.example.json').read_text())
        class Link:
            def __init__(self,*args):
                if bad_open:raise OSError('test missing port')
            def get(self):
                ms=round(clock[0]*1000)
                if reset_clock and clock[0]>1.3:ms-=1200
                return Telemetry(ms,epoch[0],mode[0],0,(0,)*4,(1500,1500,2000,2000),clock[0])
            def request_mode(self,pkt,value):
                requests.append(value)
                if mode[0]!=value:epoch[0]+=1
                mode[0]=value
            def send(self,pkt,l=0,r=0):
                if l or r:raise AssertionError('Unexpected movement in recovery test')
            def close(self):pass
        class Lidar:
            def __init__(self,*args):pass
            def get(self):raise RuntimeError('test LiDAR unplugged')
            def close(self):pass
        class Dashboard:
            def __init__(self,*args):pass
            def poll(self):
                if events and clock[0]>=events[0][0]:return events.pop(0)[1]
                return None
            def publish(self,s):statuses.append(s)
            def close(self):pass
        def sleep(_):
            clock[0]+=.05
            if clock[0]>3:raise KeyboardInterrupt()
        with tempfile.TemporaryDirectory() as d, patch.object(sys,'argv',['drive','--maps',d]), \
             patch.object(drive,'load_config',return_value=cfg),patch.object(drive,'SerialLink',Link), \
             patch.object(drive,'Lidar',Lidar),patch.object(drive,'Dashboard',Dashboard), \
             patch.object(drive.signal,'signal'),patch.object(drive.time,'monotonic',side_effect=lambda:clock[0]), \
             patch.object(drive.time,'sleep',side_effect=sleep):
            with self.assertRaises(KeyboardInterrupt):drive.main()
        return statuses,requests

    def test_disabled_auto_request_does_not_latch_navigation_and_manual_works(self):
        statuses,requests=self.run_main([(1,'auto'),(1.5,'manual')])
        self.assertTrue(any('AUTO request rejected' in s['notice'] for s in statuses))
        self.assertTrue(any(s['state']=='MANUAL_RC' for s in statuses))
        self.assertNotIn(2,requests)
        self.assertTrue(all(s['autonomous_state']!='FAULT' for s in statuses))

    def test_encoder_clock_fault_does_not_block_manual_request(self):
        statuses,requests=self.run_main([(1.5,'manual')],reset_clock=True)
        self.assertIn(1,requests)
        self.assertTrue(any(s['state']=='MANUAL_RC' and s['autonomous_state']=='FAULT' for s in statuses))

    def test_missing_port_keeps_diagnostic_dashboard_available(self):
        statuses,_=self.run_main([],bad_open=True)
        self.assertTrue(statuses)
        self.assertTrue(all('Cannot open controller_port' in s['error'] for s in statuses))

    def test_reset_rejected_in_manual_mode(self):
        statuses,_=self.run_main([(1,'manual'),(2.2,'reset')])
        self.assertTrue(any('Reset rejected' in s['notice'] for s in statuses))

    def test_origin_reset_recovers_navigation_only_while_stopped(self):
        statuses,_=self.run_main([(2.3,'reset')],reset_clock=True)
        self.assertTrue(any(s['autonomous_state']=='FAULT' for s in statuses))
        self.assertTrue(any('Origin reset' in s['notice'] and s['autonomous_state']=='PAUSED' for s in statuses))

if __name__=='__main__':unittest.main()
