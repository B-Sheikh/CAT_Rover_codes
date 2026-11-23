"""Exercise actual hardware-loop orchestration using explicit fake devices."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
import main as app
from protocol import Telemetry
from lidar import Scan
from stations import StationConfirmation


class MissionTests(unittest.TestCase):
    def run_loop(self, fail_scan=False):
        clock=[0.0];sent=[];requests=[];closed=[]
        class Link:
            latest=None
            def __init__(self,*args):pass
            def get(self):
                self.latest=Telemetry(int(clock[0]*1000)+100,2,2,0,(0,)*4,(1500,)*4,clock[0])
                return self.latest
            def send(self,p,l=0,r=0):sent.append((l,r))
            def close(self):closed.append('link')
        class Sensor:
            def __init__(self,*args):pass
            def get(self):
                if fail_scan and clock[0]>.5:return None
                return Scan(tuple((3.0,0.0) for _ in range(360)),clock[0],1)
            def close(self):closed.append('lidar')
        class FakeGrid:
            def __init__(self,*args):pass
            def update(self,*args):pass
        class Confirm:
            counts={}
            def request(self,index,name):requests.append(name)
            def poll(self,index):
                self.counts[index]=self.counts.get(index,0)+1
                return self.counts[index]>=4
        cfg=json.loads((Path(__file__).resolve().parents[1]/'raspberry_pi/config.example.json').read_text())
        cfg.update(hardware_confirmed=True,waypoints=[[0,0],[0,0]],waypoint_names=['dig','drop'])
        def sleep(seconds):
            clock[0]+=seconds
            if clock[0]>5:raise AssertionError('Mission did not terminate')
        with tempfile.TemporaryDirectory() as directory:
            config_path=Path(directory)/'config.json';config_path.write_text(json.dumps(cfg))
            argv=['main.py','--config',str(config_path),'--log',str(Path(directory)/'log.jsonl')]
            with contextlib.ExitStack() as stack:
                stack.enter_context(patch.object(sys,'argv',argv))
                stack.enter_context(patch.object(app,'SerialLink',Link))
                stack.enter_context(patch.object(app,'Lidar',Sensor))
                stack.enter_context(patch.object(app,'Grid',FakeGrid))
                stack.enter_context(patch.object(app,'StationConfirmation',Confirm))
                stack.enter_context(patch.object(app.time,'monotonic',lambda:clock[0]))
                stack.enter_context(patch.object(app.time,'sleep',sleep))
                stack.enter_context(patch.object(app.signal,'signal'))
                stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
                if fail_scan:
                    with self.assertRaisesRegex(RuntimeError,'LiDAR'):app.main()
                else:app.main()
        self.assertTrue(sent)
        self.assertTrue(all(pair==(0,0) for pair in sent),'Every station hold must command zero')
        self.assertEqual(set(closed),{'link','lidar'})
        return requests

    def test_excavation_then_drop_waits_for_confirmation(self):
        self.assertEqual(self.run_loop(),['dig','drop'])

    def test_sensor_failure_during_station_hold_stops_and_closes(self):
        self.run_loop(fail_scan=True)

    def test_station_rejects_wrong_confirmation(self):
        station=StationConfirmation();station.pending=0;station.results.put((0,False))
        with self.assertRaises(RuntimeError):station.poll(0)


if __name__=='__main__':unittest.main()
