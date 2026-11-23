import json
import math
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace as NS
import xml.etree.ElementTree as E
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
from gazebo_io import joint_counts,scan_from_message
from health import explain
from protocol import Telemetry
from lidar import scan_usable

ROOT=Path(__file__).resolve().parents[1]
def config():return json.loads((ROOT/'raspberry_pi/config.example.json').read_text())

class ESP32GazeboTests(unittest.TestCase):
    def test_fault_explanation_includes_actual_channels_and_counts(self):
        p=Telemetry(1000,1,0,4,(1,2,3,4),(1500,1500,2000,2000),1)
        report=explain(config(),p,None,1.1)
        self.assertTrue(any('HARDWARE_CONFIRMED' in s for s in report['reasons']))
        self.assertEqual(report['encoder_counts_FL_RL_FR_RR'],[1,2,3,4])
        self.assertEqual(report['rc_ch1_ch2_ch5_ch6'],[1500,1500,2000,2000])

    def test_missing_telemetry_is_actionable(self):
        report=explain(config(),None,None,1)
        self.assertTrue(any('controller_port' in s for s in report['reasons']))

    def test_measured_joints_supply_counts_in_correct_order(self):
        msg=NS(joint=[NS(name=name,axis1=NS(position=angle)) for name,angle in
                      [('rr_joint',-math.pi),('fl_joint',2*math.pi),('fr_joint',math.pi),('rl_joint',0)]])
        self.assertEqual(joint_counts(msg,[600]*4),(600,0,300,(-300)&0xffffffff))
        msg.joint.pop()
        with self.assertRaises(ValueError):joint_counts(msg,[600]*4)

    def test_gazebo_scan_does_not_use_ground_truth_pose_or_hardware_angle_sign(self):
        msg=NS(angle_min=0,angle_step=math.pi/180,range_min=.12,range_max=6,ranges=[2]*360)
        scan=scan_from_message(msg,config(),1)
        self.assertTrue(scan_usable(scan,config(),1))
        self.assertAlmostEqual(scan.points[90][0],0,places=5)
        self.assertAlmostEqual(scan.points[90][1],2,places=5)
        msg.ranges=[math.inf]*360
        self.assertFalse(scan_usable(scan_from_message(msg,config(),1),config(),1))

    def test_world_wiring_and_geometry(self):
        root=E.parse(ROOT/'gazebo/course.sdf').getroot()
        rover=root.find("world/model[@name='cat_rover']")
        drive=rover.find("plugin[@name='gz::sim::systems::DiffDrive']")
        self.assertEqual([e.text for e in drive.findall('left_joint')],['fl_joint','rl_joint'])
        self.assertEqual([e.text for e in drive.findall('right_joint')],['fr_joint','rr_joint'])
        self.assertEqual(float(drive.findtext('wheel_radius')),.06)
        self.assertEqual(float(drive.findtext('wheel_separation')),.4)
        self.assertIsNotNone(root.find("world/plugin[@name='cat::CommandWatchdog']"))
        self.assertEqual(rover.findtext("link/sensor[@type='gpu_lidar']/topic"),'/cat/scan')
        self.assertEqual(rover.findtext("plugin[@name='gz::sim::systems::JointStatePublisher']/topic"),'/cat/joints')

    def test_gpio_map_is_unique_and_output_capable(self):
        import re
        cfg=(ROOT/'esp32/rover_controller/HardwareConfig.h').read_text()
        definitions={name:int(value) for name,value in re.findall(r'\b([A-Z][A-Z0-9_]*)\s*=\s*(\d+)',cfg)}
        arrays={name:[int(x) for x in values.split(',')] for name,values in
                re.findall(r'(ENC_[AB])\[4\]=\{([\d,]+)\}',cfg)}
        inputs=arrays['ENC_A']+arrays['ENC_B']+[definitions['IBUS_RX']]
        output_names=('FL_RPWM','FL_LPWM','FR_RPWM','FR_LPWM','RL_PWM','RL_DIR','RR_PWM','RR_DIR',
                      'FL_REN','FL_LEN','FR_REN','FR_LEN')
        outputs=[definitions[name] for name in output_names]
        self.assertEqual(len(set(inputs+outputs)),len(inputs+outputs))
        outputs += [definitions[n] for n in ('BOOM_DIR','BOOM_PWM','BUCKET_PWM','BUCKET_DIR','BUCKET2_PWM')]
        self.assertEqual(len(set(inputs+outputs)),len(inputs+outputs))
        self.assertFalse(set(inputs+outputs)&{0,19,20,43,44,45,46,*range(22,38)})
        self.assertTrue(all(1<=p<=18 or p==21 or 38<=p<=42 or p in (47,48) for p in outputs))
        self.assertEqual([definitions[n] for n in ('FL_REN','FL_LEN','FR_REN','FR_LEN')],[1,2,39,40])
        self.assertEqual([definitions[n] for n in ('BOOM_DIR','BOOM_PWM','BUCKET_PWM','BUCKET_DIR')],[42,3,47,38])
        self.assertEqual(definitions['BUCKET2_PWM'],48)
        self.assertEqual(definitions['BUCKET2_PWM_PERCENT'],100)
        self.assertIn('ENC_A[4]={4,5,6,7}',cfg)
        self.assertIn('ENC_B[4]={8,9,10,11}',cfg)
        self.assertIn('MANUAL_ONLY=true',cfg)
        self.assertIn('ENCODERS_ENABLED=false',cfg)
        self.assertNotIn('ESTOP_PIN',cfg)
        self.assertRegex(cfg,r'constexpr bool HARDWARE_CONFIRMED=(true|false);')
        self.assertIn('CALIBRATION_CONFIRMED=false',cfg)

if __name__=='__main__':unittest.main()
