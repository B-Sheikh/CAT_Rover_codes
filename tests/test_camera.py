import math
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'raspberry_pi'))
try:
    import cv2
except ImportError:
    cv2=None
from camera import detect


@unittest.skipIf(cv2 is None,'Optional OpenCV is not installed')
class CameraTests(unittest.TestCase):
    def test_red_green_and_robot_bearing_sign(self):
        frame=np.zeros((480,640,3),dtype=np.uint8)
        cv2.circle(frame,(160,240),30,(0,0,255),-1)
        cv2.circle(frame,(480,240),30,(0,255,0),-1)
        d=detect(frame,550)
        self.assertGreater(d['red']['bearing_rad'],0)
        self.assertLess(d['green']['bearing_rad'],0)
        self.assertAlmostEqual(d['red']['bearing_rad'],math.atan2(160,550),places=4)

    def test_tiny_noise_ignored(self):
        frame=np.zeros((480,640,3),dtype=np.uint8)
        cv2.circle(frame,(160,240),2,(0,0,255),-1)
        self.assertEqual(detect(frame,550),{})


if __name__=='__main__':unittest.main()
