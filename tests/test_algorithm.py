"""Algorithm-only unit tests: tiny synthetic input fixtures, not a simulator."""
import unittest, json, math
from pathlib import Path
import numpy as np
import cv2
from algorithm.policy import Policy
from algorithm.vision import unpack, Perception
from algorithm.pid import PID
from algorithm.runtime import load_policy
from real_adapter import SensorAdapter, ActuatorAdapter, process_frame
ROOT=Path(__file__).resolve().parents[1]
CONFIG=json.loads((ROOT/'algorithm'/'calibration.json').read_text(encoding='utf-8'))
CAM=CONFIG['camera']
SENSORS={'t':0.,'dt':1/30,'leftM':0.,'rightM':0.,'leftMps':0.,'rightMps':0.,'gyroRadS':0.,'track':.155}
def raw(img):
    return {'w':img.shape[1],'h':img.shape[0],'format':'RGB888' if img.ndim==3 else 'GRAY8','pixels':img.tobytes()}
def lane_image():
    a=np.full((CAM['h'],CAM['w'],3),(40,63,133),dtype=np.uint8)
    cv2.fillConvexPoly(a,np.array([[82,56],[105,56],[187,119],[0,119]],dtype=np.int32),(240,240,240))
    return a
class AlgorithmTests(unittest.TestCase):
    def test_unpack_formats(self):
        a=lane_image();rgb,g=unpack(raw(a));np.testing.assert_array_equal(rgb,a)
        _,g2=unpack(raw(g));np.testing.assert_array_equal(g,g2)
    def test_calibrated_ipm_shape(self):
        mask,valid,_,_=Perception().ipm(raw(lane_image()),CAM)
        self.assertEqual(mask.shape,(39,61));self.assertGreater(int(valid.sum()),0)
        self.assertGreater(int((mask==1).sum()),0);self.assertGreater(int((mask==0).sum()),0)
    def test_no_road_stops(self):
        img=np.zeros((CAM['h'],CAM['w'],3),dtype=np.uint8)
        q=Policy(CONFIG).step(raw(img),SENSORS,CAM,CONFIG['options'])
        self.assertEqual(q['prediction'],'gap');self.assertEqual((q['left'],q['right']),(0.,0.))
    def test_dry_run_finite(self):
        q=process_frame(Policy(CONFIG),lane_image(),SENSORS,CONFIG)
        self.assertIn('prediction',q);self.assertTrue(math.isfinite(q['left']) and math.isfinite(q['right']))
    def test_policy_load_and_reset(self):
        p=load_policy(ROOT/'user_python_policy.py',CONFIG)
        self.assertIsInstance(p,Policy);p.reset();self.assertEqual(p.controller.stage,'lane')
    def test_wrong_dimensions(self):
        with self.assertRaises(ValueError):
            Policy(CONFIG).step(raw(np.zeros((20,20),dtype=np.uint8)),SENSORS,CAM,CONFIG['options'])
    def test_pid_limits_reset(self):
        p=PID(kp=5,ki=2,kd=.3,limit=.5,integral_limit=.3)
        for _ in range(30):self.assertLessEqual(abs(p.update(1.,.02)),.5)
        self.assertLessEqual(p.i,.3);p.reset();self.assertEqual(p.i,0.);self.assertIsNone(p.last)
    def test_hardware_is_deliberately_inactive(self):
        with self.assertRaises(NotImplementedError):SensorAdapter().read(.03)
        with self.assertRaises(NotImplementedError):ActuatorAdapter().command(.1,.1)
if __name__=='__main__':unittest.main()
