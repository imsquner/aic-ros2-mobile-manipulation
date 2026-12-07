import unittest
from heading_control import damped_heading
class HeadingTests(unittest.TestCase):
 def test_center_zero(self):self.assertEqual(damped_heading(0,0,6,0),0)
 def test_corrects_left_drift(self):self.assertLess(damped_heading(0,.1,6,0),0)
 def test_corrects_yaw(self):self.assertLess(damped_heading(.1,0,6,0),0)
 def test_damps_rotation(self):self.assertLess(damped_heading(0,0,6,.3),0)
 def test_bound(self):self.assertLessEqual(abs(damped_heading(2,3,0,-10)),1)
if __name__=='__main__':unittest.main()
