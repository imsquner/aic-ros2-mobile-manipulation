"""The experimental acceleration argument must not alter robot physics."""
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET
import xacro

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / 'src/yzbot/mybot_description/urdf/originbot_with_rgbd_gazebo_arm.xacro'


def expanded(value):
    doc = xacro.process_file(str(MODEL), mappings={'controllers_file':'ros2_controllers.yaml',
                                                 'drive_accel':str(value)})
    return ET.fromstring(doc.toxml())


class DriveAccelTest(unittest.TestCase):
    def test_default_preserved_and_control_limit_is_configurable(self):
        a, b = expanded(1), expanded(6)
        ea, eb = a.find('.//max_wheel_acceleration'), b.find('.//max_wheel_acceleration')
        self.assertEqual(float(ea.text), 1)
        self.assertEqual(float(eb.text), 6)
        ea.text = eb.text = 'CONTROL_LIMIT'
        self.assertEqual(ET.tostring(a), ET.tostring(b))


if __name__ == '__main__':
    unittest.main()
