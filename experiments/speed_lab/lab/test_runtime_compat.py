import os,sys,unittest
from pathlib import Path
from unittest.mock import patch
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src/yzbot/aic_task'))
from aic_task.scene_manager import load_scene,SceneError
class RuntimeCompatibility(unittest.TestCase):
 def test_default_still_rejects_outside_slot(self):
  with patch.dict(os.environ,{'AIC_SLOT_BOUNDARY_CHECK':'1'}):
   with self.assertRaisesRegex(SceneError,'outside the strict zone'):load_scene('world2',root/'src/yzbot/aic_task/config/scenes',root)
 def test_explicit_baseline_override_loads_independent_obstacles(self):
  with patch.dict(os.environ,{'AIC_SLOT_BOUNDARY_CHECK':'0'}):
   s=load_scene('world2',root/'src/yzbot/aic_task/config/scenes',root)
  self.assertEqual(s.obstacles_file.name,'obstacles.yaml')
  self.assertEqual(s.dynamic_obstacles,('moving_box_1','moving_box_2'))
if __name__=='__main__':unittest.main()
