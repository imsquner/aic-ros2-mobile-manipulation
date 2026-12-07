import importlib.util
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('lab_launcher',ROOT/'src/yzbot/start_competition.py')
launcher=importlib.util.module_from_spec(spec);spec.loader.exec_module(launcher)


class SamplingTest(unittest.TestCase):
    def test_slow_cli_samples_need_more_than_two_positions(self):
        c=object.__new__(launcher.CompetitionLauncher)
        c.dynamic_obstacle_names=('box1','box2')
        c._wait_process_alive=lambda *args:None
        c._wait_for_list_entries=lambda *args:None
        c._assert_process_alive=lambda *args:None
        c.log=lambda *args:None
        clock=[0.]
        def sample(name):
            clock[0]+=1.
            return ((.2 if clock[0]>4 else 0.) if name=='box1' else (.1 if clock[0]>=18 else .01),0.)
        c._get_entity_xy=sample
        with patch.object(launcher.time,'monotonic',side_effect=lambda:clock[0]),patch.object(launcher.time,'sleep',side_effect=lambda t:clock.__setitem__(0,clock[0]+t)):
            self.assertTrue(c._wait_dynamic_obstacles_ready())
        self.assertGreaterEqual(c.dynamic_obstacle_samples['box2']['movement_m'],.05)


if __name__=='__main__':unittest.main()
