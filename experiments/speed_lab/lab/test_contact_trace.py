import unittest
from contact_trace import trace_delta


class TraceTest(unittest.TestCase):
    def test_same_world_counts_are_differenced(self):
        a={'pid':1,'ticks':100,'all_contacts':20,'robot_non_ground_contacts':3,'forbidden_robot_contacts':1}
        b={'pid':1,'ticks':200,'all_contacts':60,'robot_non_ground_contacts':8,'forbidden_robot_contacts':2}
        self.assertEqual(trace_delta(a,b)['forbidden_robot_contacts'],1)
        self.assertEqual(trace_delta(a,b)['messages'],100)
    def test_world_restart_cannot_look_like_zero_contacts(self):
        with self.assertRaises(ValueError):trace_delta({'pid':1,'ticks':10},{'pid':2,'ticks':100})
    def test_no_physics_coverage_is_invalid(self):
        with self.assertRaises(ValueError):trace_delta({'pid':1,'ticks':10},{'pid':1,'ticks':10})

if __name__=='__main__':unittest.main()
