import unittest
from speed_metrics import summarize, distance_needed


class SpeedMetricsTest(unittest.TestCase):
    def test_actual_displacement_and_simulation_time(self):
        rows = [{'t': i / 10, 'x': i * .8, 'y': 0} for i in range(21)]
        result = summarize(rows, 8)
        self.assertAlmostEqual(result['peak_actual_mps'], 8)
        self.assertGreaterEqual(result['sustained_seconds'], 1.9)

    def test_single_spike_cannot_pass(self):
        rows = [{'t': 0, 'x': 0, 'y': 0}, {'t': .1, 'x': .8, 'y': 0},
                {'t': .2, 'x': .8, 'y': 0}, {'t': .3, 'x': .8, 'y': 0}]
        self.assertLess(summarize(rows, 8)['sustained_seconds'], 1)

    def test_repeated_clock_ticks_are_coalesced_before_differencing(self):
        rows = [{'t': i / 10, 'x': i * .1 + j * .01, 'y': 0}
                for i in range(21) for j in range(10)]
        self.assertGreaterEqual(summarize(rows, 1)['sustained_seconds'], 1.9)

    def test_stale_sample_does_not_count_as_sustained(self):
        rows = [{'t': 0, 'x': 0, 'y': 0}, {'t': 2, 'x': 16, 'y': 0}]
        self.assertEqual(summarize(rows, 8)['sustained_seconds'], 0)

    def test_braking_reserve_includes_latency_and_margin(self):
        self.assertAlmostEqual(distance_needed(8, 2.5), 15.4)


if __name__ == '__main__':
    unittest.main()
