import math
import unittest
from stage2.continuous_bootstrap_yaw import DURATION_S, heading_ready, sweep_angle


class BootstrapYawTests(unittest.TestCase):
    def test_sweep_returns_to_origin_without_exceeding_attitude_envelope(self):
        values=[sweep_angle(i/1000.) for i in range(round(1000*DURATION_S)+1)]
        self.assertEqual(values[0],values[-1])
        self.assertAlmostEqual(math.degrees(max(values)),13.)
        self.assertAlmostEqual(math.degrees(min(values)),-13.)
        self.assertLess(max(abs(b-a)*1000. for a,b in zip(values,values[1:])),math.radians(9.))

    def test_handoff_requires_completion_and_observed_heading(self):
        self.assertFalse(heading_ready(DURATION_S-.1,0.,0.))
        self.assertFalse(heading_ready(DURATION_S,math.radians(5),0.))
        self.assertTrue(heading_ready(DURATION_S,-math.pi+.01,math.pi-.01))
