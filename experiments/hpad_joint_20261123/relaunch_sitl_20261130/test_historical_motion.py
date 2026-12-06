import math
import unittest

from historical_motion import physical_motion


class HistoricMotionTests(unittest.TestCase):
    def test_early_pitch_is_inhibited_when_projected_motion_moves_outside(self):
        samples=[i/100 for i in range(130,470)]
        enabled=[physical_motion(t,0.,0.,amplitude=.047)[-1] for t in samples]
        suppressed=[physical_motion(t,.10,.23,amplitude=.047)[-1] for t in samples]
        self.assertGreater(max(enabled),1.2)
        self.assertLess(min(enabled),-1.2)
        self.assertEqual(set(suppressed),{0.})

    def test_late_motion_uses_physical_position_and_velocity_targets(self):
        rows=[physical_motion(i/100,0.,0.,amplitude=.047) for i in range(650,900)]
        self.assertLessEqual(max(abs(t[3]) for t in rows),.047)
        self.assertGreater(max(abs(t[4]) for t in rows),.11)
        self.assertLessEqual(max(abs(t[0]) for t in rows),.085)
        self.assertGreater(min(math.hypot(t[1],t[4]) for t in rows),.10)
        self.assertTrue(all(t[5]==0 for t in rows))
