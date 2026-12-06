import math
import unittest

from f04_outbound_route import Leg
from stage2.continuous_corridor import CorridorRecovery, projection


_LEAVE_BOARD_START=(24.512921769,7.994088013,1.6)
_LEAVE_BOARD_END=(24.18,7.966702317290552,2.1)
_LEAVE_BOARD=Leg(_LEAVE_BOARD_START,_LEAVE_BOARD_END,.165,.145)
# Round 26 corrected ENU recorded at the old immediate withdrawal.
_ROUND_26=(24.188748573036257,8.136550942714509,2.049033605116985)


class CorridorRecoveryTests(unittest.TestCase):
    def step(self, watch, sim, point=_ROUND_26, agrees=True, speed=.07, source_us=None):
        return watch.step(sim=sim,point=point,speed=speed,leg=_LEAVE_BOARD,previous=None,
                          agrees=agrees,source_us=round(sim*1e6) if source_us is None else source_us)

    def test_round_26_no_immediate_withdrawal_or_correction_on_disagreement(self):
        watch=CorridorRecovery()
        self.assertFalse(_LEAVE_BOARD.contains(_ROUND_26))
        first=self.step(watch,145.924,agrees=False)
        self.assertEqual(first.action,"HOLD")
        self.assertIsNone(first.target_enu)
        self.assertEqual(self.step(watch,147.80,agrees=False).action,"HOLD")
        final=self.step(watch,147.93,agrees=False)
        self.assertEqual(final.reason,"return_corridor_position_sources_disagree")
        self.assertEqual(final.action,"STOP")

    def test_checks_new_sources_then_corrects_and_resumes_same_leg(self):
        watch=CorridorRecovery()
        self.assertEqual(self.step(watch,145.924,agrees=False).action,"HOLD")
        # The same exposure repeatedly read by the controller cannot qualify.
        for i in range(5):
            self.assertEqual(self.step(watch,146.0+i*.04,source_us=146_000_000).action,"HOLD")
        for i in range(1,4):
            decision=self.step(watch,146.0+i*.08,speed=.18)
        self.assertEqual(decision.reason,"braking_before_correction")
        decision=self.step(watch,146.32)
        self.assertEqual(decision.action,"RECENTER")
        self.assertAlmostEqual(math.dist(_ROUND_26,decision.target_enu),.065)
        self.assertLess(math.dist(decision.target_enu,projection(_LEAVE_BOARD,_ROUND_26)),
                        math.dist(_ROUND_26,projection(_LEAVE_BOARD,_ROUND_26)))
        for i in range(1,5):
            d=self.step(watch,146.32+i*.1,point=decision.target_enu)
            self.assertEqual(d.action,"HOLD")
        self.assertEqual(self.step(watch,146.84,point=decision.target_enu).action,"RESUME")
        self.assertEqual(self.step(watch,146.94,point=decision.target_enu).action,"TRACK")

    def test_exceeding_recovery_boundary_still_stops_immediately(self):
        watch=CorridorRecovery()
        point=(_ROUND_26[0],_ROUND_26[1]+.04,_ROUND_26[2])
        d=self.step(watch,145.924,point=point)
        self.assertEqual((d.action,d.reason),("STOP","return_outside_surveyed_corridor"))

    def test_resume_requires_stable_interior_not_edge_jitter(self):
        watch=CorridorRecovery()
        for i in range(70):
            d=self.step(watch,100+i*.1)
        self.assertEqual(d.action,"RECENTER")
        d=self.step(watch,108.1)
        self.assertEqual((d.action,d.reason),("STOP","return_corridor_recovery_timeout"))
