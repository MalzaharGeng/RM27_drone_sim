import unittest

from stage2.continuous_tag_descent import DescentCheck, DescentWatch
from stage2.acceptance import TagSample, TerminalGate


class DescentFeedbackTests(unittest.TestCase):
    def test_round_25_missed_poll_pauses_then_resumes_past_16_seconds(self):
        gate=TerminalGate((1,))
        def accept(exposure, now):
            tag=TagSample("down","tag36h11",0,exposure,1.,(1,),0,200.,80.,.6,.002,.001,.002)
            decision=watch.check(now_us=now,exposure_us=exposure)
            self.assertTrue(decision.use_tag)
            self.assertFalse(decision.reset_window)
            return gate.update(tag,now_us=now,now_mono_s=1.01,position_offboard=True)
        # Warm the qualification window with the recorded 80 ms camera cadence.
        watch=DescentWatch(start_us=188_444_000,exposure_us=204_484_000)
        for t in range(204_484_000,205_044_001,80_000):
            eligible=accept(t,t+10_000)
        self.assertTrue(eligible)
        self.assertEqual(watch.check(now_us=205_120_000,exposure_us=None),DescentCheck())
        self.assertEqual(watch.last_us,205_044_000)
        self.assertFalse(watch.check(now_us=205_124_000,exposure_us=205_044_000).use_tag)
        self.assertTrue(accept(205_124_000,205_152_000))

    def test_recovery_after_a_real_frame_gap_requires_new_qualification(self):
        watch=DescentWatch(start_us=188_444_000,exposure_us=205_044_000)
        result=watch.check(now_us=205_440_000,exposure_us=205_404_000)
        self.assertEqual(result,DescentCheck(use_tag=True,reset_window=True))
        self.assertEqual(watch.last_us,205_404_000)

    def test_stale_or_out_of_order_frames_cannot_postpone_loss_timeout(self):
        watch=DescentWatch(start_us=188_444_000,exposure_us=205_044_000)
        for now, exposure in ((205_120_000,205_124_000),(205_124_000,205_000_000),
                              (205_250_000,205_044_000)):
            self.assertFalse(watch.check(now_us=now,exposure_us=exposure).use_tag)
            self.assertEqual(watch.last_us,205_044_000)
        self.assertEqual(watch.check(now_us=205_595_000,exposure_us=None).failure,
                         "down_tag_observation_missing_or_stale")

    def test_total_descent_watchdog_is_independent_of_good_frames(self):
        watch=DescentWatch(start_us=188_444_000,exposure_us=218_400_000)
        self.assertEqual(watch.check(now_us=218_444_001,exposure_us=218_440_000).failure,
                         "tag_flare_qualification_timeout")
