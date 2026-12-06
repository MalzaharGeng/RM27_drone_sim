import unittest

from stage2.continuous_nested_timing import fresh_nested_pose


class NestedTimingTests(unittest.TestCase):
    def test_completed_solve_can_cross_old_host_limit_with_recent_sim_exposure(self):
        self.assertTrue(fresh_nested_pose(sim_us=1_132_000,now_us=10_270_000,
                        exposure_us=1_000_000,receipt_us=10_000_000,published_us=10_250_000))

    def test_exposure_pipeline_mailbox_and_total_limits_are_independent(self):
        sample=dict(sim_us=1_130_000,now_us=10_270_000,exposure_us=1_000_000,
                    receipt_us=10_000_000,published_us=10_250_000)
        for invalid in (dict(sim_us=1_200_001),dict(sim_us=999_999),dict(published_us=10_270_001),
                        dict(published_us=9_999_999),dict(now_us=10_370_001),
                        dict(published_us=10_320_001,now_us=10_325_000),
                        dict(published_us=10_300_000,now_us=10_380_001),
                        dict(published_us=None)):
            with self.subTest(invalid=invalid):
                self.assertFalse(fresh_nested_pose(**(sample|invalid)))
