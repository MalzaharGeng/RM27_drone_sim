import unittest

from stage2.continuous_contact_wait import ContactWait
from stage2.continuous_flare_height import HeightCheck


GOOD_HEIGHT = HeightCheck("", .01, .02, None, .12, "disagrees")


class ContactWaitTests(unittest.TestCase):
    def sample(self, wait, time, **overrides):
        sample = dict(sample_us=round(time * 1e6) + 1, height=GOOD_HEIGHT,
                      xy_error_m=.010, velocity=(.01, .01, .02), centered=True)
        return wait.update(time, **(sample | overrides))

    def enter(self, wait):
        for t in (13., 13.10, 13.20, 13.30):
            self.assertFalse(self.sample(wait, t).enter)
        self.assertTrue(self.sample(wait, 13.40).enter)

    def test_wait_can_begin_without_tag_using_agreeing_fused_and_vio_height(self):
        self.enter(ContactWait())

    def test_near_pad_checks_require_alignment_speed_and_each_available_height(self):
        for invalid in (
            dict(height=HeightCheck("", .16, .16, None, None, "missing")),
            dict(height=HeightCheck("", .01, .02, .08, None, "missing")),
            dict(height=HeightCheck("", .01, None, None, None, "missing")),
            dict(height=HeightCheck("gross_pressure_disagreement_without_tag",
                                  .01, .02, None, .34, "disagrees")),
            dict(xy_error_m=.041),
            dict(velocity=(.055, 0., 0.)),
            dict(velocity=(0., 0., .05)),
            dict(centered=False),
        ):
            with self.subTest(invalid=invalid):
                wait = ContactWait()
                for i in range(7):
                    self.assertFalse(self.sample(wait, i * .10, **invalid).enter)
                self.assertIsNone(wait.started)

    def test_duplicates_gaps_and_a_failed_check_do_not_prove_dwell(self):
        wait = ContactWait()
        for i in range(10):
            self.assertFalse(self.sample(wait, i * .10, sample_us=1).enter)
        self.assertFalse(self.sample(wait, 1.).enter)
        self.assertFalse(self.sample(wait, 1.10).enter)
        self.assertFalse(self.sample(wait, 1.30).enter)
        self.assertFalse(self.sample(wait, 1.40).enter)
        self.assertFalse(self.sample(wait, 1.45, centered=False).enter)
        for t in (1.50, 1.60, 1.70, 1.80):
            self.assertFalse(self.sample(wait, t).enter)
        self.assertTrue(self.sample(wait, 1.90).enter)

    def test_airborne_and_contact_wait_have_separate_deadlines(self):
        wait = ContactWait()
        self.assertFalse(wait.deadline(15.49, 10.))
        self.assertEqual(wait.deadline(15.50, 10.), "terminal_airborne_flare_timeout")
        self.enter(wait)
        self.assertFalse(wait.deadline(15.50, 10.))
        self.assertFalse(wait.deadline(25.39, 10.))
        self.assertEqual(wait.deadline(25.40, 10.), "terminal_contact_confirmation_timeout")

    def test_wait_allows_small_noise_and_rejects_leaving_the_envelope(self):
        wait = ContactWait()
        self.enter(wait)
        self.assertFalse(self.sample(wait, 13.5, xy_error_m=.06).failure)
        # Brief visual misalignment still pauses descent in the controller;
        # the same locked target and absolute deadline remain in effect.
        self.assertFalse(self.sample(wait, 13.5, centered=False).failure)
        for invalid in (
            dict(xy_error_m=.066),
            dict(velocity=(0., 0., -.11)),
            dict(height=HeightCheck("", .10, .10, None, None, "missing")),
        ):
            with self.subTest(invalid=invalid):
                self.assertEqual(self.sample(wait, 13.6, **invalid).failure,
                                 "terminal_contact_wait_outside_envelope")
        self.assertEqual(wait.started, 13.40)


if __name__ == "__main__":
    unittest.main()
