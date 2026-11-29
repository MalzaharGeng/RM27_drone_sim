import unittest

from config import HERE, environment, profile
from pad_wait import pad_wait_active, wait_sticks


class PadWaitTests(unittest.TestCase):
    def test_corrects_drift_away_from_obstruction_and_bounds_commands(self):
        observation = dict(camera="down", exposure_us=1_000_000, yaw=0.0,
                           xyz=(.12, .32, .82), origin=(0., 0., 0.),
                           velocity=(.15, .25, 0.))
        roll, pitch = wait_sticks(observation, 1_050_000)
        self.assertTrue(0 < roll <= 155)
        self.assertTrue(-150 <= pitch < 0)
        self.assertIsNone(wait_sticks(observation, 1_250_000))
        self.assertIsNone(wait_sticks(dict(observation, camera="front"), 1_050_000))
        self.assertIsNone(wait_sticks(dict(observation, velocity=None), 1_050_000))
        self.assertIsNone(wait_sticks(dict(observation, xyz=(.12, .68, .82)), 1_050_000))

    def test_never_writes_after_handoff_or_abort(self):
        args = dict(armed=True, altitude=True, stop_since=20.,
                    stop_reason="max_duration_pause", vio_ready=False)
        self.assertTrue(pad_wait_active("EXCITE", **args))
        for state in ("INIT_SETTLE", "POSITION", "EXIT_CLIMB", "FAULT", "LAND"):
            with self.subTest(state=state):
                self.assertFalse(pad_wait_active(state, **args))
        for tweak in (dict(vio_ready=True), dict(armed=False), dict(altitude=False),
                      dict(stop_reason="no_init_progress"), dict(stop_since=None)):
            with self.subTest(tweak=tweak):
                self.assertFalse(pad_wait_active("EXCITE", **(args | tweak)))

    def test_successful_r03_default_is_unchanged(self):
        baseline = environment(profile(HERE / "profile.json"))
        candidate = environment(profile(HERE / "profile_pad_wait_hold.json"))
        changed = {key: (old, candidate[key]) for key, old in baseline.items()
                   if candidate[key] != old}
        self.assertEqual(changed, {"OUTBOUND_PAD_WAIT_HOLD": (0, 1)})


if __name__ == "__main__":
    unittest.main()
