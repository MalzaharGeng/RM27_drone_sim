import json
from pathlib import Path
import tempfile
import unittest

from config import HERE, environment, profile
from pad_route import surveyed_route_home


class PadRouteTests(unittest.TestCase):
    def test_changes_only_horizontal_route_reference_for_recorded_start_offset(self):
        actual = (.170, -.757, -2.322)
        pad = [.2856, -.2351]
        rec = dict(pad_ne_m=pad, captured_mono_s=100., resets=[3, 2, 1])
        self.assertEqual(surveyed_route_home(actual, [3, 2, 1], rec, 101.), (*pad, actual[2]))

    def test_rejects_stale_changed_or_far_reference(self):
        home = (.170, -.757, -2.322)
        rec = dict(pad_ne_m=[.2856, -.2351], captured_mono_s=100., resets=[3, 2, 1])
        for invalid, resets, now in (
            (rec, [3, 3, 1], 101.), (rec, [3, 2, 1], 107.),
            ({**rec, "pad_ne_m": [.2, 2.]}, [3, 2, 1], 101.),
            ({**rec, "pad_ne_m": [.2, float("nan")]}, [3, 2, 1], 101.),
        ):
            with self.subTest(invalid=invalid, resets=resets, now=now), self.assertRaises(RuntimeError):
                surveyed_route_home(home, resets, invalid, now)

    def test_candidate_tightens_hover_dwell_without_relaxing_audit_limits(self):
        baseline = profile(HERE / "profile.json")
        candidate = profile(HERE / "profile_pad_reference.json")
        self.assertNotIn("arrival_est_speed_m_s", baseline["route"])
        self.assertEqual(candidate["route"]["arrival_est_speed_m_s"], .16)
        self.assertEqual(candidate["route"]["dwell_sim_s"], baseline["route"]["dwell_sim_s"])
        candidate["route"]["arrival_est_speed_m_s"] = .25
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "unsafe.json"
            path.write_text(json.dumps(candidate))
            with self.assertRaisesRegex(ValueError, "arrival_est_speed_m_s"):
                profile(path)

    def test_candidate_has_only_two_new_environment_options_relative_to_the_r03_default(self):
        baseline = environment(profile(HERE / "profile.json"))
        candidate = environment(profile(HERE / "profile_pad_reference.json"))
        changed = {key: (old, candidate[key]) for key, old in baseline.items()
                   if candidate[key] != old}
        self.assertEqual(changed, {"OUTBOUND_PAD_WAIT_HOLD": (0, 1), "OUTBOUND_USE_PAD_ANCHOR": (0, 1)})


if __name__ == "__main__":
    unittest.main()
