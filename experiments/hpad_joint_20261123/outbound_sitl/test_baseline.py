"""Regression checks for configuration and the historical acceptance boundary."""
import copy
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from config import EXP, HERE, environment, profile


class BaselineTests(unittest.TestCase):
    def test_overrides_reach_the_launcher(self):
        cfg = copy.deepcopy(profile(HERE / "profile.json"))
        cfg["startup"].update(preflight_s=36, await_vio_s=51, tag_brake=True)
        cfg["route"].update(completion_hold_s=3, speed_m_s=.30)
        cfg["display"].update(observe=False, fps=22)
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "custom.json"
            path.write_text(json.dumps(cfg))
            env = environment(profile(path))
            self.assertEqual((env["SIM_PREFLIGHT_SECONDS"], env["SIM_AWAIT_VIO_SECONDS"],
                              env["SIM_COMPLETION_HOLD_SECONDS"], env["SIM_NAV_SPEED"],
                              env["HEADLESS_GZ"], env["DUAL_GUI_HZ"], env["PAD_TAG_BRAKE"]), (36, 51, 3, .30, 1, 22, 1))

    def test_invalid_parameters_are_rejected(self):
        defaults = profile(HERE / "profile.json")
        for group, key, value in (("route", "forward_m", 25), ("route", "speed_m_s", float("nan")),
                                  ("startup", "duration_s", True), ("startup", "preflight_s", 0),
                                  ("display", "observe", "false"), ("route", "misspelled_key", 1)):
            with self.subTest(key=key), tempfile.TemporaryDirectory() as temp:
                cfg = copy.deepcopy(defaults)
                cfg[group][key] = value
                path = Path(temp) / "invalid.json"
                path.write_text(json.dumps(cfg))
                with self.assertRaises(ValueError):
                    profile(path)

    def test_historical_audit_separates_planned_and_protection_landings(self):
        cases = (("39000", 0, "PREFIX_PASS"), ("38000", 0, "PREFIX_PASS"), ("37000", 1, "FAIL"), ("37300", 1, "FAIL"))
        for suffix, exit_code, verdict in cases:
            with self.subTest(suffix=suffix):
                run = EXP / f"auto_kf_dual_armor_tag_terminal_roundtrip_20261128_{suffix}"
                if not run.is_dir():
                    self.skipTest("historical SITL runs are retained outside source control")
                result = subprocess.run([sys.executable, str(HERE / "audit.py"), str(run), "--historical-prefix"],
                                        text=True, capture_output=True, check=False)
                self.assertEqual(result.returncode, exit_code, result.stdout + result.stderr)
                parsed = json.loads(result.stdout)
                self.assertEqual(parsed["verdict"], verdict)
                self.assertEqual(parsed["scope"], "historical_prefix")
                self.assertNotIn("evidence_error", parsed)


if __name__ == "__main__":
    unittest.main()
