import csv
import json
from pathlib import Path
import unittest

from pressure_height import pressure_height_m
from stage2.continuous_height import measure


class HeightTests(unittest.TestCase):
    def test_noise_spike_replay_and_real_climb_bound(self):
        run=Path(__file__).resolve().parent/"evidence/direct_f04_continuous_live_20261203_01"
        info=json.loads((run/"first_failure_diagnosis.json").read_text())["new"]
        with (run/"raw_pressure.csv").open() as f:
            samples=[(int(p["exposure_us"]),float(p["pressure_pa"])) for p in csv.DictReader(f)]
        final=measure(samples,now=info["eval_sim_s"],baseline=info["pressure_zero_pa"],
                      stereo_m=info["truth_rel_z_m"],ceiling=.56)
        self.assertTrue(final.safe)
        height=pressure_height_m(final.bootstrap_pa,info["pressure_zero_pa"])
        dt=info["dt_sim_s"]
        prev=info["previous_filtered_m"]
        self.assertLess(prev+dt/(.28+dt)*(height-prev),.56)
        # Even unanimous low pressure cannot authorize flight above the
        # same altitude ceiling when the independent stereo sees the climb.
        self.assertFalse(measure(samples,now=info["eval_sim_s"],baseline=info["pressure_zero_pa"],
                                stereo_m=.57,ceiling=.56).safe)
        self.assertIsNone(measure(samples,now=40.,baseline=info["pressure_zero_pa"],
                                  stereo_m=.2,ceiling=.56))
