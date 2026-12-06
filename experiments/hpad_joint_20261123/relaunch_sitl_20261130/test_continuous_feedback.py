from dataclasses import replace
import json
from pathlib import Path
import unittest

from stage2.continuous_feedback import Feedback, decide

ROOT=Path(__file__).resolve().parent
SUMMARY=ROOT/"evidence/direct_f04_three_trials_20261203_18_20/summary.json"

class FeedbackTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.runs=json.loads(SUMMARY.read_text())

    def frame(self,i):
        r=self.runs[i]
        a=r["last_received"]
        sim=r["failure"]["sim_s"]
        h=a["vio"]["raw"]["health"]
        ident=tuple(h[k] for k in ("instance_id","map_id","reference_epoch","clock_epoch","reset_counter"))
        reset=a["local_position"]["raw"]["epoch"]
        epoch=(tuple(reset),ident,a["vision"]["raw"]["epoch"])
        return Feedback(tuple(a["estimator_status_flags"]["raw"]["fusion"]),
                        a["estimator_status_flags"]["rx_age_ms"]/1000,
                        sim-a["estimator_status_flags"]["raw"]["sim_s"],
                        a["vio"]["rx_age_ms"]/1000,round(a["vio"]["exposure_age_ms"]*1000),
                        all(h[k] for k in ("tracking_valid","imu_initialized","inertial_ba2")),
                        h["navigation_ready"],h["airborne_fault"] or h["requires_disarm"],
                        epoch,epoch,all(a["local_position"]["raw"]["valid"]),True,True)

    def test_three_observed_races_hold_then_resume_on_new_feedback(self):
        for i in range(3):
            with self.subTest(run=i+18):
                x=self.frame(i)
                self.assertEqual(decide(x)[0],"HOLD")
                self.assertEqual(decide(replace(x, flag_rx_age=.05, health_frame_age_us=250_000))[0],"GO")

    def test_real_faults_do_not_get_a_hold_even_during_a_race(self):
        x=self.frame(1)
        faults=({"flags":(True,False,True)},{"flags":None},{"health_epoch":()},
                {"ev_current":False},{"local_valid":False},{"veto":True},
                {"agrees":False},{"health_age":.60},{"health_frame_age_us":790_000},
                {"flag_sim_age":1.31},{"flag_rx_age":2.90})
        for change in faults:
            with self.subTest(change=change):
                self.assertEqual(decide(replace(x,**change))[0],"STOP")

    def test_missing_visual_sample_is_not_reported_as_a_map_change(self):
        sample=self.frame(0)
        self.assertEqual(decide(replace(sample,health_epoch=(),ev_current=False)),
                         ("STOP","position_or_ev_not_current"))
        self.assertEqual(decide(replace(sample,health_epoch=("different",))),
                         ("STOP","reference_changed"))
