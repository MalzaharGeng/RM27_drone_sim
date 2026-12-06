import json
import math

import numpy as np
import unittest
from dataclasses import replace

from stage2.continuous_tof_height import (
    HeightAid, SITL_PAD_CONTACT_M, SurfaceAnchor, climb_setpoint, landing_step, project, sim_time_at_wall,
)


BASE = 1_000_000
CONTACT = SITL_PAD_CONTACT_M


def ray(stamp=BASE, distance=.3, **kwargs):
    args = dict(stamp=stamp, now_us=stamp+16_000, attitude_sim_us=stamp+1_000, q=(1.,0.,0.,0.), ned=(4.,5.,-1.),
                distance=distance, lower=.02, upper=3.)
    return project(**dict(args, **kwargs))


class Projection(unittest.TestCase):
    def test_slow_render_keeps_simulation_time_delta(self):
        clocks=((1_000_000,5_000_000),(1_004_000,5_040_000),(1_008_000,5_068_000))
        self.assertEqual(sim_time_at_wall(clocks,5_020_000),1_002_000)
        self.assertEqual(sim_time_at_wall(clocks,5_040_000),1_004_000)
        self.assertIsNone(sim_time_at_wall(clocks,5_100_000))
        self.assertIsNone(sim_time_at_wall((clocks[0],(1_020_000,5_080_000)),5_040_000))

    def test_pose_and_fr_d_offset(self):
        straight = ray()
        self.assertEqual(straight.hit_ned[:2], (4.09,5.))
        self.assertAlmostEqual(straight.height_m,.309)
        half=math.radians(5)
        tilted=ray(q=(math.cos(half),0.,math.sin(half),0.))
        self.assertAlmostEqual(tilted.hit_ned[0],4.+.09*math.cos(2*half)+.309*math.sin(2*half))
        self.assertAlmostEqual(tilted.height_m,.309*math.cos(2*half)-.09*math.sin(2*half))

    def test_reject_bad_time_attitude_and_ranges(self):
        for kwargs in (
            dict(now_us=BASE+120_001), dict(now_us=BASE-1),
            dict(attitude_sim_us=BASE+55_001), dict(q=(.97,0.,.2431,0.)),
            dict(q=(1.3,0.,0.,0.)), dict(distance=.02), dict(distance=3.),
            dict(distance=math.inf), dict(ned=(0.,0.,math.nan)),
        ):
            with self.subTest(kwargs=kwargs):
                self.assertIsNone(ray(**kwargs))


class ContactBaseline(unittest.TestCase):
    def test_needs_distinct_consecutive_stable_samples(self):
        anchor=SurfaceAnchor()
        def take(stamp, d=.242):
            return anchor.collect(ray(stamp,d),visual_height=.215,expected_contact=CONTACT)
        for _ in range(20):
            self.assertIsNone(take(BASE))
        for offset in (40_000,80_000,120_000):
            self.assertIsNone(take(BASE+offset))
        self.assertIsNone(take(BASE+160_000,.42))
        for offset in (200_000,240_000,280_000,320_000):
            self.assertIsNone(take(BASE+offset))
        self.assertAlmostEqual(take(BASE+360_000),.036)
        self.assertAlmostEqual(take(BASE+500_000,.42),.036)

    def test_gap_resets_qualification(self):
        anchor=SurfaceAnchor()
        value=None
        for offset in (0,40_000,80_000,120_000,270_000):
            value=anchor.collect(ray(BASE+offset,.024),visual_height=0.,expected_contact=CONTACT)
        self.assertIsNone(value)


class CommandAid(unittest.TestCase):
    def apply(self, aid, stamp=BASE, residual=.08, height=.2, **kwargs):
        observation=ray(stamp,height+CONTACT+residual-.009)
        args=dict(dt=.04,anchor=CONTACT,ray=observation,height=height,surface_ok=True)
        return aid.update(**dict(args,**kwargs))

    def test_correction_has_right_sign_and_limit_in_both_phases(self):
        for sign in (-1,1):
            aid=HeightAid()
            for i in range(12):
                b,source,_=self.apply(aid,BASE+i*40_000,residual=.08*sign)
            self.assertAlmostEqual(b,.025*sign)
            self.assertEqual(source,"aided")
            self.assertAlmostEqual(climb_setpoint(-1.,b,ground_down=0.,target_up=1.),-1.+b)
            self.assertAlmostEqual(landing_step(.10,b),.055+b)
        self.assertEqual(climb_setpoint(0.,.025,ground_down=0.,target_up=1.),0.)
        self.assertAlmostEqual(climb_setpoint(-1.1,-.025,ground_down=0.,target_up=1.),-1.025)

    def test_no_new_frames_no_authority_and_loss_requires_requalification(self):
        aid=HeightAid()
        for _ in range(20):
            self.assertEqual(self.apply(aid)[:2],(0.,"qualifying"))
        for i in range(12):
            b,_,_=self.apply(aid,BASE+i*40_000)
        previous=b
        for i in range(6):
            b,source,_=self.apply(aid,ray=None)
            self.assertEqual(source,"unavailable")
            self.assertGreaterEqual(b,0.)
            self.assertLessEqual(previous-b,.004801)
            previous=b
        self.assertEqual(b,0.)
        self.assertEqual(self.apply(aid,BASE+540_000)[:2],(0.,"qualifying"))

    def test_reject_adjacent_surface_and_blind_zone_floor_echo(self):
        aid=HeightAid()
        self.assertEqual(self.apply(aid,surface_ok=False)[:2],(0.,"unavailable"))
        self.assertEqual(self.apply(aid,anchor=None)[:2],(0.,"unavailable"))
        self.assertEqual(self.apply(aid,height=0.,ray=ray(distance=.2100128))[:2],
                         (0.,"near_blind_or_out_of_range"))
        self.assertEqual(self.apply(aid,height=.03,ray=ray(distance=.024))[:2],
                         (0.,"near_blind_or_out_of_range"))
        self.assertEqual(self.apply(aid,height=.2,ray=ray(distance=.45))[:2],(0.,"disagrees"))

    def test_blind_gate_uses_exposure_not_local_sample_height(self):
        sample=ray(distance=.21)
        aligned=replace(sample,height_m=sample.height_m+.020,sample_shift_m=.020)
        self.assertEqual(self.apply(HeightAid(),height=.016,ray=aligned)[:2],
                         (0.,"near_blind_or_out_of_range"))

    def test_ros_float32_inputs_keep_anchor_and_height_feedback_serializable(self):
        anchor = SurfaceAnchor()
        control = HeightAid()
        for i in range(6):
            r = ray(BASE+i*40_000, distance=np.float32(.03),
                    q=np.asarray((1.,0.,0.,0.),dtype=np.float32),
                    ned=np.asarray((4.,5.,-1.),dtype=np.float32))
            value = anchor.collect(r,visual_height=np.float32(.003),expected_contact=CONTACT)
        self.assertAlmostEqual(value,.036)
        for i in range(6):
            b, source, measured = control.update(dt=.04,anchor=value,
                ray=ray(BASE+240_000+i*40_000,distance=.29),height=np.float32(.24),surface_ok=True)
        self.assertEqual(source,"aided")
        self.assertGreater(b,0.)
        json.dumps(dict(baseline=value,measured=measured,bias=b,hit=r.hit_ned),allow_nan=False)


if __name__=="__main__":
    unittest.main()
