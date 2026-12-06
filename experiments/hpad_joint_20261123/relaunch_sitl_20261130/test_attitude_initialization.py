from dataclasses import replace
import math
import unittest

import numpy as np

from attitude_initialization import Attitude, Bootstrap, Handoff, Observations
from bootstrap_reference import HpadAlignment, StereoPose, Survey
from pressure_height import pressure_height_m


P0 = 101300.


def pressure_at(h):
    return P0 * (1 - h/44330.77)**(1/.190263)


class BootstrapTests(unittest.TestCase):
    def setUp(self):
        self.ground = Observations(0.,P0,.02,(0.,0.),(0.,0.),.02,.02,0.,
                                   (7,0),False,True,True)
        self.b = Bootstrap(self.ground,reference_pressure_pa=P0,hover_thrust=.5,
                           max_height_m=1.3,radius_m=.4)
        self.t = 0.

    def step(self, **changes):
        self.t = round(self.t+.05,5)
        f = replace(self.ground,t=self.t,pressure_pa=pressure_at(.80),airborne=True)
        return self.b.update(replace(f,**changes))

    def test_pure_pressure_relative_height(self):
        self.assertAlmostEqual(pressure_height_m(pressure_at(.8),P0),.8)
        self.assertAlmostEqual(pressure_height_m(P0,P0),0.)
        self.assertLess(pressure_height_m(P0+10,P0),0.)

    def test_vertical_and_horizontal_inputs_are_separate(self):
        neutral = self.step()
        displaced = self.step(stereo_ne=(.13,.11))
        self.assertGreater(displaced.pitch, neutral.pitch)
        self.assertLess(displaced.roll, neutral.roll)
        self.assertAlmostEqual(displaced.yaw,neutral.yaw)

    def test_stale_stereo_epoch_or_pressure_withdraws_instead_of_blind_climb(self):
        for change, value in (("stereo_age_s",.3),("pressure_age_s",.4),("epoch",(8,0)),
                              ("clearance_ok",False),("attitude_age_s",.9)):
            with self.subTest(change=change):
                self.setUp()
                self.assertIsNone(self.step(**{change:value}))
                self.assertEqual(self.b.phase,"WITHDRAW")

    def test_position_handoff_needs_stable_fusion_and_current_target(self):
        for _ in range(65):
            self.assertIsInstance(self.step(),Attitude)
        self.assertEqual(self.b.phase,"EXCITE")
        ready = dict(mature=True,ekf_healthy=True,aligned=True,local_ned=(1.,2.,-3.),
                     local_yaw=.2,local_velocity_ned=(0.,0.,0.),local_age_s=.05,horizontal_reset=(2,1,4))
        for _ in range(28):
            self.assertIsInstance(self.step(**ready),Attitude)
        self.assertIsInstance(self.step(**(ready|{"ekf_healthy":False})),Attitude)
        for _ in range(34):
            output = self.step(**ready)
        self.assertEqual(output,Handoff((1.,2.,-3.),.2))
        self.assertEqual(self.b.phase,"POSITION_REQUEST")
        follow = ready|dict(local_ned=(1.02,2.,-3.),position_active=True)
        self.assertEqual(self.step(**follow),output)
        self.assertEqual(self.b.phase,"POSITION")
        self.assertIsNone(self.step(**(follow|{"horizontal_reset":(3,1,4)})))

    def test_vio_maturity_drop_interrupts_the_full_handoff_window(self):
        for _ in range(55):
            self.step()
        ready = dict(mature=True,ekf_healthy=True,aligned=True,local_ned=(1.,2.,-3.),
                     local_yaw=.2,local_velocity_ned=(0.,0.,0.),local_age_s=.05,horizontal_reset=(2,1,4))
        for _ in range(25):
            self.assertIsInstance(self.step(**ready),Attitude)
        self.assertIsInstance(self.step(**(ready|{"mature":False})),Attitude)
        for _ in range(25):
            self.assertIsInstance(self.step(**ready),Attitude)

    def test_human_stop_preempts(self):
        self.assertIsNone(self.step(stop=True))
        self.assertEqual(self.b.reason,"human_stop")
        self.assertIsNone(self.step())

    def test_alignment_maps_metric_motion_and_rejects_wrong_exposure(self):
        # This optical frame is chosen as the stereo-world frame for the fixture.
        a = StereoPose(100_000,(0.,0.,0.),(1.,0.,0.,0.))
        tag = Survey(100_010,(10.,20.,2.),0.)
        align = HpadAlignment(a,tag,level_roll_pitch=(0.,0.))
        np.testing.assert_allclose(align.body_in_enu(a),tag.body_enu)
        forward = replace(a,sample_us=200_000,camera_xyz=(0.,0.,.20))
        np.testing.assert_allclose(align.body_in_enu(forward),(10.2,20.,2.))
        with self.assertRaises(ValueError):
            HpadAlignment(a,replace(tag,sample_us=300_000),level_roll_pitch=(0.,0.))


if __name__ == "__main__":
    unittest.main()
