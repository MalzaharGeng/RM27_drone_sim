from dataclasses import replace
import math
import unittest

from attitude_initialization import Bootstrap, Observations
from test_attitude_initialization import P0, pressure_at


class RightExcitationTests(unittest.TestCase):
    def setUp(self):
        self.f=Observations(0.,P0,.02,(0.,0.),(0.,0.),.02,.02,math.pi/2,
                            (0,1),False,True,True,vertical_acceleration_m_s2=0.)
        self.b=Bootstrap(self.f,reference_pressure_pa=P0,hover_thrust=.733,
                         max_height_m=1.24,radius_m=.2,target_height_m=.72,
                         measured_sitl_dynamics=True,excitation="right")

    def go(self,t,*,height=.72,right=0.,v_right=0.,airborne=True):
        return self.b.update(replace(self.f,t=t,pressure_pa=pressure_at(height),
                            stereo_ne=(-right,0.),stereo_velocity_ne=(-v_right,0.),airborne=airborne))

    def test_right_shift_blocks_excitation_until_measured_and_braking(self):
        for step in range(1,11):
            command=self.go(step*.05,height=0.,airborne=False)
            self.assertAlmostEqual(command.roll,0.)
        for step in range(11,54):
            self.go(step*.05)
        self.assertEqual(self.b.phase,"SHIFT_RIGHT")
        self.assertAlmostEqual(self.b.right_target,.065)
        self.assertIsNone(self.b.excite_at)
        self.go(2.7,right=.05,v_right=.15)
        self.assertIsNone(self.b.excite_at)
        self.go(2.75,right=.05,v_right=.10)
        self.assertEqual(self.b.phase,"EXCITE")

    def test_never_excites_when_sideways_motion_does_not_arrive(self):
        for step in range(1,130):
            if self.go(step*.05) is None:
                break
        self.assertEqual(self.b.reason,"right_shift_not_confirmed")
        self.assertIsNone(self.b.excite_at)

    def test_front_tag_profile_uses_a_lower_pressure_envelope(self):
        self.f=replace(self.f,lateral_acceleration_m_s2=0.,forward_acceleration_m_s2=0.)
        self.b=Bootstrap(self.f,reference_pressure_pa=P0,hover_thrust=.733,
                         max_height_m=.56,radius_m=.2,target_height_m=.302,
                         measured_sitl_dynamics=True,excitation="right_low",right_offset_m=.052)
        for step in range(1,28):
            self.go(step*.05,height=.30,right=0.)
        self.assertEqual(self.b.phase,"SHIFT_RIGHT")
        for step in range(28,58):
            self.go(step*.05,height=.30,right=.049)
            self.assertLessEqual(self.b.target[0],.35)
        self.assertEqual(self.b.phase,"EXCITE")
        self.assertLess(self.b.excite_at,2.)
        self.assertIsNone(self.go(2.90,height=.30,right=.06,airborne=False))
        self.assertEqual(self.b.reason,"lost_confirmed_airborne")
