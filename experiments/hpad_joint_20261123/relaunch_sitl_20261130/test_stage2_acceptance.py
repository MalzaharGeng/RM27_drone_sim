from dataclasses import replace
import unittest

from stage2.acceptance import FlipFeedback, FlipInterlock, TagSample, TerminalGate, can_arm, can_return
from relaunch_readiness import Ground, Recovery


ON_SIDE = Ground(True,True,True,True,89.,.1,True,.1,.01)
UPRIGHT = replace(ON_SIDE, tilt_deg=1.)
ZERO = (0.,)*4
SIGN = (0.,-300.,0.,350.)


class Stage2(unittest.TestCase):
    def test_result_without_mode_and_signed_output_does_not_confirm_flip(self):
        g = FlipInterlock(10.,20.)
        self.assertNotEqual(g.update(FlipFeedback(10.1,9,False,"SUCCESS",ZERO,UPRIGHT,True,True)),
                            "FLIP_CONFIRMED")
        self.assertEqual(g.update(FlipFeedback(20.1,9,False,"SUCCESS",ZERO,UPRIGHT,True,True)),
                         "FLIP_FAILED")

    def test_mode_output_success_then_independent_upright_and_zero(self):
        g = FlipInterlock(10.,20.)
        g.update(FlipFeedback(10.01,10,True,"NONE",SIGN,ON_SIDE,True,True))
        self.assertNotEqual(g.update(FlipFeedback(10.1,10,False,"SUCCESS",ZERO,ON_SIDE,True,True)),
                            "FLIP_CONFIRMED")
        for i in range(11):
            state = g.update(FlipFeedback(11.+i/10,10,False,"SUCCESS",ZERO,UPRIGHT,True,True))
        self.assertEqual(state,"FLIP_CONFIRMED")

    def test_failed_or_out_of_bounds_flip_latches(self):
        for result,clear in (("FAILED",True),("NONE",False)):
            g = FlipInterlock(10.,20.)
            g.update(FlipFeedback(10.01,10,True,"NONE",SIGN,ON_SIDE,True,True))
            self.assertEqual(g.update(FlipFeedback(10.2,10,True,result,SIGN,ON_SIDE,True,clear)),
                             "FLIP_FAILED")
            self.assertEqual(g.update(FlipFeedback(10.4,10,False,"SUCCESS",ZERO,UPRIGHT,True,True)),
                             "FLIP_FAILED")

    def test_no_arming_with_unrecovered_visual_reference(self):
        r = Recovery(UPRIGHT,True,True,True,True,(1,2,3),(1,2,3),200,100,.05,
                     True,True,True,True,True,True)
        opt = dict(imu_initialized=True,viba2=True,same_map_and_calibration=True,within_ground_window=True)
        self.assertTrue(can_arm(r,**opt))
        self.assertFalse(can_arm(r,**(opt|{"viba2":False})))
        self.assertFalse(can_arm(replace(r,actual_epoch=(1,2,4)),**opt))
        self.assertFalse(can_arm(replace(r,map_loaded_and_relocalized=False),**opt))

    def test_attitude_only_offboard_does_not_start_the_route(self):
        s=dict(armed=True,actual_offboard=True,actual_position_control=False,
               stabilized_airborne=True,frame_current=True)
        self.assertFalse(can_return(**s))
        self.assertTrue(can_return(**(s|{"actual_position_control":True})))

    def test_only_fresh_quality_down_id0_authorizes_descent(self):
        first = TagSample("down","tag36h11",0,1_000_000,1.,(1,),0,60.,80.,.7,.03,.05,.05)
        for substitute in (dict(tag_id=1),dict(camera="front"),dict(identity=(2,)),
                           dict(reprojection_px=1.51),dict(minimum_corner_border_px=19.9),
                           dict(received_mono_s=1.0)):
            g = TerminalGate((1,))
            for i in range(7):
                t=replace(first,exposure_us=1_000_000+i*100_000,received_mono_s=1.+i/10)
                self.assertEqual(g.update(t,now_us=t.exposure_us,now_mono_s=1.+i/10,
                                          position_offboard=True), i==6)
            t=replace(first,exposure_us=1_700_000,received_mono_s=1.7)
            self.assertFalse(g.update(replace(t,**substitute),now_us=1_700_000,now_mono_s=1.7,
                                      position_offboard=True))
        g=TerminalGate((1,))
        for i in range(10):
            self.assertFalse(g.update(first,now_us=1_000_000+i*100_000,now_mono_s=1.+i/10,
                                      position_offboard=True))
