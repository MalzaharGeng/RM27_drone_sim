import math
import unittest

from stage2.continuous_turn_recovery import TurnObservation, TurnRecovery, TurnSpace


class TurnRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.policy = TurnRecovery()

    def step(self, t, x, y=0, up=0, *, v=(0.,0.,0.), yaw=.4, stamp=None, angular_ok=True):
        camera = None if x is None else TurnObservation(round(t*1e6) if stamp is None else stamp,(x,y),up)
        return self.policy.step(sim=t,actual=(1.,2.,3.),heading=yaw,velocity=v,
                                observation=camera,angular_ok=angular_ok)

    def test_turn_uses_floor_lock_and_slows_before_recovery_is_needed(self):
        first = self.step(1.,.02)
        self.assertEqual(first.action,"TRACK")
        self.assertLess(first.target_ned[0],1.)
        self.assertEqual(first.yaw_rate_scale,0.)
        self.step(1.08,.022)
        near = self.step(1.16,.024,v=(.02,0.,0.))
        self.assertEqual(near.yaw_rate_scale,1.)
        self.step(1.24,.029)
        self.step(1.32,.034)
        drifting = self.step(1.40,.039,v=(.02,0.,0.))
        self.assertEqual(drifting.action,"TRACK")
        self.assertFalse(drifting.entered)
        self.assertLess(drifting.yaw_rate_scale,near.yaw_rate_scale)
        self.assertLess(drifting.velocity_feedforward_ned[0]-.02,0.)
        lost = self.step(1.48,None)
        self.assertIsNone(lost.target_ned)
        self.assertIsNone(lost.velocity_feedforward_ned)
        self.assertEqual(lost.yaw_rate_scale,0.)

    def test_recovery_can_resume_without_reaching_exact_anchor(self):
        self.step(1.,.095)
        for t,x in ((1.1,.092),(1.2,.083),(1.3,.070),(1.4,.059),(1.5,.052),(1.6,.048)):
            self.assertNotEqual(self.step(t,x).action,"RESUME")
        for t in (1.7,1.8,1.9,2.):
            self.assertNotEqual(self.step(t,.046).action,"RESUME")
        self.assertEqual(self.step(2.1,.046).action,"RESUME")

    def test_persistent_outward_motion_pauses_before_normal_drift_threshold(self):
        for t,x in ((1.,.027),(1.08,.042),(1.16,.052)):
            self.assertEqual(self.step(t,x).action,"TRACK")
        decision = self.step(1.24,.065,v=(.11,0.,0.))
        self.assertTrue(decision.entered)
        self.assertEqual(decision.action,"BRAKE")
        self.assertEqual(decision.yaw,.4)
        self.assertGreater(decision.outward_speed_m_s,.070)
        self.assertEqual(decision.target_ned,(1.,2.,3.))

    def test_early_brake_when_floor_and_px4_report_opposite_motion(self):
        self.policy = TurnRecovery(self.space())
        for t,x in ((1.,.021),(1.08,.024)):
            self.assertEqual(self.step(t,x,v=(-.085,0.,0.)).action,"TRACK")
        decision = self.step(1.16,.027,v=(-.085,0.,0.))
        self.assertTrue(decision.entered)
        self.assertEqual(decision.action,"BRAKE")
        self.assertEqual(decision.yaw,.4)
        self.assertGreater(decision.outward_speed_m_s,.025)
        self.assertLess(decision.velocity_feedforward_ned[0],-.085)
        self.assertGreater(decision.velocity_feedforward_ned[0],-.18)
        self.assertEqual(self.step(1.24,.36,v=(-.18,0.,0.)).reason,
                         "airborne_turn_insufficient_braking_room")

    def test_recenter_command_is_bounded_toward_anchor_and_holds_initial_yaw(self):
        self.assertTrue(self.step(1.,.09,.04,up=.08).entered)
        for t in (1.08,1.16):
            self.assertEqual(self.step(t,.09,.04,up=.08,yaw=.7).action,"BRAKE")
        action = self.step(1.24,.09,.04,up=.08,yaw=.7)
        self.assertEqual(action.action,"RECENTER")
        self.assertEqual(action.yaw,.4)
        n,e,d = action.target_ned
        self.assertLess(n,1.)
        self.assertLess(e,2.)
        self.assertGreater(d,3.)
        self.assertAlmostEqual(math.hypot(n-1.,e-2.),.055)
        self.assertLessEqual(d-3.,.028+1e-12)

    def test_resume_requires_fresh_quiet_samples_and_can_recover_again(self):
        self.step(1.,.09)
        for t in (1.10,1.20,1.30,1.40):
            self.step(t,.09)
        for t,x in ((1.50,.067),(1.60,.048),(1.70,.032),(1.80,.025),(1.90,.023),(2.,.022)):
            self.assertNotEqual(self.step(t,x).action,"RESUME")
        for t in (2.03,2.06,2.09):
            self.assertNotEqual(self.step(t,.022,stamp=2_000_000).action,"RESUME")
        self.assertNotEqual(self.step(2.10,.022,angular_ok=False).action,"RESUME")
        for t in (2.20,2.30,2.40,2.50,2.60):
            self.assertNotEqual(self.step(t,.022).action,"RESUME")
        self.assertEqual(self.step(2.70,.022).action,"RESUME")
        self.assertTrue(self.step(2.80,.09,yaw=.9).entered)

    def test_short_camera_gap_holds_pose_then_requalifies_flow(self):
        self.step(1.,.095)
        for t in (1.10,1.20,1.30):
            self.step(t,.095)
        hold = self.step(1.40,None,yaw=.7)
        self.assertEqual(hold.target_ned,(1.,2.,3.))
        self.assertIsNone(hold.velocity_feedforward_ned)
        self.assertEqual(self.step(1.45,None,yaw=.8).yaw,.4)
        # The valid images span only 0.20 s; their velocity is usable
        # immediately and the old, full braking dwell is not restarted.
        self.assertEqual(self.step(1.50,.085).action,"RECENTER")
        self.assertEqual(self.step(1.80,None).action,"HOLD")
        brake = self.step(1.90,.065)
        self.assertEqual(brake.action,"BRAKE")
        self.assertIsNone(brake.velocity_feedforward_ned)

    @staticmethod
    def space():
        return TurnSpace((0.,0.,0.),0.,(-.45,-.45,-.27),(.45,.45,.27))

    def test_surveyed_room_allows_slow_motion_past_legacy_limit(self):
        self.policy = TurnRecovery(self.space())
        d = self.step(1.,.216)
        self.assertEqual(d.action,"BRAKE")
        self.assertGreater(d.braking_room_m,0.)
        self.assertEqual(self.step(1.08,.36).reason,"airborne_turn_insufficient_braking_room")

    def test_reserve_alone_does_not_pause_a_centered_turn_with_no_outward_motion(self):
        # At the lower end of the usual hover height range, the vertical
        # reserve can be small while the aircraft is still stable.
        self.policy = TurnRecovery(TurnSpace((0.,0.,-.075),0.,(-.45,-.45,-.27),(.45,.45,.27)))
        d = self.step(1.,0.,stamp=850_000)
        self.assertLess(d.braking_room_m,.065)
        self.assertGreater(d.braking_room_m,0.)
        self.assertEqual(d.action,"TRACK")

    def test_remaining_braking_room_depends_on_motion_and_observation_age(self):
        q = TurnObservation(1_000_000,(0.,.22),0.)
        box = self.space()
        near = lambda time,rate: box.braking_room(sim=time,observation=q,camera_velocity=(0.,rate,0.),
                                                   local_velocity=(0.,0.,0.))
        self.assertGreater(near(1.02,.06),0.)
        self.assertLess(near(1.02,.17),0.)
        self.assertGreater(near(1.02,-.17),0.)
        self.assertLess(near(1.80,.06),near(1.02,.06))

    def test_brake_velocity_error_uses_camera_when_px4_reports_less_motion(self):
        self.policy = TurnRecovery(self.space())
        for t,x in ((1.,.02),(1.08,.035),(1.16,.049)):
            self.step(t,x)
        action = self.step(1.24,.063,v=(.025,0.,0.))
        self.assertEqual(action.action,"BRAKE")
        self.assertEqual(action.target_ned,(1.,2.,3.))
        self.assertGreater(action.camera_velocity_ned[0],.07)
        self.assertLess(action.velocity_feedforward_ned[0]-.025,-.07)
        self.assertLessEqual(math.hypot(*action.velocity_feedforward_ned[:2]),.18)

    def test_no_survey_keeps_old_bounds_and_recovery_budget(self):
        self.step(1.,.095)
        self.assertEqual(self.step(1.1,.206).reason,"airborne_turn_outside_drift_envelope")
        self.assertEqual(self.step(1.2,.05,up=.181).reason,"airborne_turn_outside_drift_envelope")
        self.assertEqual(self.step(13.01,.12).reason,"airborne_turn_recovery_timeout")


if __name__ == "__main__":
    unittest.main()
