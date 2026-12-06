import math
import unittest

from direct_mission import Frame, Mission
from relaunch_readiness import Ground
from return_3m import FlightSample


class Driver:
    def __init__(self, *, mission=None):
        self.m = mission or Mission((0., 0.))
        self.t = 0.

    def step(self, *, dt=.1, sample_us=None, start=True, stop=False, fresh=True,
             armed=False, offboard=False, landed=True, contact=None, settled=True, tilt=0.,
             quiet=True, pos=(10., 0., 0.), yaw=0., speed=(0., 0., 0.), healthy=True,
             authority=False, ack=False, site=False, route=False, recovery=False, replan=False,
             flip_clear=False, flip_result=None, inhibited=False, hard=False, epoch=(1,)):
        self.t = round(self.t+dt, 6)
        contact = landed if contact is None else contact
        ground = Ground(landed, contact, not armed, not offboard, tilt, 0., quiet, 0., 0.)
        p = FlightSample(self.t, epoch, pos, speed, yaw, 0., armed, landed, contact,
                         healthy, True, True)
        now_us = int(self.t * 1e6)
        return self.m.step(Frame(now=self.t, start=start, human_stop=stop, fresh=fresh,
             armed=armed, offboard=offboard, landed=landed, contact=contact, ground=ground,
             settled_contact=settled, inhibited=inhibited, hard_failure=hard, pose=p,
             pose_us=now_us if sample_us is None else sample_us, observation_us=now_us,
             reference_ok=healthy, authority=authority, arm_accepted=ack, board_site=site,
             outbound_reached=route, recovery_pose_ok=recovery, replan_ok=replan,
             flip_clear=flip_clear, flip_result=flip_result))

    def authorize(self):
        for signal in (False, False, False, True, True):
            self.step(start=signal)
        return self.step()

    def arm(self, **kw):
        self.step(**kw)  # prestream until a fresh lease is granted
        self.assert_intent(self.step(offboard=True, authority=True, **kw), "ARM")
        self.assert_intent(self.step(offboard=True, authority=True, **kw), "HOLD_SETPOINT")
        return self.step(armed=True, offboard=True, authority=True, ack=True, **kw)

    @staticmethod
    def assert_intent(intent, name):
        if intent.kind != name:
            raise AssertionError(f"{intent} expected {name}")

    def fly(self, **overrides):
        options = dict(armed=True, offboard=True, authority=True, landed=False, settled=False,
                       pos=(10., 0., -1.2))
        options.update(overrides)
        return self.step(**options)

    def outbound(self):
        self.assert_intent(self.authorize(), "PRESTREAM")
        self.assert_intent(self.arm(), "CLIMB")
        for _ in range(18):
            out = self.fly()
        self.assert_intent(out, "FOLLOW_BOARD_ROUTE")


class DirectMissionTests(unittest.TestCase):
    def test_start_high_and_reconnect_never_arm(self):
        h = Driver()
        for level in (True, True, True, False, False, False, None, True, True, True):
            self.assertEqual(h.step(start=level).phase, "WAIT_START")
        self.assertEqual(h.authorize().phase, "ACQUIRE")

    def test_start_when_live_preflight_missing_never_emits_motion(self):
        h = Driver(mission=Mission())
        for signal in (False, False, False, True, True, True):
            self.assertEqual(h.step(start=signal, inhibited=True).kind, "NONE")
        self.assertEqual(h.step(dt=46).phase, "STOPPED")

    def test_human_stop_preempts_even_if_the_feedback_is_stale(self):
        h = Driver()
        h.outbound()
        self.assertEqual(h.fly(stop=True, fresh=False).phase, "HUMAN_STOP")
        for signal in (False, False, False, True, True, True):
            self.assertEqual(h.step(start=signal).kind, "NONE")
        self.assertFalse(h.m.authorized)

    def test_unplanned_contact_needs_settle_then_never_jumps_to_return(self):
        h = Driver()
        h.outbound()
        self.assertEqual(h.fly(healthy=False).phase, "FAULT_WAIT_GROUND")
        self.assertEqual(h.step(armed=True, landed=True, settled=False).kind, "RELINQUISH")
        self.assertEqual(h.step(armed=True).phase, "GROUND")
        self.assertEqual(h.step(armed=True).kind, "DISARM_ON_GROUND")
        self.assertEqual(h.step(offboard=True).kind, "RELINQUISH")
        self.assertEqual(h.step(quiet=False).phase, "GROUND")
        self.assertEqual(h.step(quiet=True).phase, "RECOVER_POSITION")
        self.assertEqual(h.step(recovery=True, sample_us=h.m.recovery_after_us, replan=True).kind, "CHECK_RELOCALIZATION")
        self.assertEqual(h.step(recovery=True, site=True).kind, "CHECK_RELOCALIZATION")
        self.assertEqual(h.step(recovery=True, replan=True, start=False, epoch=(2,)).kind, "PRESTREAM")
        self.assertEqual(h.arm(start=False, epoch=(2,)).kind, "CLIMB")
        for _ in range(18):
            out = h.fly(start=False, epoch=(2,))
        self.assertEqual(out.kind, "FOLLOW_BOARD_ROUTE")
        self.assertTrue(h.m.authorized)

    def test_planned_side_fall_auto_flip_then_climb_turn_distance(self):
        h = Driver()
        h.outbound()
        self.assertEqual(h.fly(route=True, site=True).kind, "DESCEND_AT_BOARD")
        self.assertEqual(h.step(armed=True, offboard=True, site=True, tilt=92.).phase, "GROUND")
        self.assertEqual(h.step(armed=True, site=True, tilt=92.).kind, "DISARM_ON_GROUND")
        self.assertEqual(h.step(site=True, tilt=92., flip_clear=False).kind, "NONE")
        self.assertEqual(h.step(site=True, tilt=92., flip_clear=True).kind, "REQUEST_GROUND_FLIP")
        self.assertEqual(h.step(site=True, tilt=0., flip_result="DONE").phase, "FLIP")
        self.assertEqual(h.step(site=True, tilt=88., flip_result="ACTIVE").phase, "FLIP")
        self.assertEqual(h.step(site=True, tilt=0., flip_result="DONE", quiet=False).phase, "FLIP")
        self.assertEqual(h.step(site=True, tilt=0., flip_result="DONE").phase, "RECOVER_POSITION")
        self.assertEqual(h.step(site=True, recovery=True, epoch=(2,), start=False).kind, "PRESTREAM")
        self.assertEqual(h.arm(start=False, epoch=(2,)).kind, "CLIMB")
        # Fence against a yaw target while still in contact or at low height.
        for _ in range(10):
            out = h.fly(pos=(10., 0., -.2), epoch=(2,))
            self.assertEqual((out.kind, out.yaw), ("CLIMB", 0.))
        for _ in range(18):
            out = h.fly(epoch=(2,))
        self.assertEqual(out.kind, "FACE_HPAD")
        self.assertAlmostEqual(abs(out.yaw), math.pi)
        # Slight position shift during turn is allowed; the leg starts here.
        for _ in range(12):
            out = h.fly(pos=(10.1, 0., -1.2), yaw=math.pi, epoch=(2,))
        self.assertEqual(out.kind, "RETURN_TARGET")
        self.assertLess(math.dist(out.position_ned, (7.1, 0., -1.2)), 1e-9)
        for _ in range(23):
            out = h.fly(pos=(7.1, 0., -1.2), yaw=math.pi, epoch=(2,))
        self.assertEqual(out.phase, "HOLD")

    def test_failed_flip_stops_without_human_stop_and_without_rearm(self):
        h = Driver()
        h.outbound()
        h.step(landed=True, tilt=180.)
        self.assertEqual(h.step(tilt=180., flip_clear=True).phase, "FLIP")
        out = h.step(tilt=180., flip_result="FAILED")
        self.assertEqual(out.phase, "STOPPED")
        self.assertNotEqual(out.why, "human_stop")
        self.assertEqual(h.step(recovery=True).kind, "NONE")

    def test_clock_fault_and_hard_failure_never_translate_into_emergency_switch(self):
        h = Driver()
        h.outbound()
        self.assertEqual(h.fly(dt=-.1).why, "task_clock_invalid")
        h = Driver()
        h.outbound()
        self.assertEqual(h.fly(hard=True).phase, "STOPPED")

    def test_manual_stop_is_final_even_during_ground_motor_activity(self):
        h = Driver()
        h.outbound()
        h.step(tilt=90.)
        self.assertEqual(h.step(tilt=90., flip_clear=True).phase, "FLIP")
        self.assertEqual(h.step(stop=True, flip_result="ACTIVE").phase, "HUMAN_STOP")
        self.assertEqual(h.step(flip_result="DONE", recovery=True).phase, "HUMAN_STOP")


if __name__ == "__main__":
    unittest.main()
