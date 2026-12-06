import unittest

from direct_mission import Frame, Mission
from mission_control import MissionController
from relaunch_readiness import Ground
from return_3m import FlightSample


class RecordPort:
    def __init__(self):
        self.events = []

    def stream_position(self, target):
        self.events.append(("POSITION", target))
        return True

    def request_mode(self, transaction):
        self.events.append(("OFFBOARD", transaction))
        return True

    def request_arm(self, transaction):
        self.events.append(("ARM", transaction))
        return True

    def disarm_on_ground(self):
        self.events.append(("DISARM", None))
        return True

    def request_ground_flip(self):
        self.events.append(("FLIP", None))
        return True

    def request_relocalization(self):
        self.events.append(("LOCALIZE", None))

    def withdraw_offboard(self):
        self.events.append(("WITHDRAW", None))


class BoundMission(unittest.TestCase):
    def setUp(self):
        self.t = 0.
        self.port = RecordPort()
        self.control = MissionController(Mission((0., 0.)), self.port, lambda k, f: None)

    def step(self, *, start=True, offboard=False, armed=False, stop=False):
        self.t = round(self.t+.1, 6)
        g = Ground(True, True, not armed, not offboard, 0., 0., True, 0., 0.)
        p = FlightSample(self.t, (0,), (10., 0., 0.), (0., 0., 0.), 0., 0.,
                         armed, True, True, True, True, True)
        return self.control.step(Frame(self.t, start=start, human_stop=stop, fresh=True, armed=armed,
                             offboard=offboard, landed=True, contact=True, settled_contact=True,
                             ground=g, inhibited=False, pose=p, pose_us=int(self.t*1e6),
                             observation_us=int(self.t*1e6),
                             reference_ok=True))

    def prestream(self):
        for signal in (False, False, False, True, True, True):
            self.step(start=signal)
        for _ in range(16):
            self.step()

    def test_current_mode_and_arm_ack_and_live_status_are_required_for_climb(self):
        self.prestream()
        mode = next(t for n,t in self.port.events if n == "OFFBOARD")
        self.control.on_mode_ack(mode+99, True, self.t)
        self.assertEqual(self.step(offboard=True).kind, "PRESTREAM")
        self.control.on_mode_ack(mode, True, self.t)
        self.assertEqual(self.step(offboard=True).kind, "ARM")
        arm = next(t for n,t in self.port.events if n == "ARM")
        self.control.on_arm_ack(arm+99, True)
        still = self.step(offboard=True, armed=True)
        self.assertEqual(still.kind, "HOLD_SETPOINT")
        self.control.on_arm_ack(arm, True)
        self.assertEqual(self.step(offboard=True, armed=True).kind, "CLIMB")

    def test_stop_beats_a_just_accepted_mode_and_late_acks(self):
        self.prestream()
        mode = next(t for n,t in self.port.events if n == "OFFBOARD")
        self.control.on_mode_ack(mode, True, self.t)
        self.assertEqual(self.step(offboard=True, stop=True).phase, "HUMAN_STOP")
        self.control.on_mode_ack(mode, True, self.t)
        self.assertEqual(self.step(offboard=True).kind, "NONE")
        self.assertEqual(self.port.events[-1], ("WITHDRAW", None))
        self.assertNotIn("ARM", [x[0] for x in self.port.events])


if __name__ == "__main__":
    unittest.main()
