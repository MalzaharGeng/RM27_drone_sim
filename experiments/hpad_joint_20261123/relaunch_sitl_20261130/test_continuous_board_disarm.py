"""Exercise the planned DISARM path with the actual float32 ROS fields."""

import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

# The SITL launcher exposes the stage2 modules as top-level imports.
sys.path.insert(0, str(Path(__file__).resolve().parent / "stage2"))
try:
    from px4_msgs.msg import VehicleOdometry
    from continuous import Continuous
except ModuleNotFoundError as exc:
    roots = {"px4_msgs", "rclpy", "gz", "apriltag"}
    if (exc.name or "").partition(".")[0] not in roots:
        raise
    raise unittest.SkipTest(f"ROS/PX4/Gazebo test environment is missing {exc.name}") from exc


class BoardDisarmTest(unittest.TestCase):
    def test_board_anchor_log_does_not_block_normal_disarm(self):
        control = object.__new__(Continuous)
        control.phase = "LAND"
        control.landing_only = False
        control.clock = (110., 0., 0)
        control.pos_epoch = ((3, 2, 1, 3, 2), ("vio", 0, 2, 0, 0), 0)
        control.events = io.StringIO()
        control.components = iter([180])
        control.setter = {"vehicle_command": Mock()}
        control.current_land = lambda now: SimpleNamespace(contact=True, landed=True, freefall=False)
        control.pressure = lambda sim: 101320.
        control.locked_feedback = lambda now, position: ("GO", "", control.pos_epoch, None, None)
        vision = VehicleOdometry()
        vision.position = [.49, 11.74, 1.71]
        vision.velocity = [0., 0., 0.]
        vision.timestamp_sample = 123456
        local = SimpleNamespace(x=.49, y=11.74, z=1.71, vx=0., vy=0., vz=0., heading=1.6)
        control.recent = lambda key, now, age: {"local_position": local, "vision": vision}[key]

        control.send("DISARM", SimpleNamespace(timestamp=123455))

        control.setter["vehicle_command"].publish.assert_called_once()
        msg = control.setter["vehicle_command"].publish.call_args.args[0]
        self.assertEqual((msg.command, msg.param1, msg.param2), (400, 0., 0.))
        request, anchor = map(json.loads, control.events.getvalue().splitlines())
        self.assertEqual((request["action"], anchor["event"]), ("DISARM", "board_stop_visual_anchor"))
        self.assertEqual(anchor["exposure_us"], vision.timestamp_sample)
        self.assertEqual(anchor["ned"], list(map(float, vision.position)))
