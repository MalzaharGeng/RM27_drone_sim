"""Subscribe to the two exact combined-firmware DDS flip message types."""
import json
import os
import sys
import time

from px4_msgs.msg import FlipRecoveryControl, FlipRecoveryStatus
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def main():
    assert os.environ.get("GZ_PARTITION","").startswith("rm27_stage2_direct_f04_stage2_dry_")
    assert os.environ.get("PX4_PARAM_FLIP_EN") == "0"
    rclpy.init()
    node = Node("rm27_stage2_flip_read_only")
    with open(sys.argv[1],"x",buffering=1) as out:
        def write(name,msg,attrs):
            row = {key:getattr(msg,key) for key in attrs}
            if "control" in row:
                row["control"] = [float(v) for v in row["control"]]
            out.write(json.dumps(dict(event=name,mono_s=time.monotonic(),
                                      wall_us=time.time_ns()//1000,**row))+"\n")
        node.create_subscription(FlipRecoveryControl, "/fmu/out/flip_recovery_control",
            lambda m:write("control",m,("timestamp","session_id","state","action","zone","fwd_mask",
                                       "rev_mask","tilt_deg","control")),qos_profile_sensor_data)
        node.create_subscription(FlipRecoveryStatus, "/fmu/out/flip_recovery_status",
            lambda m:write("status",m,("timestamp","session_id","state","result","reason","tilt_deg",
                                      "duration_s","mode_active")),qos_profile_sensor_data)
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.15)


if __name__ == "__main__":
    main()
