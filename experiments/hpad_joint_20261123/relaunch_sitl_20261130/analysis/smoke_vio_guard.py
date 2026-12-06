"""Exercise actual ROS guard topics in a private namespace; no PX4 or Gazebo."""

import json
import os
import socket
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time

from px4_msgs.msg import VehicleOdometry
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

CAND = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(CAND))
from stage2.continuous_vio_guard import GUARD_NODE, RAW_BASE, STATUS_TOPIC


def wait_for(node, condition, label, timeout=2.):
    end = time.monotonic()+timeout
    while not condition():
        if time.monotonic()>=end:
            raise RuntimeError(f"ROS smoke test timed out: {label}")
        rclpy.spin_once(node,timeout_sec=.03)


def check(directory):
    env=os.environ|{"GZ_PARTITION":"rm27_mission_preflight_"+directory.name,"RM27_VIO_CONTINUITY_GUARD":"1"}
    with subprocess.Popen([sys.executable,"-B",str(CAND/"stage2/continuous_vio_guard.py"),str(directory)],env=env) as relay:
        node=rclpy.create_node("vio_guard_smoke")
        try:
            version=getattr(VehicleOdometry,"MESSAGE_VERSION",0)
            suffix=f"_v{version}" if version else ""
            raw=RAW_BASE+suffix
            output="/fmu/in/vehicle_visual_odometry"+suffix
            qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)
            writer=node.create_publisher(VehicleOdometry,raw,qos)
            positions={}
            states={}
            node.create_subscription(VehicleOdometry,output,lambda q:positions.update({q.timestamp_sample:q}),qos)
            def status(q):
                row=json.loads(q.data)
                states[row["sample_us"]]=row["action"]
            node.create_subscription(String,STATUS_TOPIC,status,qos)
            wait_for(node,lambda:writer.get_subscription_count()==1 and node.count_publishers(output)==1
                     and node.count_publishers(STATUS_TOPIC)==1,"endpoint discovery",timeout=6.)
            assert [q.node_name for q in node.get_publishers_info_by_topic(output)]==[GUARD_NODE]
            def send(stamp,offset,action):
                msg=VehicleOdometry()
                msg.timestamp=msg.timestamp_sample=stamp
                msg.position=[offset,.0,.0]
                msg.velocity=[.0,.0,.0]
                msg.reset_counter=1
                writer.publish(msg)
                if action is not None:
                    wait_for(node,lambda:stamp in states,f"status for {stamp}")
                    assert states[stamp]==action,(stamp,states[stamp])
                if action is None or action=="PASS":
                    wait_for(node,lambda:stamp in positions,f"output for {stamp}")
                    got=positions[stamp]
                    assert (tuple(got.position)==tuple(msg.position) and tuple(got.velocity)==tuple(msg.velocity)
                            and got.timestamp==msg.timestamp and got.timestamp_sample==msg.timestamp_sample
                            and got.reset_counter==msg.reset_counter)
                else:
                    assert stamp not in positions
            send(1_000_000,.0,None)
            (directory/"return_front_search").touch()
            send(1_050_000,.31,"HOLD")
            send(1_100_000,.0,"HOLD")
            send(1_150_000,.0,"HOLD")
            send(1_200_000,.0,"PASS")
            assert set(positions)=={1_000_000,1_200_000}
            print("PASS: jump quarantined and fresh original-reference data forwarded unchanged")
        finally:
            node.destroy_node()
            relay.terminate()
            try:
                relay.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                relay.kill()
                relay.wait(timeout=3.)


if __name__=="__main__":
    if ({name for _,name in socket.if_nameindex()}!={"lo"}
            or os.getenv("ROS_DOMAIN_ID")!="63" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST"):
        raise SystemExit("run under the private NET namespace shown in REPRODUCE.md")
    rclpy.init()
    try:
        with TemporaryDirectory(prefix="rm27_vio_guard_smoke_") as temp:
            check(Path(temp))
    finally:
        rclpy.shutdown()
