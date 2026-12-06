"""Passive Gazebo IMU tap for the no-arm SITL run."""

import csv
from pathlib import Path
import signal
import sys
import threading
import time

from gz.msgs.imu_pb2 import IMU
from gz.transport import Node


def record(path):
    done=threading.Event()
    signal.signal(signal.SIGTERM,lambda *_:done.set())
    with path.open("x",buffering=1) as f:
        rows=csv.writer(f)
        rows.writerow(("source_sim_us","host_mono_us","az"))
        def receive(msg):
            stamp=msg.header.stamp
            rows.writerow((stamp.sec*1_000_000+stamp.nsec//1000,time.monotonic_ns()//1000,msg.linear_acceleration.z))
        node=Node()
        topic="/world/rm27_world/model/Drone-Harrier/link/base_link/sensor/imu_sensor/imu"
        if not node.subscribe(IMU,topic,receive):
            raise RuntimeError("native IMU subscriber unavailable")
        done.wait()
        node.unsubscribe(topic)


if __name__=="__main__":
    record(Path(sys.argv[1]))
