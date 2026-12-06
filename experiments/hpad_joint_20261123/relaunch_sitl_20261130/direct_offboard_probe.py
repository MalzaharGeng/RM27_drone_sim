"""Disarmed-only proof of direct PX4 Offboard transport on a private SITL domain."""

import argparse
import json
import math
import os
import sys
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import (OffboardControlMode, VehicleAttitude, VehicleAttitudeSetpoint,
                          VehicleCommand, VehicleCommandAck, VehicleLandDetected, VehicleStatus)

from land_feedback import LandFeedback, LandLease
from offboard_lease import AuthorityFeedback, OffboardLease, NAV_OFFBOARD

DOMAIN = "62"
SOURCE_SYSTEM, SOURCE_COMPONENT = 245, 191


def wire(topic, kind):
    v = getattr(kind, "MESSAGE_VERSION", 0)
    return topic + (f"_v{v}" if v else "")


def stamp():
    return time.time_ns()//1000


class Probe(Node):
    def __init__(self, path):
        super().__init__("rm27_disarmed_offboard_probe")
        self.path = path
        self.samples = {}
        self.lease = None
        self.min_ack_stamp = None
        self.owned = None
        self.unexpected_arm = False
        self.events = []
        self.last_wait = None
        self.clock = None
        self.clock_epoch = 0
        self.land_lease = LandLease()
        for vendor in ("gz_transport_vendor", "gz_msgs_vendor"):
            sys.path.insert(0,f"/opt/ros/lyrical/opt/{vendor}/lib/python")
        from gz.transport import Node as GzNode
        from gz.msgs.clock_pb2 import Clock
        self.gz = GzNode()
        if not self.gz.subscribe(Clock, "/world/rm27_world/clock", self.on_clock):
            raise RuntimeError("cannot subscribe to the private Gazebo clock")
        for kind, name in ((VehicleAttitude,"vehicle_attitude"), (VehicleStatus,"vehicle_status"),
                           (VehicleLandDetected,"vehicle_land_detected")):
            self.create_subscription(kind, wire("/fmu/out/"+name,kind),
                                     lambda msg, n=name: self.recv(n,msg), qos_profile_sensor_data)
        self.create_subscription(VehicleCommandAck, wire("/fmu/out/vehicle_command_ack",VehicleCommandAck),
                                 self.ack, qos_profile_sensor_data)
        self.mode = self.create_publisher(OffboardControlMode, wire("/fmu/in/offboard_control_mode",OffboardControlMode), 5)
        self.setpoint = self.create_publisher(VehicleAttitudeSetpoint, wire("/fmu/in/vehicle_attitude_setpoint",VehicleAttitudeSetpoint), 5)
        self.commands = self.create_publisher(VehicleCommand, wire("/fmu/in/vehicle_command",VehicleCommand), 5)

    def on_clock(self,msg):
        sim=msg.sim.sec+msg.sim.nsec/1e9
        prior = self.clock
        if prior and sim < prior[0]:
            self.clock_epoch += 1
        self.clock = (sim,time.monotonic(),self.clock_epoch)

    def recv(self,name,msg):
        now=time.monotonic()
        self.samples[name]=(msg, now)
        if name=="vehicle_land_detected" and self.clock and 0<=now-self.clock[1]<=.20:
            self.land_lease.ingest(LandFeedback(msg.landed,msg.ground_contact,msg.freefall,int(msg.timestamp),
                                                self.clock[0],now,self.clock[2]),
                                   wall_minus_publish_s=(stamp()-int(msg.timestamp))/1e6)
        if name=="vehicle_status" and msg.arming_state==VehicleStatus.ARMING_STATE_ARMED:
            self.unexpected_arm = True

    def ack(self,msg):
        if (self.lease and self.min_ack_stamp is not None and msg.timestamp>=self.min_ack_stamp
                and msg.command==VehicleCommand.VEHICLE_CMD_DO_SET_MODE
                and msg.target_system==SOURCE_SYSTEM and msg.target_component==SOURCE_COMPONENT):
            self.events.append(dict(ack=int(msg.result), mono_s=time.monotonic()))
            self.lease.on_mode_ack(accepting=msg.result==VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
                                   received_s=time.monotonic())

    def neutral(self,q):
        m=OffboardControlMode()
        m.timestamp, m.attitude=stamp(), True
        a=VehicleAttitudeSetpoint()
        a.timestamp=m.timestamp
        a.q_d=q
        a.thrust_body=[0.,0.,0.]
        self.mode.publish(m)
        self.setpoint.publish(a)

    def request_mode(self, main_mode=6):
        m=VehicleCommand()
        m.timestamp=stamp()
        self.min_ack_stamp=m.timestamp-50_000  # DDS clock conversion noise; target identity still checked.
        m.command=VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        m.param1,m.param2,m.param3 = 1.,float(main_mode),0.
        m.source_system,m.source_component=SOURCE_SYSTEM,SOURCE_COMPONENT
        m.target_system,m.target_component=1,1
        m.from_external=True
        self.commands.publish(m)
        self.events.append(dict(request="OFFBOARD" if main_mode==6 else "GROUND_RELEASE", mono_s=time.monotonic()))

    def finish(self, status):
        report={"scope":"private loopback SITL, disarmed zero-thrust only","verdict":status,
                "events":self.events,"any_armed_state":self.unexpected_arm,
                "lease_reason":self.lease.reason if self.lease else None}
        self.path.write_text(json.dumps(report,indent=2)+"\n")
        return int(status!="PASS")

    def loop(self):
        deadline = time.monotonic()+34
        due = 0.
        released = None
        while time.monotonic()<deadline:
            rclpy.spin_once(self, timeout_sec=.02)
            now=time.monotonic()
            if self.unexpected_arm:
                return self.finish("UNEXPECTED_ARM")
            if now<due or len(self.samples)<3:
                continue
            due=now+.05
            att,at=self.samples["vehicle_attitude"]
            stat,st=self.samples["vehicle_status"]
            land=self.land_lease.current(now_sim_s=self.clock[0],now_wall_s=now,
                                         clock_received_wall_s=self.clock[1],sim_epoch=self.clock[2]) if self.clock else None
            q=[float(x) for x in att.q]
            checks=dict(attitude=0<=now-at<=.20 and .99<math.hypot(*q)<1.01,
                        status=0<=now-st<=1.30, ground=bool(land and land.landed and not land.freefall),
                        disarmed=stat.arming_state==VehicleStatus.ARMING_STATE_DISARMED and stat.system_id==1,
                        no_failsafe=not stat.failsafe)
            safe=all(checks.values())
            if not safe:
                missing=tuple(k for k,value in checks.items() if not value)
                if self.last_wait!=missing:
                    self.last_wait=missing
                    self.events.append(dict(blocking=list(missing),mono_s=now,sim_s=self.clock[0] if self.clock else None))
            else:
                self.last_wait=None
            if released is not None:
                if stat.nav_state!=NAV_OFFBOARD and st>released:
                    self.events.append(dict(release_confirmed=True, nav_state=int(stat.nav_state), mono_s=now))
                    return self.finish("PASS")
                if now-released>5:
                    return self.finish("OFFBOARD_RELEASE_NOT_CONFIRMED")
                continue
            if self.lease is None:
                if not safe or stat.nav_state==NAV_OFFBOARD:
                    continue
                self.lease=OffboardLease(after_sample_us=int(att.timestamp)-1,
                                         reference=(int(att.quat_reset_counter),))
            f=AuthorityFeedback(now,now-at,stat.nav_state,False,stat.failsafe,
                                (int(att.quat_reset_counter),),safe,int(att.timestamp))
            action=self.lease.update(f,neutral_published=safe)
            if action=="RELEASE":
                if self.lease.requested is None:
                    # No command was sent. Restart the entire neutral stream
                    # window, never count samples across a missing lease.
                    self.lease=None
                    continue
                return self.finish("NO_AUTHORITY")
            self.neutral(q)
            if action=="REQUEST_OFFBOARD":
                self.request_mode()
            if action=="ALLOW_ARM_CHECKS":
                self.owned=now
                self.events.append(dict(actual_offboard=True, mono_s=now))
            if self.owned is not None and now-self.owned>=.8:
                released=now
                self.request_mode(2)  # Disarmed ALTCTL is used here as an explicit ground release.
                self.events.append(dict(stopped_stream=True,mono_s=now))
        return self.finish("FEEDBACK_OR_CONFIRMATION_TIMEOUT")


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output",type=Path)
    args=ap.parse_args()
    if (os.environ.get("ROS_DOMAIN_ID")!=DOMAIN or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST"
            or not os.environ.get("GZ_PARTITION","").startswith("rm27_disarmed_probe_")):
        ap.error("requires the private loopback SITL wrapper")
    rclpy.init()
    probe=Probe(args.output)
    try:
        return probe.loop()
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    raise SystemExit(main())
