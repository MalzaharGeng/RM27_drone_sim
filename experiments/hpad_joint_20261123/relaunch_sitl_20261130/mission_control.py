"""Single-writer execution boundary for the RM27 direct mission.

A vehicle adapter must verify message origin, sample age and command/ack
identity before supplying feedback. A test backend is never a vehicle adapter.
"""
from dataclasses import dataclass, replace
import math
from typing import Protocol

from direct_mission import Frame, Intent, Mission
from offboard_lease import AuthorityFeedback, NAV_OFFBOARD, OffboardLease


@dataclass(frozen=True)
class Position:
    ned: tuple
    yaw: float

    def valid(self):
        return len(self.ned) == 3 and all(map(math.isfinite, (*self.ned, self.yaw)))


class VehiclePort(Protocol):
    def stream_position(self, target: Position) -> bool:
        """Publish matching position Offboard heartbeat and target; report success."""

    def request_mode(self, transaction: int) -> bool: ...

    def request_arm(self, transaction: int) -> bool: ...

    def disarm_on_ground(self) -> bool: ...

    def request_ground_flip(self) -> bool: ...

    def request_relocalization(self) -> None:
        """Nonblocking request; independently verified feedback determines success."""

    def withdraw_offboard(self) -> None:
        """Stop mission outputs. PX4 owns loss-of-Offboard protection."""


class MissionController:
    POSITION = {"HOLD_SETPOINT", "CLIMB", "FACE_HPAD", "RETURN_TARGET"}
    ROUTE = {"FOLLOW_BOARD_ROUTE", "DESCEND_AT_BOARD"}

    def __init__(self, mission: Mission, port: VehiclePort, route_target):
        self.mission, self.port, self.route_target = mission, port, route_target
        self.serial = 0
        self.lease = None
        self.mode_id = self.arm_id = None
        self.streamed = self.arm_accepted = False
        self.active = False
        self.relocalize_tries, self.relocalize_after = 0, 0.

    def transaction(self):
        self.serial += 1
        return self.serial

    def on_mode_ack(self, transaction, accepted, received_s):
        if transaction is not None and transaction == self.mode_id and self.lease is not None:
            self.lease.on_mode_ack(accepting=accepted, received_s=received_s)

    def on_arm_ack(self, transaction, accepted):
        if transaction is not None and transaction == self.arm_id and self.mission.phase == "ARMING":
            self.arm_accepted = accepted is True
            if not self.arm_accepted:
                self.arm_id = None
                if self.lease is not None:
                    self.lease.revoke("arm_denied")

    def withdraw(self):
        if self.active:
            self.port.withdraw_offboard()
        self.lease = self.mode_id = self.arm_id = None
        self.active = self.streamed = self.arm_accepted = False

    def stream(self, candidate):
        if not isinstance(candidate, Position) or not candidate.valid():
            return False
        # A failed publish can leave a heartbeat on the wire; still withdraw.
        self.active = True
        self.streamed = self.port.stream_position(candidate) is True
        return self.streamed

    def publish_failed(self, frame, reason):
        self.withdraw()
        if self.mission.phase in self.mission.ACTIVE or self.mission.phase == "ARMING":
            return self.mission.fall(frame, reason)
        return self.mission.stop(frame, reason)

    def step(self, frame: Frame) -> Intent:
        feedback = None
        authority = False
        lease_action = None
        if self.lease is not None and not frame.human_stop:
            p = frame.pose
            usable = frame.inhibited is False and self.mission.valid_pose(frame)
            feedback = AuthorityFeedback(frame.now, 0. if frame.fresh else math.inf,
                                         NAV_OFFBOARD if frame.offboard is True else -1,
                                         frame.armed is not False, frame.inhibited is not False,
                                         p.epoch if usable else (), usable, frame.pose_us)
            lease_action = self.lease.update(feedback, neutral_published=self.streamed)
            authority = lease_action in ("ALLOW_ARM_CHECKS", "OFFBOARD_OWNED")
        trusted = replace(frame, authority=authority, arm_accepted=self.arm_accepted)
        intent = self.mission.step(trusted)
        kind = intent.kind
        if intent.phase != "RECOVER_POSITION":
            self.relocalize_tries, self.relocalize_after = 0, 0.
        if kind == "PRESTREAM":
            if self.lease is None:
                self.lease = OffboardLease(after_sample_us=frame.pose_us-1, reference=frame.pose.epoch)
            if lease_action == "RELEASE":
                return self.publish_failed(trusted, self.lease.reason or "lease_revoked")
            if not self.stream(Position(intent.position_ned, intent.yaw)):
                return self.publish_failed(trusted, "prestream_publish_failed")
            if lease_action == "REQUEST_OFFBOARD":
                self.mode_id = self.transaction()
                if self.port.request_mode(self.mode_id) is not True:
                    return self.publish_failed(trusted, "offboard_request_failed")
        elif kind == "ARM":
            if not authority or not self.stream(Position(intent.position_ned, intent.yaw)):
                return self.publish_failed(trusted, "arm_neutral_stream_lost")
            self.arm_id = self.transaction()
            if self.port.request_arm(self.arm_id) is not True:
                return self.publish_failed(trusted, "arm_request_failed")
        elif kind in self.POSITION or kind in self.ROUTE:
            if not authority:
                return self.publish_failed(trusted, "stream_without_authority")
            target = (self.route_target(kind, trusted) if kind in self.ROUTE
                      else Position(intent.position_ned, intent.yaw))
            if not self.stream(target):
                return self.publish_failed(trusted, "position_target_unavailable")
        else:
            self.withdraw()
            if kind == "DISARM_ON_GROUND" and self.port.disarm_on_ground() is not True:
                return self.mission.stop(trusted, "ground_disarm_request_failed")
            if kind == "REQUEST_GROUND_FLIP" and self.port.request_ground_flip() is not True:
                return self.mission.stop(trusted, "ground_flip_request_failed")
            if kind == "CHECK_RELOCALIZATION" and self.relocalize_tries < 3 and frame.now >= self.relocalize_after:
                self.relocalize_tries += 1
                self.relocalize_after = frame.now + 8.
                self.port.request_relocalization()
        return intent
