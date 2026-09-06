"""Explicit, bounded wrist-only exit from a recorded camera contact boundary.

Normal trajectory validation remains strict, including its starting endpoint.
This separate operation covers small tracking overshoots near a measured roll
edge; it is not a general collision escape planner.
"""

from __future__ import annotations

import math
from typing import Mapping

from ..models import ALL_JOINT_NAMES, ARM_JOINT_NAMES, MotionLimits
from .transitions import plan_wrist_roll_transition


MAX_RECOVERY_TRAVEL_DEG = 10.0
RECOVERY_CLEARANCE_DEG = 2.0
RECOVERY_SPEED_DEG_S = 2.0
RECOVERY_ACCELERATION_DEG_S2 = 4.0
RECOVERY_LEAD_DEG = 1.0


class WristBoundaryRecovery:
    """Preflight one short roll exit and monitor each measured execution step."""

    def __init__(self, planner, boundary, measured: Mapping[str, float], *,
                 control_rate_hz: float, started_ns: int, motion_envelope=None) -> None:
        self.planner = planner
        self.boundary = boundary
        self.motion_envelope = motion_envelope
        self.start = {name: float(measured[name]) for name in ALL_JOINT_NAMES}
        if not all(math.isfinite(value) for value in self.start.values()):
            raise ValueError("recovery requires finite measured joints")
        for name in ARM_JOINT_NAMES:
            lower, upper = planner.joint_limits_deg[name]
            if not lower <= self.start[name] <= upper:
                raise ValueError("recovery start is outside a joint limit; manual recovery required")
        self.initial = boundary.assess_joint_pose(planner, self.start)
        if motion_envelope is not None and not motion_envelope.contains(self.start):
            raise ValueError("recovery start is outside the camera/cable motion envelope")
        if not self.initial.hazardous:
            raise ValueError("current pose does not require camera-boundary recovery")
        edges = (boundary.dangerous_wrist_roll_endpoint_a_deg,
                 boundary.dangerous_wrist_roll_endpoint_b_deg)
        if any(edge is None for edge in edges):
            raise ValueError("recovery requires a recorded wrist-roll danger arc")
        roll = self.start["wrist_roll"]
        lower, upper = planner.joint_limits_deg["wrist_roll"]
        candidates = set()
        for edge in edges:
            nearest_edge = roll + (float(edge) - roll + 180.0) % 360.0 - 180.0
            for sign in (-1.0, 1.0):
                target = nearest_edge + sign * RECOVERY_CLEARANCE_DEG
                if lower <= target <= upper and 0 < abs(target - roll) <= MAX_RECOVERY_TRAVEL_DEG:
                    candidates.add(target)
        valid = []
        for target in sorted(candidates, key=lambda value: abs(value - roll)):
            end = dict(self.start, wrist_roll=target)
            try:
                self._preflight(end)
            except ValueError:
                continue
            valid.append(target)
        if not valid:
            raise ValueError("no short non-worsening wrist exit; manual recovery required")
        self.target_roll = valid[0]
        self.direction = math.copysign(1.0, self.target_roll - roll)
        limits = MotionLimits(
            control_rate_hz=control_rate_hz,
            max_joint_speed_deg_s=RECOVERY_SPEED_DEG_S,
            max_joint_acceleration_deg_s2=RECOVERY_ACCELERATION_DEG_S2,
        )
        self.plan = plan_wrist_roll_transition(planner, self.start, self.target_roll, limits)
        self.index = 1
        self.last_returned_roll = roll
        self.max_command_step = RECOVERY_SPEED_DEG_S / control_rate_hz
        self.furthest_progress = 0.0
        self.complete = False
        self.deadline_ns = started_ns + int((4.0 * self.plan.duration_s + 3.0) * 1e9)

    def _preflight(self, end: Mapping[str, float]) -> None:
        final = self.boundary.assess_joint_pose(self.planner, end)
        if final.hazardous or final.inside_dangerous_wrist_roll_zone:
            raise ValueError("recovery must end outside the roll danger arc")
        delta = end["wrist_roll"] - self.start["wrist_roll"]
        intervals = max(2, math.ceil(abs(delta) / 0.1))
        previous_distance = self.initial.distance_from_contact_m
        previous_elevation = self.initial.downward_elevation_deg
        exited = False
        for index in range(1, intervals + 1):
            pose = dict(self.start, wrist_roll=self.start["wrist_roll"] + delta * index / intervals)
            if self.motion_envelope is not None and not self.motion_envelope.contains(pose):
                raise ValueError("recovery would leave the camera/cable motion envelope")
            assessment = self.boundary.assess_joint_pose(self.planner, pose)
            if assessment.distance_from_contact_m < previous_distance - 1e-6:
                raise ValueError("recovery would move deeper into the contact neighborhood")
            if assessment.downward_elevation_deg > previous_elevation + 1e-4:
                raise ValueError("recovery would increase downward elevation")
            if exited and assessment.hazardous:
                raise ValueError("recovery would re-enter the contact boundary")
            exited = exited or not assessment.hazardous
            previous_distance = assessment.distance_from_contact_m
            previous_elevation = assessment.downward_elevation_deg

    def next_action(self, measured: Mapping[str, float], *, now_ns: int) -> dict[str, float]:
        if now_ns > self.deadline_ns:
            raise ValueError("camera-boundary recovery timed out; holding measured pose")
        values = {name: float(measured[name]) for name in ALL_JOINT_NAMES}
        if not all(math.isfinite(value) for value in values.values()):
            raise ValueError("recovery measurement is not finite")
        if self.motion_envelope is not None and not self.motion_envelope.contains(values):
            raise ValueError("measured pose left the camera/cable motion envelope")
        for name in ARM_JOINT_NAMES:
            lower, upper = self.planner.joint_limits_deg[name]
            if not lower <= values[name] <= upper:
                raise ValueError(f"{name} left its joint limits during recovery")
        for name in ALL_JOINT_NAMES:
            if name == "wrist_roll":
                continue
            tolerance = 1.0 if name == "gripper" else 0.5
            if abs(values[name] - self.start[name]) > tolerance:
                raise ValueError(f"{name} moved during wrist-only recovery")
        progress = self.direction * (values["wrist_roll"] - self.start["wrist_roll"])
        travel = abs(self.target_roll - self.start["wrist_roll"])
        if progress < self.furthest_progress - 0.2 or progress > travel + 0.2:
            raise ValueError("wrist moved outside the recovery direction or endpoint")
        self.furthest_progress = max(self.furthest_progress, progress)
        assessment = self.boundary.assess_joint_pose(self.planner, values)
        if (assessment.distance_from_contact_m < self.initial.distance_from_contact_m - 0.0005
                or assessment.downward_elevation_deg > self.initial.downward_elevation_deg + 0.5):
            raise ValueError("measured camera clearance worsened during recovery")
        if self.index >= len(self.plan.samples):
            if abs(values["wrist_roll"] - self.target_roll) <= 0.2 and not assessment.hazardous:
                self.complete = True
                return {}
            target = self.target_roll
        else:
            target = self.plan.samples[self.index].joint_positions_deg["wrist_roll"]
        # A clipped acknowledgement must not accumulate a later goal jump.
        step = min(self.direction * (target - self.last_returned_roll), self.max_command_step)
        target = self.last_returned_roll + self.direction * max(0.0, step)
        if abs(target - values["wrist_roll"]) > RECOVERY_LEAD_DEG:
            return {}  # Wait for measured motion; never accumulate a distant goal.
        if self.index < len(self.plan.samples):
            self.index += 1
        if abs(target - values["wrist_roll"]) <= 0.02:
            return {}
        return {"wrist_roll.pos": float(target)}

    def validate_return(self, action: Mapping[str, float], returned: Mapping[str, float]) -> None:
        if set(returned) != {"wrist_roll.pos"}:
            raise ValueError("recovery dispatch changed its wrist-only feature set")
        value = float(returned["wrist_roll.pos"])
        progress = self.direction * (value - self.last_returned_roll)
        requested = self.direction * (action["wrist_roll.pos"] - self.last_returned_roll)
        if not math.isfinite(value) or not -1e-6 <= progress <= requested + 1e-6:
            raise ValueError("recovery dispatch altered its bounded wrist target")
        self.last_returned_roll = value
