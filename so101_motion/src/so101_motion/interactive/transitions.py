"""Preflighted multi-sample orientation and named-preset transitions."""

from __future__ import annotations

import logging
import math
from dataclasses import replace
from typing import Callable, Mapping

import numpy as np
from lerobot.utils.rotation import Rotation

from ..kinematics import ARM_JOINTS, IKOptions, SO101MotionPlanner
from ..models import CartesianTarget, MotionLimits, MotionPlan, WaypointResult
from ..trajectory import generate_joint_trajectory
from .artifacts import PresetArtifact
from .frames import quaternion_xyzw_to_rotation, rotation_to_quaternion_xyzw
from .models import InteractiveTarget, OrientationMode, ReasonCode
from .semantic_ik import SemanticIKResolver


SegmentValidator = Callable[[Mapping[str, float], Mapping[str, float]], None]


LOGGER = logging.getLogger(__name__)


def home_wrist_roll_reference_deg(
    presets: Mapping[str, PresetArtifact],
) -> float:
    """Return the fixed camera-view reference defined by the Home preset."""

    if "home" not in presets:
        raise ValueError("camera-view shortcuts require a Home preset")
    value = float(presets["home"].joint_positions_deg["wrist_roll"])
    if not math.isfinite(value):
        raise ValueError("Home wrist-roll reference must be finite")
    return value


def transition_rejection_reason(exc: Exception) -> ReasonCode:
    """Map transition preflight failures to a stable UI reason code."""

    explicit = getattr(exc, "reason_code", None)
    if isinstance(explicit, ReasonCode):
        return explicit
    message = str(exc).lower()
    if "outside the urdf range" in message or "joint limit" in message:
        return ReasonCode.JOINT_LIMIT
    if "wrist-camera" in message or "camera boundary" in message:
        return ReasonCode.CAMERA_BOUNDARY
    if "camera/cable motion envelope" in message:
        return ReasonCode.CAMERA_MOTION_ENVELOPE
    if "entry region" in message:
        return ReasonCode.PRESET_ENTRY_INVALID
    return ReasonCode.PRESET_UNAVAILABLE


def bounded_transition_return(
    requested: Mapping[str, float],
    returned: Mapping[str, float],
    effective: Mapping[str, float],
    *,
    quantization_tolerance: float = 0.25,
) -> dict[str, float]:
    """Accept only same-path LeRobot clipping/quantization during a transition.

    Calibrated servo commands are quantized and LeRobot may clip a requested
    delta to ``max_relative_target``.  Equality is therefore not a valid safety
    check.  The returned command is safe when it has the same feature set and
    remains between the prior effective command and requested sample, allowing
    only a small calibrated-unit quantization margin.
    """

    missing = sorted(set(requested) - set(returned))
    extra = sorted(set(returned) - set(requested))
    if missing or extra:
        raise ValueError(f"transition return keys changed: missing={missing}, extra={extra}")
    accepted: dict[str, float] = {}
    for feature_name, requested_value in requested.items():
        joint_name = feature_name.removesuffix(".pos")
        if joint_name not in effective:
            raise ValueError(f"transition return has unknown feature {feature_name!r}")
        start = float(effective[joint_name])
        target = float(requested_value)
        actual = float(returned[feature_name])
        if not all(math.isfinite(value) for value in (start, target, actual)):
            raise ValueError(f"transition return for {feature_name} is not finite")
        lower = min(start, target) - quantization_tolerance
        upper = max(start, target) + quantization_tolerance
        if not lower <= actual <= upper:
            raise ValueError(
                f"{feature_name} returned {actual:.4f} outside bounded "
                f"[{lower:.4f}, {upper:.4f}]"
            )
        accepted[feature_name] = actual
    return accepted


def _slerp_xyzw(first, second, fraction: float) -> tuple[float, float, float, float]:
    q0 = np.asarray(first, dtype=float)
    q1 = np.asarray(second, dtype=float)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    if dot > 0.9995:
        result = q0 + fraction * (q1 - q0)
        result /= np.linalg.norm(result)
    else:
        theta = math.acos(max(-1.0, min(1.0, dot)))
        result = (
            math.sin((1.0 - fraction) * theta) / math.sin(theta) * q0
            + math.sin(fraction * theta) / math.sin(theta) * q1
        )
    return tuple(float(value) for value in result)


def _waypoint_from_resolved(target: InteractiveTarget, resolved, name: str) -> WaypointResult:
    return WaypointResult(
        target=CartesianTarget(
            position_m=target.position_W_m,
            orientation_rotvec_rad=tuple(
                float(value)
                for value in Rotation.from_matrix(
                    quaternion_xyzw_to_rotation(resolved.achieved_orientation_quaternion_xyzw)
                ).as_rotvec()
            ),
            gripper_position=target.jaw_position,
            name=name,
        ),
        joint_positions_deg=resolved.joint_positions_deg,
        gripper_position=target.jaw_position,
        achieved_position_m=resolved.achieved_position_W_m,
        position_error_m=resolved.position_error_m,
        orientation_error_rad=resolved.semantic_error_rad,
        ik_iterations=resolved.ik_iterations,
        converged=True,
    )


def plan_straight_down_transition(
    resolver: SemanticIKResolver,
    measured: Mapping[str, float],
    current: InteractiveTarget,
    limits: MotionLimits,
    *,
    maximum_step_rad: float = math.radians(7.5),
    segment_validator: SegmentValidator | None = None,
) -> MotionPlan:
    if current.orientation_mode in {
        OrientationMode.STRAIGHT_DOWN_LOCKED,
        OrientationMode.CAMERA_PLANE_LOCKED,
    }:
        raise ValueError("an orientation lock must be released before point-down")
    delta = -math.pi / 2.0 - current.elevation_rad
    steps = max(1, math.ceil(abs(delta) / maximum_step_rad))
    seed = {name: float(measured[name]) for name in ARM_JOINTS}
    previous = seed
    waypoints: list[WaypointResult] = []
    for index in range(1, steps + 1):
        fraction = index / steps
        target = replace(
            current,
            orientation_mode=OrientationMode.ELEVATION_ROLL,
            elevation_rad=current.elevation_rad + fraction * delta,
        )
        resolved = resolver.resolve(target, seed_joint_positions_deg=previous)
        solved = dict(resolved.joint_positions_deg)
        if segment_validator is not None:
            segment_validator(previous, solved)
        waypoints.append(_waypoint_from_resolved(target, resolved, f"point_down_{index}"))
        previous = solved
    return generate_joint_trajectory(
        {name: float(measured[name]) for name in ARM_JOINTS},
        float(measured["gripper"]),
        waypoints,
        limits,
        metadata={"transition": "align_straight_down", "fixed_xyz": list(current.position_W_m)},
    )


def plan_camera_level_transition(
    resolver: SemanticIKResolver,
    measured: Mapping[str, float],
    current: InteractiveTarget,
    limits: MotionLimits,
    *,
    maximum_step_rad: float = math.radians(7.5),
    segment_validator: SegmentValidator | None = None,
) -> MotionPlan:
    if resolver.camera_rotation_GK is None:
        raise ValueError("camera leveling requires a calibrated camera extrinsic")
    if current.orientation_mode in {
        OrientationMode.STRAIGHT_DOWN_LOCKED,
        OrientationMode.CAMERA_PLANE_LOCKED,
    }:
        raise ValueError("an orientation lock must be released before camera leveling")
    branch = current.camera_normal_sign if current.camera_normal_sign in (-1, 1) else -1
    endpoint_target = replace(
        current,
        orientation_mode=OrientationMode.CAMERA_PLANE_LOCKED,
        camera_normal_sign=branch,
    )
    endpoint = resolver.resolve(endpoint_target, seed_joint_positions_deg=measured)
    start_q = current.orientation_quaternion_xyzw
    end_q = endpoint.achieved_orientation_quaternion_xyzw
    dot = abs(float(np.dot(start_q, end_q)))
    angle = 2.0 * math.acos(max(-1.0, min(1.0, dot)))
    steps = max(1, math.ceil(angle / maximum_step_rad))
    previous = {name: float(measured[name]) for name in ARM_JOINTS}
    waypoints: list[WaypointResult] = []
    options = IKOptions(
        max_iterations=resolver.config.max_iterations,
        position_tolerance_m=resolver.config.position_tolerance_m,
        orientation_weight=resolver.config.orientation_weight,
        orientation_tolerance_rad=resolver.config.semantic_tolerance_rad,
        joint_limit_margin_deg=resolver.config.joint_limit_margin_deg,
        max_joint_travel_deg=resolver.config.max_joint_travel_deg,
    )
    for index in range(1, steps + 1):
        fraction = index / steps
        quaternion = _slerp_xyzw(start_q, end_q, fraction)
        rotation = quaternion_xyzw_to_rotation(quaternion)
        target = CartesianTarget(
            position_m=current.position_W_m,
            orientation_rotvec_rad=tuple(
                float(value) for value in Rotation.from_matrix(rotation).as_rotvec()
            ),
            gripper_position=current.jaw_position,
            name=f"camera_level_{index}",
        )
        result = resolver.planner.solve_target(
            target,
            seed_joint_positions_deg=previous,
            seed_gripper_position=current.jaw_position,
            options=options,
        )
        solved = dict(result.joint_positions_deg)
        if segment_validator is not None:
            segment_validator(previous, solved)
        waypoints.append(result)
        previous = solved
    return generate_joint_trajectory(
        {name: float(measured[name]) for name in ARM_JOINTS},
        float(measured["gripper"]),
        waypoints,
        limits,
        metadata={
            "transition": "align_camera_plane",
            "fixed_xyz": list(current.position_W_m),
            "camera_normal_sign": branch,
        },
    )


def plan_wrist_roll_transition(
    planner: SO101MotionPlanner,
    measured: Mapping[str, float],
    target_wrist_roll_deg: float,
    limits: MotionLimits,
    *,
    segment_validator: SegmentValidator | None = None,
) -> MotionPlan:
    """Move to one absolute wrist-roll angle without changing other joints.

    The caller may derive the target from a session-latched reference, but the
    measured roll is never added here. Repeating a shortcut therefore returns
    to the same absolute angle instead of accumulating 90-degree offsets.
    """

    target_roll = float(target_wrist_roll_deg)
    if not math.isfinite(target_roll):
        raise ValueError("target wrist roll must be finite")
    lower, upper = planner.joint_limits_deg["wrist_roll"]
    if not lower <= target_roll <= upper:
        raise ValueError(
            f"absolute wrist-roll target {target_roll:.3f} deg is outside "
            f"the URDF range [{lower:.3f}, {upper:.3f}] deg"
        )

    start = {name: float(measured[name]) for name in ARM_JOINTS}
    endpoint = dict(start)
    endpoint["wrist_roll"] = target_roll
    if segment_validator is not None:
        segment_validator(start, endpoint)
    gripper = float(measured["gripper"])
    achieved = planner.forward([*(endpoint[name] for name in ARM_JOINTS), gripper])
    waypoint = WaypointResult(
        target=CartesianTarget(
            position_m=tuple(float(value) for value in achieved[:3, 3]),
            gripper_position=gripper,
            name=f"wrist_roll_absolute_{target_roll:+.3f}",
        ),
        joint_positions_deg=endpoint,
        gripper_position=gripper,
        achieved_position_m=tuple(float(value) for value in achieved[:3, 3]),
        position_error_m=0.0,
        ik_iterations=0,
        converged=True,
    )
    return generate_joint_trajectory(
        start,
        gripper,
        [waypoint],
        limits,
        metadata={
            "transition": "absolute_wrist_roll",
            "target_wrist_roll_deg": target_roll,
        },
    )


def plan_preset_transition(
    planner: SO101MotionPlanner,
    measured: Mapping[str, float],
    preset: PresetArtifact,
    *,
    segment_validator: SegmentValidator | None = None,
    preserve_joint_names: tuple[str, ...] = (),
    preserve_gripper: bool = False,
    limits_override: MotionLimits | None = None,
) -> MotionPlan:
    preserve = set(preserve_joint_names)
    unexpected = preserve.difference(ARM_JOINTS)
    if unexpected:
        raise ValueError(f"cannot preserve unknown arm joints {sorted(unexpected)}")
    entry_ok = all(
        preset.allowed_entry_region_deg[name][0]
        <= float(measured[name])
        <= preset.allowed_entry_region_deg[name][1]
        for name in ARM_JOINTS
        if name not in preserve
    )
    if not entry_ok:
        raise ValueError(f"measured pose is outside preset {preset.name!r} entry region")
    poses = []
    for source_pose in (*preset.entry_waypoints, preset.joint_positions_deg):
        pose = dict(source_pose)
        for name in preserve:
            pose[name] = float(measured[name])
        poses.append(pose)
    previous = {name: float(measured[name]) for name in ARM_JOINTS}
    waypoints: list[WaypointResult] = []
    gripper = (
        float(measured["gripper"])
        if preserve_gripper or preset.gripper_policy == "preserve"
        else float(preset.gripper_position)
    )
    for index, pose in enumerate(poses):
        if segment_validator is not None:
            segment_validator(previous, pose)
        achieved = planner.forward([*(pose[name] for name in ARM_JOINTS), gripper])
        waypoints.append(
            WaypointResult(
                target=CartesianTarget(
                    position_m=tuple(float(value) for value in achieved[:3, 3]),
                    gripper_position=gripper,
                    name=f"{preset.name}_{index}",
                ),
                joint_positions_deg=pose,
                gripper_position=gripper,
                achieved_position_m=tuple(float(value) for value in achieved[:3, 3]),
                position_error_m=0.0,
                ik_iterations=0,
                converged=True,
            )
        )
        previous = dict(pose)
    return generate_joint_trajectory(
        {name: float(measured[name]) for name in ARM_JOINTS},
        float(measured["gripper"]),
        waypoints,
        limits_override or preset.motion_limits,
        metadata={
            "transition": "preset",
            "preset": preset.name,
            "artifact_sha256": preset.artifact_sha256,
            "preserved_joints": sorted(preserve),
            "preserved_gripper": preserve_gripper,
        },
    )


def plan_joint_pose_transition(
    planner: SO101MotionPlanner,
    measured: Mapping[str, float],
    target: Mapping[str, float],
    limits: MotionLimits,
    *,
    name: str,
    segment_validator: SegmentValidator | None = None,
) -> MotionPlan:
    """Preflight and time-parameterize one complete named joint pose."""

    required = {*ARM_JOINTS, "gripper"}
    missing = sorted(required.difference(target))
    if missing:
        raise ValueError(f"{name} target is missing joints: {missing}")
    endpoint = {joint: float(target[joint]) for joint in ARM_JOINTS}
    for joint, value in endpoint.items():
        if not math.isfinite(value):
            raise ValueError(f"{name} target {joint} is not finite")
        lower, upper = planner.joint_limits_deg[joint]
        if not lower <= value <= upper:
            raise ValueError(
                f"{name} target {joint}={value:.3f} is outside the URDF range "
                f"[{lower:.3f}, {upper:.3f}] deg"
            )
    gripper = float(target["gripper"])
    if not math.isfinite(gripper) or not 0.0 <= gripper <= 100.0:
        raise ValueError(f"{name} target gripper must be within [0, 100]")
    start = {joint: float(measured[joint]) for joint in ARM_JOINTS}
    if segment_validator is not None:
        segment_validator(start, endpoint)
    achieved = planner.forward([*(endpoint[joint] for joint in ARM_JOINTS), gripper])
    waypoint = WaypointResult(
        target=CartesianTarget(
            position_m=tuple(float(value) for value in achieved[:3, 3]),
            gripper_position=gripper,
            name=name,
        ),
        joint_positions_deg=endpoint,
        gripper_position=gripper,
        achieved_position_m=tuple(float(value) for value in achieved[:3, 3]),
        position_error_m=0.0,
        ik_iterations=0,
        converged=True,
    )
    return generate_joint_trajectory(
        start,
        float(measured["gripper"]),
        [waypoint],
        limits,
        metadata={"transition": "joint_pose", "name": name},
    )


class ActiveTransition:
    """Stream a preflighted plan, then hold its endpoint until measured arrival."""

    def __init__(self, plan: MotionPlan, name: str) -> None:
        self.plan = plan
        self.name = name
        self.sample_index = 1
        self._final_hold_attempts = 0

    @property
    def complete(self) -> bool:
        return self.sample_index >= len(self.plan.samples)

    def next_sparse(
        self,
        measured: Mapping[str, float],
        arrival_tolerance_deg: float = 4.0,
    ):
        """Issue one timed sample; finish within physical servo settling error.

        The loaded SO-101 follower can settle about 3.4 degrees away from a
        preset endpoint under gravity even while its servo reports healthy.
        Four degrees prevents that normal residual error from permanently
        blocking interactive jogging after Home or partial Home.
        """

        if self.complete:
            return {}
        final_index = len(self.plan.samples) - 1
        sample = self.plan.samples[self.sample_index]
        action = sample.to_lerobot_action()
        is_final = self.sample_index == final_index
        tolerance = arrival_tolerance_deg if is_final else 0.05
        remaining = {
            name: value
            for name, value in action.items()
            if abs(float(measured[name.removesuffix(".pos")]) - value) > tolerance
        }
        if is_final:
            residuals = ", ".join(
                (
                    f"{feature.removesuffix('.pos')} "
                    f"measured={float(measured[feature.removesuffix('.pos')]):.3f} "
                    f"target={float(target):.3f} "
                    f"error={float(measured[feature.removesuffix('.pos')]) - float(target):+.3f}"
                )
                for feature, target in action.items()
            )
            if remaining:
                self._final_hold_attempts += 1
                log = (
                    LOGGER.info
                    if self._final_hold_attempts == 1
                    else LOGGER.warning
                    if self._final_hold_attempts % 20 == 0
                    else None
                )
                if log is not None:
                    log(
                        "transition_endpoint_wait name=%s attempt=%d "
                        "tolerance=%.3f residuals=[%s]",
                        self.name,
                        self._final_hold_attempts,
                        tolerance,
                        residuals,
                    )
            else:
                self.sample_index += 1
                LOGGER.info(
                    "transition_complete name=%s final_hold_attempts=%d "
                    "tolerance=%.3f residuals=[%s]",
                    self.name,
                    self._final_hold_attempts,
                    tolerance,
                    residuals,
                )
        else:
            self.sample_index += 1
        return remaining
