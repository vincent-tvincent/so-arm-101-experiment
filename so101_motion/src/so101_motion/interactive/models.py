"""Frozen data contracts shared by interactive input, IK, and simulation."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from numbers import Real
from types import MappingProxyType
from typing import Mapping, Sequence

from ..models import ARM_JOINT_NAMES


def _finite(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise TypeError(f"{name} must be a real number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _positive(value: object, name: str) -> float:
    result = _finite(value, name)
    if result <= 0.0:
        raise ValueError(f"{name} must be positive")
    return result


def _vector(
    values: Sequence[float], length: int, name: str
) -> tuple[float, ...]:
    if isinstance(values, (str, bytes)) or len(values) != length:
        raise ValueError(f"{name} must contain exactly {length} values")
    return tuple(_finite(value, f"{name}[{index}]") for index, value in enumerate(values))


def _arm_mapping(values: Mapping[str, float], name: str) -> Mapping[str, float]:
    missing = sorted(set(ARM_JOINT_NAMES) - set(values))
    extra = sorted(set(values) - set(ARM_JOINT_NAMES))
    if missing or extra:
        raise ValueError(f"{name} has missing={missing}, unexpected={extra}")
    return MappingProxyType(
        {
            joint_name: _finite(values[joint_name], f"{name}.{joint_name}")
            for joint_name in ARM_JOINT_NAMES
        }
    )


class OrientationMode(str, Enum):
    ELEVATION_ROLL = "elevation_roll"
    POSITION_ONLY = "position_only"
    STRAIGHT_DOWN_LOCKED = "straight_down_locked"
    CAMERA_PLANE_LOCKED = "camera_plane_locked"


class JogProfileName(str, Enum):
    FINE = "fine"
    NORMAL = "normal"
    COARSE = "coarse"
    FAST = "fast"
    MAXIMUM = "maximum"


class DiscreteEvent(str, Enum):
    TOGGLE_CONTROL_SOURCE = "toggle_control_source"
    TOGGLE_GRIPPER_CLUTCH = "toggle_gripper_clutch"
    TOGGLE_POSITION_ONLY = "toggle_position_only"
    ALIGN_STRAIGHT_DOWN = "align_straight_down"
    TOGGLE_DOWN_LOCK = "toggle_down_lock"
    ALIGN_CAMERA_PLANE = "align_camera_plane"
    TOGGLE_CAMERA_LOCK = "toggle_camera_lock"
    WRIST_ROLL_REFERENCE_MINUS_90 = "wrist_roll_reference_minus_90"
    WRIST_ROLL_REFERENCE = "wrist_roll_reference"
    WRIST_ROLL_REFERENCE_PLUS_90 = "wrist_roll_reference_plus_90"
    REQUEST_HOME = "request_home"
    REQUEST_HOME_PRESERVE_WRIST = "request_home_preserve_wrist"
    REQUEST_FOLD = "request_fold"
    REQUEST_LEADER_POSE = "request_leader_pose"
    MARK_CRITICAL_POINT = "mark_critical_point"
    REMOVE_CRITICAL_POINT = "remove_critical_point"
    GENERATE_TRAJECTORIES = "generate_trajectories"
    SELECT_PREVIOUS_CANDIDATE = "select_previous_candidate"
    SELECT_NEXT_CANDIDATE = "select_next_candidate"
    REPLAY_SIMULATION = "replay_simulation"
    FINISH_EPISODE = "finish_episode"
    DISCARD_EPISODE = "discard_episode"
    SOFTWARE_ABORT = "software_abort"


class ReasonCode(str, Enum):
    OK = "OK"
    NO_CHANGE = "NO_CHANGE"
    INPUT_HEARTBEAT_LOST = "INPUT_HEARTBEAT_LOST"
    DEADMAN_RELEASED = "DEADMAN_RELEASED"
    IK_NO_CONVERGENCE = "IK_NO_CONVERGENCE"
    IK_SEMANTIC_RESIDUAL = "IK_SEMANTIC_RESIDUAL"
    IK_DEADLINE = "IK_DEADLINE"
    JOINT_LIMIT = "JOINT_LIMIT"
    RATE_LIMIT = "RATE_LIMIT"
    CAMERA_BOUNDARY = "CAMERA_BOUNDARY"
    CAMERA_HOLD = "CAMERA_HOLD"
    CAMERA_RECOVERY = "CAMERA_RECOVERY"
    CAMERA_MOTION_ENVELOPE = "CAMERA_MOTION_ENVELOPE"
    DOWN_LOCK_ACTIVE = "DOWN_LOCK_ACTIVE"
    CAMERA_PLANE_LOCK_ACTIVE = "CAMERA_PLANE_LOCK_ACTIVE"
    CAMERA_EXTRINSIC_UNAVAILABLE = "CAMERA_EXTRINSIC_UNAVAILABLE"
    CAMERA_PLANE_UNREACHABLE = "CAMERA_PLANE_UNREACHABLE"
    PRESET_UNAVAILABLE = "PRESET_UNAVAILABLE"
    PRESET_ENTRY_INVALID = "PRESET_ENTRY_INVALID"
    START_OUTSIDE_IK_DOMAIN = "START_OUTSIDE_IK_DOMAIN"
    STALE_OBSERVATION = "STALE_OBSERVATION"
    STALE_CAMERA = "STALE_CAMERA"
    SOFTWARE_STOP_TIMEOUT = "SOFTWARE_STOP_TIMEOUT"
    SERVO_OVERLOAD = "SERVO_OVERLOAD"
    GRIPPER_CONTACT = "GRIPPER_CONTACT"
    ACTION_ALTERED = "ACTION_ALTERED"
    DISPATCH_FAILED = "DISPATCH_FAILED"
    STALE_GENERATION = "STALE_GENERATION"
    MOTION_LEASE_INVALID = "MOTION_LEASE_INVALID"
    LEADER_UNAVAILABLE = "LEADER_UNAVAILABLE"
    LEADER_PICKUP_REQUIRED = "LEADER_PICKUP_REQUIRED"
    PROTECTIVE_HOLD = "PROTECTIVE_HOLD"


@dataclass(frozen=True, slots=True)
class JogProfile:
    name: JogProfileName
    xyz_speed_m_s: float
    orientation_speed_rad_s: float
    jaw_speed_units_s: float

    def __post_init__(self) -> None:
        if not isinstance(self.name, JogProfileName):
            object.__setattr__(self, "name", JogProfileName(self.name))
        object.__setattr__(
            self, "xyz_speed_m_s", _positive(self.xyz_speed_m_s, "xyz_speed_m_s")
        )
        object.__setattr__(
            self,
            "orientation_speed_rad_s",
            _positive(self.orientation_speed_rad_s, "orientation_speed_rad_s"),
        )
        object.__setattr__(
            self,
            "jaw_speed_units_s",
            _positive(self.jaw_speed_units_s, "jaw_speed_units_s"),
        )


@dataclass(frozen=True, slots=True)
class ControlIntent:
    sequence: int
    source_monotonic_ns: int
    held_codes: tuple[str, ...]
    translation_velocity_W_m_s: tuple[float, float, float]
    elevation_rate_rad_s: float
    tool_roll_rate_rad_s: float
    jaw_velocity_units_s: float
    profile: JogProfileName
    deadman_active: bool
    input_fresh: bool
    discrete_events: tuple[DiscreteEvent, ...] = ()

    def __post_init__(self) -> None:
        if isinstance(self.sequence, bool) or self.sequence < 0:
            raise ValueError("sequence must be a non-negative integer")
        if isinstance(self.source_monotonic_ns, bool) or self.source_monotonic_ns < 0:
            raise ValueError("source_monotonic_ns must be a non-negative integer")
        if any(not isinstance(code, str) or not code for code in self.held_codes):
            raise ValueError("held_codes must contain non-empty strings")
        object.__setattr__(self, "held_codes", tuple(sorted(set(self.held_codes))))
        object.__setattr__(
            self,
            "translation_velocity_W_m_s",
            _vector(self.translation_velocity_W_m_s, 3, "translation_velocity_W_m_s"),
        )
        for field_name in (
            "elevation_rate_rad_s",
            "tool_roll_rate_rad_s",
            "jaw_velocity_units_s",
        ):
            object.__setattr__(self, field_name, _finite(getattr(self, field_name), field_name))
        if not isinstance(self.profile, JogProfileName):
            object.__setattr__(self, "profile", JogProfileName(self.profile))
        object.__setattr__(
            self,
            "discrete_events",
            tuple(
                event if isinstance(event, DiscreteEvent) else DiscreteEvent(event)
                for event in self.discrete_events
            ),
        )

    @property
    def has_continuous_motion(self) -> bool:
        return any(abs(value) > 0.0 for value in self.translation_velocity_W_m_s) or any(
            abs(value) > 0.0
            for value in (
                self.elevation_rate_rad_s,
                self.tool_roll_rate_rad_s,
                self.jaw_velocity_units_s,
            )
        )


@dataclass(frozen=True, slots=True)
class InteractiveTarget:
    position_W_m: tuple[float, float, float]
    orientation_mode: OrientationMode
    orientation_quaternion_xyzw: tuple[float, float, float, float]
    elevation_rad: float
    tool_roll_rad: float
    free_azimuth_rad: float
    jaw_position: float
    down_lock_heading_rad: float | None = None
    camera_normal_sign: int | None = None
    preferred_camera_in_plane_yaw_rad: float | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "position_W_m", _vector(self.position_W_m, 3, "position_W_m"))
        if not isinstance(self.orientation_mode, OrientationMode):
            object.__setattr__(
                self, "orientation_mode", OrientationMode(self.orientation_mode)
            )
        quaternion = _vector(
            self.orientation_quaternion_xyzw, 4, "orientation_quaternion_xyzw"
        )
        norm = math.sqrt(sum(value * value for value in quaternion))
        if norm <= 1e-12:
            raise ValueError("orientation_quaternion_xyzw cannot be zero")
        object.__setattr__(
            self,
            "orientation_quaternion_xyzw",
            tuple(value / norm for value in quaternion),
        )
        for field_name in ("elevation_rad", "tool_roll_rad", "free_azimuth_rad"):
            object.__setattr__(self, field_name, _finite(getattr(self, field_name), field_name))
        jaw = _finite(self.jaw_position, "jaw_position")
        if not 0.0 <= jaw <= 100.0:
            raise ValueError("jaw_position must be within [0, 100]")
        object.__setattr__(self, "jaw_position", jaw)
        if self.down_lock_heading_rad is not None:
            object.__setattr__(
                self,
                "down_lock_heading_rad",
                _finite(self.down_lock_heading_rad, "down_lock_heading_rad"),
            )
        if self.camera_normal_sign not in (None, -1, 1):
            raise ValueError("camera_normal_sign must be -1, 1, or None")
        if self.preferred_camera_in_plane_yaw_rad is not None:
            object.__setattr__(
                self,
                "preferred_camera_in_plane_yaw_rad",
                _finite(
                    self.preferred_camera_in_plane_yaw_rad,
                    "preferred_camera_in_plane_yaw_rad",
                ),
            )


@dataclass(frozen=True, slots=True)
class ResolvedPose:
    target: InteractiveTarget
    joint_positions_deg: Mapping[str, float]
    achieved_position_W_m: tuple[float, float, float]
    achieved_orientation_quaternion_xyzw: tuple[float, float, float, float]
    position_error_m: float
    semantic_error_rad: float | None
    chosen_free_angle_rad: float | None
    ik_iterations: int

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "joint_positions_deg",
            _arm_mapping(self.joint_positions_deg, "joint_positions_deg"),
        )
        object.__setattr__(
            self,
            "achieved_position_W_m",
            _vector(self.achieved_position_W_m, 3, "achieved_position_W_m"),
        )
        quaternion = _vector(
            self.achieved_orientation_quaternion_xyzw,
            4,
            "achieved_orientation_quaternion_xyzw",
        )
        norm = math.sqrt(sum(value * value for value in quaternion))
        if norm <= 1e-12:
            raise ValueError("achieved_orientation_quaternion_xyzw cannot be zero")
        object.__setattr__(
            self,
            "achieved_orientation_quaternion_xyzw",
            tuple(value / norm for value in quaternion),
        )
        object.__setattr__(
            self,
            "position_error_m",
            _finite(self.position_error_m, "position_error_m"),
        )
        if self.position_error_m < 0.0:
            raise ValueError("position_error_m cannot be negative")
        if self.semantic_error_rad is not None:
            semantic_error = _finite(self.semantic_error_rad, "semantic_error_rad")
            if semantic_error < 0.0:
                raise ValueError("semantic_error_rad cannot be negative")
            object.__setattr__(self, "semantic_error_rad", semantic_error)
        if self.chosen_free_angle_rad is not None:
            object.__setattr__(
                self,
                "chosen_free_angle_rad",
                _finite(self.chosen_free_angle_rad, "chosen_free_angle_rad"),
            )
        if isinstance(self.ik_iterations, bool) or self.ik_iterations < 1:
            raise ValueError("ik_iterations must be a positive integer")


@dataclass(frozen=True, slots=True)
class CommandDecision:
    accepted: bool
    reason_code: ReasonCode
    message: str
    user_desired_target: InteractiveTarget
    accepted_achievable_target: InteractiveTarget
    resolved_pose: ResolvedPose | None = None
    sparse_action: Mapping[str, float] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not isinstance(self.reason_code, ReasonCode):
            object.__setattr__(self, "reason_code", ReasonCode(self.reason_code))
        if not isinstance(self.message, str):
            raise TypeError("message must be a string")
        frozen_action: dict[str, float] = {}
        allowed = {f"{name}.pos" for name in (*ARM_JOINT_NAMES, "gripper")}
        unknown = sorted(set(self.sparse_action) - allowed)
        if unknown:
            raise ValueError(f"sparse_action contains unexpected features: {unknown}")
        for name, value in self.sparse_action.items():
            frozen_action[name] = _finite(value, f"sparse_action.{name}")
        object.__setattr__(self, "sparse_action", MappingProxyType(frozen_action))
