"""Empirical wrist-camera safety boundaries for the SO-101.

The official URDF does not contain the camera mount.  This module therefore
does not claim geometric collision checking.  It records one observed
camera/base contact pose and implements the narrower rule supplied by the
operator: reject a pose only when the gripper frame is near that contact
location *relative to the rotating base joint* and its approach axis points
farther downward than at contact in that same frame while wrist roll lies on
the empirically measured shorter arc between two mechanical danger edges.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from numbers import Real
from pathlib import Path
from types import MappingProxyType
from typing import Any, Mapping, Sequence

import numpy as np

from .kinematics import ARM_JOINTS, SO101MotionPlanner
from .models import ALL_JOINT_NAMES


SO101_ROTATING_BASE_FRAME = "shoulder_link"


def _finite_real(value: object, name: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, Real)
        or not math.isfinite(float(value))
    ):
        raise ValueError(f"{name} must be a finite real number")
    return float(value)


def _finite_nonnegative(value: object, name: str) -> float:
    result = _finite_real(value, name)
    if result < 0.0:
        raise ValueError(f"{name} must be non-negative")
    return result


def _angular_distance_deg(first_deg: float, second_deg: float) -> float:
    """Return the shortest unsigned separation of two degree angles."""

    return abs((first_deg - second_deg + 180.0) % 360.0 - 180.0)


def _signed_angular_delta_deg(angle_deg: float, reference_deg: float) -> float:
    """Return angle-reference on the shortest signed path in degrees."""

    return (angle_deg - reference_deg + 180.0) % 360.0 - 180.0


def _inside_shorter_angular_arc_deg(
    angle_deg: float,
    endpoint_a_deg: float,
    endpoint_b_deg: float,
    *,
    epsilon_deg: float = 0.0,
) -> bool:
    """Return whether an angle lies on the inclusive shorter endpoint arc."""

    span = _signed_angular_delta_deg(endpoint_b_deg, endpoint_a_deg)
    offset = _signed_angular_delta_deg(angle_deg, endpoint_a_deg)
    if span >= 0.0:
        return -epsilon_deg <= offset <= span + epsilon_deg
    return span - epsilon_deg <= offset <= epsilon_deg


def _vector3(value: Sequence[float], name: str) -> tuple[float, float, float]:
    array = np.asarray(value, dtype=float)
    if array.shape != (3,) or not np.all(np.isfinite(array)):
        raise ValueError(f"{name} must contain exactly three finite values")
    return tuple(float(item) for item in array)


def _unit_vector3(
    value: Sequence[float],
    name: str,
) -> tuple[float, float, float]:
    array = np.asarray(_vector3(value, name), dtype=float)
    norm = float(np.linalg.norm(array))
    if norm <= 1e-12:
        raise ValueError(f"{name} must have non-zero length")
    array /= norm
    return tuple(float(item) for item in array)


def _joint_mapping(
    values: Sequence[float] | Mapping[str, float],
    name: str,
) -> dict[str, float]:
    if isinstance(values, Mapping):
        missing = set(ARM_JOINTS) - set(values)
        unknown = set(values) - set(ALL_JOINT_NAMES)
        if missing or unknown:
            raise ValueError(
                f"{name} must contain all five arm joints and only optional "
                f"gripper; missing={sorted(missing)}, "
                f"unknown={sorted(unknown)}"
            )
        result = {
            joint: _finite_real(values[joint], f"{name}.{joint}")
            for joint in ARM_JOINTS
        }
        if "gripper" in values:
            result["gripper"] = _finite_real(
                values["gripper"],
                f"{name}.gripper",
            )
        return result

    array = np.asarray(values, dtype=float)
    if array.shape not in {(5,), (6,)} or not np.all(np.isfinite(array)):
        raise ValueError(
            f"{name} must contain five finite arm joints or five plus gripper"
        )
    result = {
        joint: float(array[index])
        for index, joint in enumerate(ARM_JOINTS)
    }
    if array.shape == (6,):
        result["gripper"] = float(array[5])
    return result


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


@dataclass(frozen=True)
class AdaptiveSegmentCheckOptions:
    """Resolution for checking continuous joint interpolation."""

    max_joint_step_deg: float = 0.25

    def __post_init__(self) -> None:
        value = _finite_nonnegative(
            self.max_joint_step_deg,
            "max_joint_step_deg",
        )
        if value <= 0.0:
            raise ValueError("max_joint_step_deg must be greater than zero")
        if value > 0.25:
            raise ValueError(
                "max_joint_step_deg cannot exceed the calibrated 0.25° "
                "safety-check resolution"
            )
        object.__setattr__(self, "max_joint_step_deg", value)

    def to_dict(self) -> dict[str, float]:
        return {"max_joint_step_deg": self.max_joint_step_deg}

    @classmethod
    def from_dict(
        cls,
        data: Mapping[str, object],
    ) -> "AdaptiveSegmentCheckOptions":
        return cls(max_joint_step_deg=data["max_joint_step_deg"])  # type: ignore[arg-type]


@dataclass(frozen=True)
class CameraPoseAssessment:
    """Result of evaluating one end-effector pose."""

    hazardous: bool
    position_in_reference_m: tuple[float, float, float]
    tool_direction_in_reference: tuple[float, float, float]
    distance_from_contact_m: float
    downward_elevation_deg: float
    contact_downward_elevation_deg: float
    additional_downward_deg: float
    inside_position_neighborhood: bool
    more_downward_than_contact: bool
    wrist_roll_deg: float | None
    safe_wrist_roll_center_deg: float | None
    wrist_roll_deviation_from_safe_deg: float | None
    minimum_dangerous_wrist_roll_deviation_deg: float | None
    dangerous_wrist_roll_endpoint_a_deg: float | None
    dangerous_wrist_roll_endpoint_b_deg: float | None
    inside_dangerous_wrist_roll_zone: bool

    def to_dict(self) -> dict[str, object]:
        return {
            "hazardous": self.hazardous,
            "position_in_reference_m": list(self.position_in_reference_m),
            "tool_direction_in_reference": list(
                self.tool_direction_in_reference
            ),
            "distance_from_contact_m": self.distance_from_contact_m,
            "downward_elevation_deg": self.downward_elevation_deg,
            "contact_downward_elevation_deg": (
                self.contact_downward_elevation_deg
            ),
            "additional_downward_deg": self.additional_downward_deg,
            "inside_position_neighborhood": (
                self.inside_position_neighborhood
            ),
            "more_downward_than_contact": (
                self.more_downward_than_contact
            ),
            "wrist_roll_deg": self.wrist_roll_deg,
            "safe_wrist_roll_center_deg": (
                self.safe_wrist_roll_center_deg
            ),
            "wrist_roll_deviation_from_safe_deg": (
                self.wrist_roll_deviation_from_safe_deg
            ),
            "minimum_dangerous_wrist_roll_deviation_deg": (
                self.minimum_dangerous_wrist_roll_deviation_deg
            ),
            "dangerous_wrist_roll_endpoint_a_deg": (
                self.dangerous_wrist_roll_endpoint_a_deg
            ),
            "dangerous_wrist_roll_endpoint_b_deg": (
                self.dangerous_wrist_roll_endpoint_b_deg
            ),
            "inside_dangerous_wrist_roll_zone": (
                self.inside_dangerous_wrist_roll_zone
            ),
        }


@dataclass(frozen=True)
class CameraSegmentAssessment:
    """Result of adaptively checking a joint-space segment."""

    hazardous: bool
    checked_pose_count: int
    first_hazard_fraction: float | None
    first_hazard: CameraPoseAssessment | None

    def to_dict(self) -> dict[str, object]:
        return {
            "hazardous": self.hazardous,
            "checked_pose_count": self.checked_pose_count,
            "first_hazard_fraction": self.first_hazard_fraction,
            "first_hazard": (
                None
                if self.first_hazard is None
                else self.first_hazard.to_dict()
            ),
        }


@dataclass(frozen=True)
class WristCameraSafetyBoundary:
    """One localized, empirically observed camera/base contact boundary."""

    contact_joint_positions_deg: Mapping[str, float]
    contact_ee_position_in_reference_m: tuple[float, float, float]
    contact_tool_direction_in_reference: tuple[float, float, float]
    position_radius_m: float
    urdf_sha256: str
    motor_calibration_sha256: str | None = None
    target_frame_name: str = "gripper_frame_link"
    reference_frame_name: str = SO101_ROTATING_BASE_FRAME
    tool_axis_ee: tuple[float, float, float] = (0.0, 0.0, 1.0)
    down_axis_in_reference: tuple[float, float, float] = (0.0, 0.0, 1.0)
    minimum_additional_downward_deg: float = 0.0
    safe_wrist_roll_center_deg: float | None = None
    minimum_dangerous_wrist_roll_deviation_deg: float | None = None
    dangerous_wrist_roll_endpoint_a_deg: float | None = None
    dangerous_wrist_roll_endpoint_b_deg: float | None = None
    comparison_epsilon_deg: float = 1e-6
    segment_check: AdaptiveSegmentCheckOptions = field(
        default_factory=AdaptiveSegmentCheckOptions
    )
    robot_id: str | None = None
    recorded_at: str | None = None
    metadata: Mapping[str, Any] = field(default_factory=dict)
    schema_version: int = 1

    def __post_init__(self) -> None:
        if self.schema_version != 1:
            raise ValueError(
                f"Unsupported camera-boundary schema {self.schema_version}"
            )
        joints = _joint_mapping(
            self.contact_joint_positions_deg,
            "contact_joint_positions_deg",
        )
        object.__setattr__(
            self,
            "contact_joint_positions_deg",
            MappingProxyType(joints),
        )
        object.__setattr__(
            self,
            "contact_ee_position_in_reference_m",
            _vector3(
                self.contact_ee_position_in_reference_m,
                "contact_ee_position_in_reference_m",
            ),
        )
        object.__setattr__(
            self,
            "contact_tool_direction_in_reference",
            _unit_vector3(
                self.contact_tool_direction_in_reference,
                "contact_tool_direction_in_reference",
            ),
        )
        object.__setattr__(
            self,
            "tool_axis_ee",
            _unit_vector3(self.tool_axis_ee, "tool_axis_ee"),
        )
        object.__setattr__(
            self,
            "down_axis_in_reference",
            _unit_vector3(
                self.down_axis_in_reference,
                "down_axis_in_reference",
            ),
        )
        radius = _finite_nonnegative(
            self.position_radius_m,
            "position_radius_m",
        )
        if radius <= 0.0:
            raise ValueError("position_radius_m must be greater than zero")
        object.__setattr__(self, "position_radius_m", radius)
        object.__setattr__(
            self,
            "minimum_additional_downward_deg",
            _finite_nonnegative(
                self.minimum_additional_downward_deg,
                "minimum_additional_downward_deg",
            ),
        )
        if (self.safe_wrist_roll_center_deg is None) != (
            self.minimum_dangerous_wrist_roll_deviation_deg is None
        ):
            raise ValueError(
                "safe_wrist_roll_center_deg and "
                "minimum_dangerous_wrist_roll_deviation_deg must both be "
                "set or both be null"
            )
        if (self.dangerous_wrist_roll_endpoint_a_deg is None) != (
            self.dangerous_wrist_roll_endpoint_b_deg is None
        ):
            raise ValueError(
                "dangerous_wrist_roll_endpoint_a_deg and "
                "dangerous_wrist_roll_endpoint_b_deg must both be set or "
                "both be null"
            )
        if (
            self.safe_wrist_roll_center_deg is not None
            and self.dangerous_wrist_roll_endpoint_a_deg is not None
        ):
            raise ValueError(
                "Configure either the legacy symmetric wrist-roll gate or "
                "the measured dangerous wrist-roll arc, not both"
            )
        if self.safe_wrist_roll_center_deg is not None:
            safe_roll = _finite_real(
                self.safe_wrist_roll_center_deg,
                "safe_wrist_roll_center_deg",
            )
            dangerous_deviation = _finite_nonnegative(
                self.minimum_dangerous_wrist_roll_deviation_deg,
                "minimum_dangerous_wrist_roll_deviation_deg",
            )
            if dangerous_deviation <= 0.0 or dangerous_deviation > 180.0:
                raise ValueError(
                    "minimum_dangerous_wrist_roll_deviation_deg must be "
                    "within (0, 180]"
                )
            contact_deviation = _angular_distance_deg(
                joints["wrist_roll"],
                safe_roll,
            )
            if contact_deviation + 1e-9 < dangerous_deviation:
                raise ValueError(
                    "Recorded contact wrist_roll must lie inside the "
                    "dangerous wrist-roll zone"
                )
            object.__setattr__(
                self,
                "safe_wrist_roll_center_deg",
                safe_roll,
            )
            object.__setattr__(
                self,
                "minimum_dangerous_wrist_roll_deviation_deg",
                dangerous_deviation,
            )
        if self.dangerous_wrist_roll_endpoint_a_deg is not None:
            endpoint_a = _finite_real(
                self.dangerous_wrist_roll_endpoint_a_deg,
                "dangerous_wrist_roll_endpoint_a_deg",
            )
            endpoint_b = _finite_real(
                self.dangerous_wrist_roll_endpoint_b_deg,
                "dangerous_wrist_roll_endpoint_b_deg",
            )
            arc_width = _angular_distance_deg(endpoint_a, endpoint_b)
            if arc_width <= 0.0 or arc_width >= 180.0:
                raise ValueError(
                    "Measured dangerous wrist-roll endpoints must form a "
                    "non-zero shorter arc of less than 180 degrees"
                )
            if not _inside_shorter_angular_arc_deg(
                joints["wrist_roll"],
                endpoint_a,
                endpoint_b,
                epsilon_deg=1e-9,
            ):
                raise ValueError(
                    "Recorded contact wrist_roll must lie inside the "
                    "measured dangerous wrist-roll arc"
                )
            object.__setattr__(
                self,
                "dangerous_wrist_roll_endpoint_a_deg",
                endpoint_a,
            )
            object.__setattr__(
                self,
                "dangerous_wrist_roll_endpoint_b_deg",
                endpoint_b,
            )
        object.__setattr__(
            self,
            "comparison_epsilon_deg",
            _finite_nonnegative(
                self.comparison_epsilon_deg,
                "comparison_epsilon_deg",
            ),
        )
        if (
            not isinstance(self.urdf_sha256, str)
            or len(self.urdf_sha256) != 64
            or any(
                character not in "0123456789abcdef"
                for character in self.urdf_sha256.lower()
            )
        ):
            raise ValueError("urdf_sha256 must be a 64-character hex digest")
        object.__setattr__(self, "urdf_sha256", self.urdf_sha256.lower())
        if self.motor_calibration_sha256 is not None:
            calibration_hash = self.motor_calibration_sha256
            if (
                not isinstance(calibration_hash, str)
                or len(calibration_hash) != 64
                or any(
                    character not in "0123456789abcdef"
                    for character in calibration_hash.lower()
                )
            ):
                raise ValueError(
                    "motor_calibration_sha256 must be None or a "
                    "64-character hex digest"
                )
            object.__setattr__(
                self,
                "motor_calibration_sha256",
                calibration_hash.lower(),
            )
        if not isinstance(self.target_frame_name, str) or not self.target_frame_name:
            raise ValueError("target_frame_name must be a non-empty string")
        if (
            not isinstance(self.reference_frame_name, str)
            or not self.reference_frame_name
        ):
            raise ValueError(
                "reference_frame_name must be a non-empty string"
            )
        if self.reference_frame_name != SO101_ROTATING_BASE_FRAME:
            raise ValueError(
                "SO-101 wrist-camera boundaries must use the rotating "
                f"base-joint frame {SO101_ROTATING_BASE_FRAME!r}; "
                f"got {self.reference_frame_name!r}"
            )
        if self.reference_frame_name == self.target_frame_name:
            raise ValueError(
                "reference_frame_name must differ from target_frame_name"
            )
        if self.robot_id is not None and (
            not isinstance(self.robot_id, str) or not self.robot_id
        ):
            raise ValueError("robot_id must be None or a non-empty string")
        if self.recorded_at is not None and (
            not isinstance(self.recorded_at, str) or not self.recorded_at
        ):
            raise ValueError("recorded_at must be None or a non-empty string")
        metadata = dict(self.metadata)
        try:
            json.dumps(metadata)
        except (TypeError, ValueError) as exc:
            raise ValueError("metadata must be JSON serializable") from exc
        object.__setattr__(self, "metadata", MappingProxyType(metadata))

    @property
    def contact_downward_elevation_deg(self) -> float:
        """Signed elevation toward world-down; larger means more downward."""

        tool = np.asarray(
            self.contact_tool_direction_in_reference,
            dtype=float,
        )
        down = np.asarray(self.down_axis_in_reference, dtype=float)
        return math.degrees(
            math.asin(float(np.clip(np.dot(tool, down), -1.0, 1.0)))
        )

    @classmethod
    def from_contact_pose(
        cls,
        kinematics: SO101MotionPlanner,
        contact_joint_positions_deg: Sequence[float] | Mapping[str, float],
        *,
        position_radius_m: float = 0.03,
        reference_frame_name: str = SO101_ROTATING_BASE_FRAME,
        motor_calibration_path: str | Path | None = None,
        minimum_additional_downward_deg: float = 0.0,
        safe_wrist_roll_center_deg: float | None = None,
        minimum_dangerous_wrist_roll_deviation_deg: float | None = None,
        dangerous_wrist_roll_endpoint_a_deg: float | None = None,
        dangerous_wrist_roll_endpoint_b_deg: float | None = None,
        comparison_epsilon_deg: float = 1e-6,
        segment_check: AdaptiveSegmentCheckOptions | None = None,
        robot_id: str | None = None,
        recorded_at: str | None = None,
        metadata: Mapping[str, Any] | None = None,
    ) -> "WristCameraSafetyBoundary":
        """Record a boundary without enforcing the URDF's soft joint limits."""

        joints = _joint_mapping(
            contact_joint_positions_deg,
            "contact_joint_positions_deg",
        )
        world_reference = np.asarray(
            kinematics.forward_frame(joints, reference_frame_name),
            dtype=float,
        )
        relative_transform = np.asarray(
            kinematics.forward_relative_to(joints, reference_frame_name),
            dtype=float,
        )
        if (
            world_reference.shape != (4, 4)
            or relative_transform.shape != (4, 4)
            or not np.all(np.isfinite(world_reference))
            or not np.all(np.isfinite(relative_transform))
        ):
            raise ValueError("Contact-pose FK did not return a finite 4x4 transform")
        tool_axis = (
            relative_transform[:3, :3] @ np.array([0.0, 0.0, 1.0])
        )
        down_in_reference = (
            world_reference[:3, :3].T @ np.array([0.0, 0.0, -1.0])
        )
        return cls(
            contact_joint_positions_deg=joints,
            contact_ee_position_in_reference_m=tuple(
                relative_transform[:3, 3]
            ),
            contact_tool_direction_in_reference=tuple(tool_axis),
            position_radius_m=position_radius_m,
            urdf_sha256=_sha256(kinematics.urdf_path),
            motor_calibration_sha256=(
                None
                if motor_calibration_path is None
                else _sha256(
                    Path(motor_calibration_path).expanduser().resolve()
                )
            ),
            target_frame_name=kinematics.target_frame_name,
            reference_frame_name=reference_frame_name,
            tool_axis_ee=(0.0, 0.0, 1.0),
            down_axis_in_reference=tuple(down_in_reference),
            minimum_additional_downward_deg=(
                minimum_additional_downward_deg
            ),
            safe_wrist_roll_center_deg=safe_wrist_roll_center_deg,
            minimum_dangerous_wrist_roll_deviation_deg=(
                minimum_dangerous_wrist_roll_deviation_deg
            ),
            dangerous_wrist_roll_endpoint_a_deg=(
                dangerous_wrist_roll_endpoint_a_deg
            ),
            dangerous_wrist_roll_endpoint_b_deg=(
                dangerous_wrist_roll_endpoint_b_deg
            ),
            comparison_epsilon_deg=comparison_epsilon_deg,
            segment_check=(
                AdaptiveSegmentCheckOptions()
                if segment_check is None
                else segment_check
            ),
            robot_id=robot_id,
            recorded_at=recorded_at,
            metadata={} if metadata is None else metadata,
        )

    def validate_kinematics(
        self,
        kinematics: SO101MotionPlanner,
    ) -> None:
        if kinematics.target_frame_name != self.target_frame_name:
            raise ValueError(
                "Camera boundary target frame mismatch: "
                f"recorded={self.target_frame_name!r}, "
                f"current={kinematics.target_frame_name!r}"
            )
        current_hash = _sha256(kinematics.urdf_path)
        if current_hash != self.urdf_sha256:
            raise ValueError(
                "Camera boundary URDF hash mismatch; recapture the empirical "
                "contact boundary before relying on it"
            )

        contact = dict(self.contact_joint_positions_deg)
        world_reference = np.asarray(
            kinematics.forward_frame(
                contact,
                self.reference_frame_name,
            ),
            dtype=float,
        )
        relative = np.asarray(
            kinematics.forward_relative_to(
                contact,
                self.reference_frame_name,
            ),
            dtype=float,
        )
        expected_position = relative[:3, 3]
        expected_tool = relative[:3, :3] @ np.asarray(
            self.tool_axis_ee,
            dtype=float,
        )
        expected_tool /= np.linalg.norm(expected_tool)
        expected_down = world_reference[:3, :3].T @ np.array(
            [0.0, 0.0, -1.0]
        )
        expected_down /= np.linalg.norm(expected_down)
        stored_position = np.asarray(
            self.contact_ee_position_in_reference_m,
            dtype=float,
        )
        stored_tool = np.asarray(
            self.contact_tool_direction_in_reference,
            dtype=float,
        )
        stored_down = np.asarray(
            self.down_axis_in_reference,
            dtype=float,
        )
        if not (
            np.allclose(
                stored_position,
                expected_position,
                rtol=0.0,
                atol=1e-9,
            )
            and np.allclose(
                stored_tool,
                expected_tool,
                rtol=0.0,
                atol=1e-9,
            )
            and np.allclose(
                stored_down,
                expected_down,
                rtol=0.0,
                atol=1e-9,
            )
        ):
            raise ValueError(
                "Camera boundary contact geometry does not match FK at its "
                "stored contact joints; restore or recapture the boundary"
            )

    def validate_motor_calibration(
        self,
        calibration_path: str | Path,
    ) -> None:
        if self.motor_calibration_sha256 is None:
            return
        path = Path(calibration_path).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(
                f"Camera-boundary motor calibration not found: {path}"
            )
        if _sha256(path) != self.motor_calibration_sha256:
            raise ValueError(
                "Camera boundary motor-calibration hash mismatch; recapture "
                "the empirical contact boundary"
            )

    def assess_relative_transform(
        self,
        transform: Sequence[Sequence[float]] | np.ndarray,
        *,
        wrist_roll_deg: float | None = None,
    ) -> CameraPoseAssessment:
        matrix = np.asarray(transform, dtype=float)
        if matrix.shape != (4, 4) or not np.all(np.isfinite(matrix)):
            raise ValueError("Camera safety FK transform must be a finite 4x4 matrix")

        position = matrix[:3, 3]
        tool = matrix[:3, :3] @ np.asarray(self.tool_axis_ee, dtype=float)
        tool_norm = float(np.linalg.norm(tool))
        if tool_norm <= 1e-12:
            raise ValueError("Camera safety tool direction has zero length")
        tool /= tool_norm
        down = np.asarray(self.down_axis_in_reference, dtype=float)
        elevation = math.degrees(
            math.asin(float(np.clip(np.dot(tool, down), -1.0, 1.0)))
        )
        contact_elevation = self.contact_downward_elevation_deg
        additional = elevation - contact_elevation
        distance = float(
            np.linalg.norm(
                position
                - np.asarray(
                    self.contact_ee_position_in_reference_m,
                    dtype=float,
                )
            )
        )
        inside = distance <= self.position_radius_m
        more_downward = additional > (
            self.minimum_additional_downward_deg
            + self.comparison_epsilon_deg
        )
        if self.dangerous_wrist_roll_endpoint_a_deg is not None:
            if wrist_roll_deg is None:
                raise ValueError(
                    "wrist_roll_deg is required by this camera boundary"
                )
            resolved_wrist_roll = _finite_real(
                wrist_roll_deg,
                "wrist_roll_deg",
            )
            wrist_roll_deviation = None
            assert self.dangerous_wrist_roll_endpoint_b_deg is not None
            inside_dangerous_roll_zone = _inside_shorter_angular_arc_deg(
                resolved_wrist_roll,
                self.dangerous_wrist_roll_endpoint_a_deg,
                self.dangerous_wrist_roll_endpoint_b_deg,
                epsilon_deg=self.comparison_epsilon_deg,
            )
        elif self.safe_wrist_roll_center_deg is None:
            resolved_wrist_roll = (
                None
                if wrist_roll_deg is None
                else _finite_real(wrist_roll_deg, "wrist_roll_deg")
            )
            wrist_roll_deviation = None
            inside_dangerous_roll_zone = True
        else:
            if wrist_roll_deg is None:
                raise ValueError(
                    "wrist_roll_deg is required by this camera boundary"
                )
            resolved_wrist_roll = _finite_real(
                wrist_roll_deg,
                "wrist_roll_deg",
            )
            wrist_roll_deviation = _angular_distance_deg(
                resolved_wrist_roll,
                self.safe_wrist_roll_center_deg,
            )
            assert (
                self.minimum_dangerous_wrist_roll_deviation_deg
                is not None
            )
            inside_dangerous_roll_zone = (
                wrist_roll_deviation
                + self.comparison_epsilon_deg
                >= self.minimum_dangerous_wrist_roll_deviation_deg
            )
        return CameraPoseAssessment(
            hazardous=(
                inside
                and more_downward
                and inside_dangerous_roll_zone
            ),
            position_in_reference_m=tuple(
                float(value) for value in position
            ),
            tool_direction_in_reference=tuple(
                float(value) for value in tool
            ),
            distance_from_contact_m=distance,
            downward_elevation_deg=elevation,
            contact_downward_elevation_deg=contact_elevation,
            additional_downward_deg=additional,
            inside_position_neighborhood=inside,
            more_downward_than_contact=more_downward,
            wrist_roll_deg=resolved_wrist_roll,
            safe_wrist_roll_center_deg=self.safe_wrist_roll_center_deg,
            wrist_roll_deviation_from_safe_deg=wrist_roll_deviation,
            minimum_dangerous_wrist_roll_deviation_deg=(
                self.minimum_dangerous_wrist_roll_deviation_deg
            ),
            dangerous_wrist_roll_endpoint_a_deg=(
                self.dangerous_wrist_roll_endpoint_a_deg
            ),
            dangerous_wrist_roll_endpoint_b_deg=(
                self.dangerous_wrist_roll_endpoint_b_deg
            ),
            inside_dangerous_wrist_roll_zone=(
                inside_dangerous_roll_zone
            ),
        )

    def _assess_joint_pose_unchecked(
        self,
        kinematics: SO101MotionPlanner,
        joint_positions_deg: Sequence[float] | Mapping[str, float],
    ) -> CameraPoseAssessment:
        joints = _joint_mapping(
            joint_positions_deg,
            "joint_positions_deg",
        )
        return self.assess_relative_transform(
            kinematics.forward_relative_to(
                joints,
                self.reference_frame_name,
            ),
            wrist_roll_deg=joints["wrist_roll"],
        )

    def assess_joint_pose(
        self,
        kinematics: SO101MotionPlanner,
        joint_positions_deg: Sequence[float] | Mapping[str, float],
    ) -> CameraPoseAssessment:
        self.validate_kinematics(kinematics)
        return self._assess_joint_pose_unchecked(
            kinematics,
            joint_positions_deg,
        )

    def assess_joint_segment(
        self,
        kinematics: SO101MotionPlanner,
        start_joint_positions_deg: Sequence[float] | Mapping[str, float],
        end_joint_positions_deg: Sequence[float] | Mapping[str, float],
    ) -> CameraSegmentAssessment:
        """Adaptively sample linear joint interpolation, including endpoints."""

        self.validate_kinematics(kinematics)
        start = _joint_mapping(
            start_joint_positions_deg,
            "start_joint_positions_deg",
        )
        end = _joint_mapping(
            end_joint_positions_deg,
            "end_joint_positions_deg",
        )
        max_delta = max(
            abs(end[name] - start[name]) for name in ARM_JOINTS
        )
        intervals = max(
            1,
            int(
                math.ceil(
                    max_delta / self.segment_check.max_joint_step_deg
                )
            ),
        )
        checked = 0
        for index in range(intervals + 1):
            fraction = index / intervals
            interpolated = {
                name: start[name] + fraction * (end[name] - start[name])
                for name in ARM_JOINTS
            }
            assessment = self._assess_joint_pose_unchecked(
                kinematics,
                interpolated,
            )
            checked += 1
            if assessment.hazardous:
                return CameraSegmentAssessment(
                    hazardous=True,
                    checked_pose_count=checked,
                    first_hazard_fraction=fraction,
                    first_hazard=assessment,
                )
        return CameraSegmentAssessment(
            hazardous=False,
            checked_pose_count=checked,
            first_hazard_fraction=None,
            first_hazard=None,
        )

    def to_dict(self) -> dict[str, object]:
        return {
            "schema_version": self.schema_version,
            "contact_joint_positions_deg": dict(
                self.contact_joint_positions_deg
            ),
            "contact_ee_position_in_reference_m": list(
                self.contact_ee_position_in_reference_m
            ),
            "contact_tool_direction_in_reference": list(
                self.contact_tool_direction_in_reference
            ),
            "contact_downward_elevation_deg": (
                self.contact_downward_elevation_deg
            ),
            "position_radius_m": self.position_radius_m,
            "minimum_additional_downward_deg": (
                self.minimum_additional_downward_deg
            ),
            "safe_wrist_roll_center_deg": (
                self.safe_wrist_roll_center_deg
            ),
            "minimum_dangerous_wrist_roll_deviation_deg": (
                self.minimum_dangerous_wrist_roll_deviation_deg
            ),
            "dangerous_wrist_roll_endpoint_a_deg": (
                self.dangerous_wrist_roll_endpoint_a_deg
            ),
            "dangerous_wrist_roll_endpoint_b_deg": (
                self.dangerous_wrist_roll_endpoint_b_deg
            ),
            "comparison_epsilon_deg": self.comparison_epsilon_deg,
            "tool_axis_ee": list(self.tool_axis_ee),
            "down_axis_in_reference": list(
                self.down_axis_in_reference
            ),
            "target_frame_name": self.target_frame_name,
            "reference_frame_name": self.reference_frame_name,
            "urdf_sha256": self.urdf_sha256,
            "motor_calibration_sha256": (
                self.motor_calibration_sha256
            ),
            "segment_check": self.segment_check.to_dict(),
            "robot_id": self.robot_id,
            "recorded_at": self.recorded_at,
            "metadata": dict(self.metadata),
        }

    @classmethod
    def from_dict(
        cls,
        data: Mapping[str, object],
    ) -> "WristCameraSafetyBoundary":
        schema_version = data.get("schema_version", 1)
        if (
            isinstance(schema_version, bool)
            or not isinstance(schema_version, int)
        ):
            raise ValueError("schema_version must be the integer 1")
        target_frame_name = data.get(
            "target_frame_name",
            "gripper_frame_link",
        )
        reference_frame_name = data.get(
            "reference_frame_name",
            SO101_ROTATING_BASE_FRAME,
        )
        if not isinstance(target_frame_name, str):
            raise ValueError("target_frame_name must be a string")
        if not isinstance(reference_frame_name, str):
            raise ValueError("reference_frame_name must be a string")
        robot_id = data.get("robot_id")
        recorded_at = data.get("recorded_at")
        if robot_id is not None and not isinstance(robot_id, str):
            raise ValueError("robot_id must be null or a string")
        if recorded_at is not None and not isinstance(recorded_at, str):
            raise ValueError("recorded_at must be null or a string")
        segment_data = data.get(
            "segment_check",
            {"max_joint_step_deg": 0.25},
        )
        if not isinstance(segment_data, Mapping):
            raise ValueError("segment_check must be an object")
        result = cls(
            schema_version=schema_version,
            contact_joint_positions_deg=data["contact_joint_positions_deg"],  # type: ignore[arg-type]
            contact_ee_position_in_reference_m=tuple(  # type: ignore[arg-type]
                data["contact_ee_position_in_reference_m"]
            ),
            contact_tool_direction_in_reference=tuple(  # type: ignore[arg-type]
                data["contact_tool_direction_in_reference"]
            ),
            position_radius_m=data["position_radius_m"],  # type: ignore[arg-type]
            minimum_additional_downward_deg=data.get(
                "minimum_additional_downward_deg",
                0.0,
            ),  # type: ignore[arg-type]
            safe_wrist_roll_center_deg=data.get(
                "safe_wrist_roll_center_deg"
            ),  # type: ignore[arg-type]
            minimum_dangerous_wrist_roll_deviation_deg=data.get(
                "minimum_dangerous_wrist_roll_deviation_deg"
            ),  # type: ignore[arg-type]
            dangerous_wrist_roll_endpoint_a_deg=data.get(
                "dangerous_wrist_roll_endpoint_a_deg"
            ),  # type: ignore[arg-type]
            dangerous_wrist_roll_endpoint_b_deg=data.get(
                "dangerous_wrist_roll_endpoint_b_deg"
            ),  # type: ignore[arg-type]
            comparison_epsilon_deg=data.get(
                "comparison_epsilon_deg",
                1e-6,
            ),  # type: ignore[arg-type]
            tool_axis_ee=tuple(data.get("tool_axis_ee", (0.0, 0.0, 1.0))),  # type: ignore[arg-type]
            down_axis_in_reference=tuple(  # type: ignore[arg-type]
                data.get("down_axis_in_reference", (0.0, 0.0, 1.0))
            ),
            target_frame_name=target_frame_name,
            reference_frame_name=reference_frame_name,
            urdf_sha256=str(data["urdf_sha256"]),
            motor_calibration_sha256=(
                None
                if data.get("motor_calibration_sha256") is None
                else str(data["motor_calibration_sha256"])
            ),
            segment_check=AdaptiveSegmentCheckOptions.from_dict(
                segment_data
            ),
            robot_id=robot_id,
            recorded_at=recorded_at,
            metadata=data.get("metadata", {}),  # type: ignore[arg-type]
        )
        recorded_elevation = data.get("contact_downward_elevation_deg")
        if recorded_elevation is not None and not math.isclose(
            result.contact_downward_elevation_deg,
            _finite_real(
                recorded_elevation,
                "contact_downward_elevation_deg",
            ),
            rel_tol=0.0,
            abs_tol=1e-6,
        ):
            raise ValueError(
                "Stored contact downward elevation does not match the "
                "stored tool direction"
            )
        return result

    def to_json(self, *, indent: int | None = 2) -> str:
        return json.dumps(self.to_dict(), indent=indent, sort_keys=True)

    @classmethod
    def from_json(cls, payload: str) -> "WristCameraSafetyBoundary":
        data = json.loads(payload)
        if not isinstance(data, Mapping):
            raise ValueError("Camera boundary JSON must contain an object")
        return cls.from_dict(data)

    @classmethod
    def load(cls, path: str | Path) -> "WristCameraSafetyBoundary":
        return cls.from_json(Path(path).expanduser().read_text())

    def save(self, path: str | Path) -> None:
        destination = Path(path).expanduser()
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(self.to_json() + "\n")
