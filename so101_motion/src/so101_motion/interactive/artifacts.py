"""Versioned, hash-bound artifacts required by interactive physical control.

The schemas in this module deliberately contain no device I/O.  They make
missing physical calibration explicit and let sessions reject mismatched
robot/model/calibration combinations before any command is written.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from types import MappingProxyType
from typing import Any, Mapping, Sequence, TypeVar

from ..models import ALL_JOINT_NAMES, ARM_JOINT_NAMES, MotionLimits


def canonical_json(data: Mapping[str, object]) -> str:
    return json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False)


def sha256_payload(data: Mapping[str, object]) -> str:
    return hashlib.sha256(canonical_json(data).encode("utf-8")).hexdigest()


def sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with Path(path).expanduser().resolve().open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _finite(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} must be numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _matrix4(value: Sequence[Sequence[float]], name: str) -> tuple[tuple[float, ...], ...]:
    if len(value) != 4 or any(len(row) != 4 for row in value):
        raise ValueError(f"{name} must be a 4x4 matrix")
    matrix = tuple(
        tuple(_finite(component, f"{name}[{row}][{column}]") for column, component in enumerate(items))
        for row, items in enumerate(value)
    )
    if any(abs(matrix[3][index] - expected) > 1e-8 for index, expected in enumerate((0, 0, 0, 1))):
        raise ValueError(f"{name} must be a homogeneous transform")
    return matrix


def _joint_map(
    value: Mapping[str, float],
    name: str,
    *,
    names: Sequence[str] = ALL_JOINT_NAMES,
) -> Mapping[str, float]:
    missing = sorted(set(names) - set(value))
    extra = sorted(set(value) - set(names))
    if missing or extra:
        raise ValueError(f"{name} has missing={missing}, unexpected={extra}")
    return MappingProxyType(
        {joint: _finite(value[joint], f"{name}.{joint}") for joint in names}
    )


def _bounds_map(
    value: Mapping[str, Sequence[float]], name: str
) -> Mapping[str, tuple[float, float]]:
    missing = sorted(set(ALL_JOINT_NAMES) - set(value))
    extra = sorted(set(value) - set(ALL_JOINT_NAMES))
    if missing or extra:
        raise ValueError(f"{name} has missing={missing}, unexpected={extra}")
    result: dict[str, tuple[float, float]] = {}
    for joint in ALL_JOINT_NAMES:
        pair = value[joint]
        if len(pair) != 2:
            raise ValueError(f"{name}.{joint} must be [minimum, maximum]")
        lower = _finite(pair[0], f"{name}.{joint}[0]")
        upper = _finite(pair[1], f"{name}.{joint}[1]")
        if lower > upper:
            raise ValueError(f"{name}.{joint} minimum exceeds maximum")
        result[joint] = (lower, upper)
    return MappingProxyType(result)


@dataclass(frozen=True, slots=True)
class ToolFrameArtifact:
    robot_id: str
    transform_G_T: tuple[tuple[float, ...], ...]
    urdf_sha256: str
    schema_version: int = 1
    notes: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(self, "transform_G_T", _matrix4(self.transform_G_T, "transform_G_T"))
        if not self.robot_id or not self.urdf_sha256:
            raise ValueError("robot_id and urdf_sha256 are required")

    def to_dict(self) -> dict[str, object]:
        return asdict(self)

    @property
    def artifact_sha256(self) -> str:
        return sha256_payload(self.to_dict())

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "ToolFrameArtifact":
        return cls(**data)  # type: ignore[arg-type]


@dataclass(frozen=True, slots=True)
class CameraExtrinsicArtifact:
    robot_id: str
    camera_role: str
    camera_identity: str
    transform_G_K: tuple[tuple[float, ...], ...]
    tool_frame_sha256: str
    motor_calibration_sha256: str
    schema_version: int = 1
    verified_at: str = ""
    notes: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(self, "transform_G_K", _matrix4(self.transform_G_K, "transform_G_K"))
        required = (
            self.robot_id,
            self.camera_role,
            self.camera_identity,
            self.tool_frame_sha256,
            self.motor_calibration_sha256,
        )
        if any(not value for value in required):
            raise ValueError("camera extrinsic identity and binding fields are required")

    @property
    def rotation_GK(self) -> tuple[tuple[float, float, float], ...]:
        return tuple(tuple(row[:3]) for row in self.transform_G_K[:3])  # type: ignore[return-value]

    def to_dict(self) -> dict[str, object]:
        return asdict(self)

    @property
    def artifact_sha256(self) -> str:
        return sha256_payload(self.to_dict())

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "CameraExtrinsicArtifact":
        return cls(**data)  # type: ignore[arg-type]


@dataclass(frozen=True, slots=True)
class CameraMotionEnvelope:
    """Operator-approved joint envelope for camera-plane physical motions."""

    robot_id: str
    joint_bounds: Mapping[str, tuple[float, float]]
    camera_extrinsic_sha256: str
    camera_boundary_sha256: str
    motor_calibration_sha256: str
    schema_version: int = 1
    approved: bool = False
    verified_at: str = ""
    notes: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(self, "joint_bounds", _bounds_map(self.joint_bounds, "joint_bounds"))
        if not self.robot_id:
            raise ValueError("robot_id is required")

    def contains(self, pose: Mapping[str, float]) -> bool:
        return all(
            self.joint_bounds[name][0] <= float(pose[name]) <= self.joint_bounds[name][1]
            for name in ALL_JOINT_NAMES
        )

    def to_dict(self) -> dict[str, object]:
        return {
            "schema_version": self.schema_version,
            "robot_id": self.robot_id,
            "joint_bounds": {name: list(pair) for name, pair in self.joint_bounds.items()},
            "camera_extrinsic_sha256": self.camera_extrinsic_sha256,
            "camera_boundary_sha256": self.camera_boundary_sha256,
            "motor_calibration_sha256": self.motor_calibration_sha256,
            "approved": self.approved,
            "verified_at": self.verified_at,
            "notes": self.notes,
        }

    @property
    def artifact_sha256(self) -> str:
        return sha256_payload(self.to_dict())

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "CameraMotionEnvelope":
        return cls(**data)  # type: ignore[arg-type]


@dataclass(frozen=True, slots=True)
class JawMappingArtifact:
    robot_id: str
    open_units: float
    closed_units: float
    motor_calibration_sha256: str
    schema_version: int = 1
    contact_classifier_validated: bool = False
    notes: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(self, "open_units", _finite(self.open_units, "open_units"))
        object.__setattr__(self, "closed_units", _finite(self.closed_units, "closed_units"))
        if math.isclose(self.open_units, self.closed_units, abs_tol=1e-9):
            raise ValueError("jaw endpoints must differ")
        if not self.robot_id or not self.motor_calibration_sha256:
            raise ValueError("robot_id and motor_calibration_sha256 are required")

    def open_fraction(self, units: float) -> float:
        fraction = (self.closed_units - float(units)) / (self.closed_units - self.open_units)
        return max(0.0, min(1.0, fraction))

    def to_dict(self) -> dict[str, object]:
        return asdict(self)

    @property
    def artifact_sha256(self) -> str:
        return sha256_payload(self.to_dict())

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "JawMappingArtifact":
        return cls(**data)  # type: ignore[arg-type]


@dataclass(frozen=True, slots=True)
class TelemetryThreshold:
    load_warn: float | None = None
    load_critical: float | None = None
    current_warn: float | None = None
    current_critical: float | None = None
    temperature_min_c: float | None = None
    temperature_max_c: float | None = None
    voltage_min_raw: float | None = None
    voltage_max_raw: float | None = None
    tracking_error_critical: float = 3.0
    stall_velocity: float = 0.5
    warning_dwell_s: float = 0.5
    overload_dwell_s: float = 0.35
    clear_dwell_s: float = 1.0
    max_age_s: float = 0.75

    def __post_init__(self) -> None:
        for name in (
            "load_warn", "load_critical", "current_warn", "current_critical",
            "temperature_min_c", "temperature_max_c", "voltage_min_raw", "voltage_max_raw",
            "tracking_error_critical", "stall_velocity", "warning_dwell_s",
            "overload_dwell_s", "clear_dwell_s", "max_age_s",
        ):
            value = getattr(self, name)
            if value is not None:
                numeric = _finite(value, name)
                if numeric < 0:
                    raise ValueError(f"{name} cannot be negative")
                object.__setattr__(self, name, numeric)
        for lower_name, upper_name in (
            ("temperature_min_c", "temperature_max_c"),
            ("voltage_min_raw", "voltage_max_raw"),
        ):
            lower, upper = getattr(self, lower_name), getattr(self, upper_name)
            if lower is not None and upper is not None and lower > upper:
                raise ValueError(f"{lower_name} exceeds {upper_name}")


@dataclass(frozen=True, slots=True)
class TelemetryProfile:
    robot_id: str
    motor_model: str
    thresholds: Mapping[str, TelemetryThreshold]
    motor_calibration_sha256: str
    schema_version: int = 1
    validated: bool = False
    overload_status_mask: int | None = None
    notes: str = ""

    def __post_init__(self) -> None:
        missing = sorted(set(ALL_JOINT_NAMES) - set(self.thresholds))
        extra = sorted(set(self.thresholds) - set(ALL_JOINT_NAMES))
        if missing or extra:
            raise ValueError(f"thresholds has missing={missing}, unexpected={extra}")
        normalized = {
            name: value if isinstance(value, TelemetryThreshold) else TelemetryThreshold(**value)
            for name, value in self.thresholds.items()
        }
        object.__setattr__(self, "thresholds", MappingProxyType(normalized))
        if not self.robot_id or not self.motor_model or not self.motor_calibration_sha256:
            raise ValueError("telemetry profile identity and binding fields are required")

    def to_dict(self) -> dict[str, object]:
        return {
            "schema_version": self.schema_version,
            "robot_id": self.robot_id,
            "motor_model": self.motor_model,
            "thresholds": {name: asdict(value) for name, value in self.thresholds.items()},
            "motor_calibration_sha256": self.motor_calibration_sha256,
            "validated": self.validated,
            "overload_status_mask": self.overload_status_mask,
            "notes": self.notes,
        }

    @property
    def artifact_sha256(self) -> str:
        return sha256_payload(self.to_dict())

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "TelemetryProfile":
        return cls(**data)  # type: ignore[arg-type]


@dataclass(frozen=True, slots=True)
class PresetArtifact:
    name: str
    robot_id: str
    joint_positions_deg: Mapping[str, float]
    gripper_position: float | None
    gripper_policy: str
    entry_anchor_deg: Mapping[str, float]
    allowed_entry_region_deg: Mapping[str, tuple[float, float]]
    entry_waypoints: tuple[Mapping[str, float], ...] = ()
    motion_limits: MotionLimits = field(default_factory=MotionLimits)
    urdf_sha256: str = ""
    motor_calibration_sha256: str = ""
    camera_boundary_sha256: str = ""
    schema_version: int = 1
    verified_at: str = ""
    verification_notes: str = ""

    def __post_init__(self) -> None:
        object.__setattr__(self, "joint_positions_deg", _joint_map(self.joint_positions_deg, "joint_positions_deg", names=ARM_JOINT_NAMES))
        object.__setattr__(self, "entry_anchor_deg", _joint_map(self.entry_anchor_deg, "entry_anchor_deg", names=ARM_JOINT_NAMES))
        arm_bounds = {name: self.allowed_entry_region_deg[name] for name in ARM_JOINT_NAMES}
        if set(self.allowed_entry_region_deg) != set(ARM_JOINT_NAMES):
            raise ValueError("allowed_entry_region_deg must cover the five arm joints")
        normalized_bounds: dict[str, tuple[float, float]] = {}
        for name, pair in arm_bounds.items():
            if len(pair) != 2:
                raise ValueError(f"allowed_entry_region_deg.{name} must have two values")
            lower, upper = (_finite(pair[0], name), _finite(pair[1], name))
            if lower > upper:
                raise ValueError(f"allowed_entry_region_deg.{name} is reversed")
            normalized_bounds[name] = (lower, upper)
        object.__setattr__(self, "allowed_entry_region_deg", MappingProxyType(normalized_bounds))
        object.__setattr__(
            self,
            "entry_waypoints",
            tuple(_joint_map(item, f"entry_waypoints[{index}]", names=ARM_JOINT_NAMES) for index, item in enumerate(self.entry_waypoints)),
        )
        if self.gripper_policy not in {"preserve", "explicit"}:
            raise ValueError("gripper_policy must be 'preserve' or 'explicit'")
        if self.gripper_policy == "explicit" and self.gripper_position is None:
            raise ValueError("explicit gripper policy requires gripper_position")
        if self.gripper_position is not None and not 0 <= _finite(self.gripper_position, "gripper_position") <= 100:
            raise ValueError("gripper_position must be within [0, 100]")

    def accepts_entry(self, measured: Mapping[str, float]) -> bool:
        return all(
            self.allowed_entry_region_deg[name][0]
            <= float(measured[name])
            <= self.allowed_entry_region_deg[name][1]
            for name in ARM_JOINT_NAMES
        )

    def to_dict(self) -> dict[str, object]:
        return {
            "schema_version": self.schema_version,
            "name": self.name,
            "robot_id": self.robot_id,
            "joint_positions_deg": dict(self.joint_positions_deg),
            "gripper_position": self.gripper_position,
            "gripper_policy": self.gripper_policy,
            "entry_anchor_deg": dict(self.entry_anchor_deg),
            "allowed_entry_region_deg": {name: list(pair) for name, pair in self.allowed_entry_region_deg.items()},
            "entry_waypoints": [dict(item) for item in self.entry_waypoints],
            "motion_limits": self.motion_limits.to_dict(),
            "urdf_sha256": self.urdf_sha256,
            "motor_calibration_sha256": self.motor_calibration_sha256,
            "camera_boundary_sha256": self.camera_boundary_sha256,
            "verified_at": self.verified_at,
            "verification_notes": self.verification_notes,
        }

    @property
    def artifact_sha256(self) -> str:
        return sha256_payload(self.to_dict())

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "PresetArtifact":
        payload = dict(data)
        payload["motion_limits"] = MotionLimits.from_dict(payload.get("motion_limits", {}))
        return cls(**payload)  # type: ignore[arg-type]


ArtifactT = TypeVar(
    "ArtifactT",
    ToolFrameArtifact,
    CameraExtrinsicArtifact,
    CameraMotionEnvelope,
    JawMappingArtifact,
    TelemetryProfile,
    PresetArtifact,
)


def load_artifact(path: str | Path, artifact_type: type[ArtifactT]) -> ArtifactT:
    payload = json.loads(Path(path).expanduser().resolve().read_text(encoding="utf-8"))
    if not isinstance(payload, dict):
        raise ValueError("artifact root must be a JSON object")
    return artifact_type.from_dict(payload)


def save_artifact(path: str | Path, artifact: Any) -> Path:
    destination = Path(path).expanduser().resolve()
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(
        json.dumps(artifact.to_dict(), indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    return destination
