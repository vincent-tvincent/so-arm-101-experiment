"""Immutable, backend-neutral motion data for the SO-101.

The five arm joints use degrees.  The gripper deliberately has separate fields
because LeRobot exposes it in calibrated units (normally 0 to 100), not
degrees.  Cartesian positions use metres and rotations use radians.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from numbers import Real
from types import MappingProxyType
from typing import Any, Mapping, Sequence


ARM_JOINT_NAMES = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
)
GRIPPER_NAME = "gripper"
ALL_JOINT_NAMES = (*ARM_JOINT_NAMES, GRIPPER_NAME)

NumericLimit = float | Mapping[str, float]
PartialNumericLimit = float | Mapping[str, float]


def _finite_float(value: object, field_name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise TypeError(f"{field_name} must be a real number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{field_name} must be finite")
    return result


def _nonnegative_float(value: object, field_name: str) -> float:
    result = _finite_float(value, field_name)
    if result < 0.0:
        raise ValueError(f"{field_name} cannot be negative")
    return result


def _positive_float(value: object, field_name: str) -> float:
    result = _finite_float(value, field_name)
    if result <= 0.0:
        raise ValueError(f"{field_name} must be positive")
    return result


def _float_triplet(value: Sequence[float], field_name: str) -> tuple[float, float, float]:
    if isinstance(value, (str, bytes)) or len(value) != 3:
        raise ValueError(f"{field_name} must contain exactly three values")
    return tuple(
        _finite_float(component, f"{field_name}[{index}]")
        for index, component in enumerate(value)
    )  # type: ignore[return-value]


def _numeric_mapping(
    value: Mapping[str, float],
    expected_names: Sequence[str],
    field_name: str,
    *,
    positive: bool = False,
) -> Mapping[str, float]:
    expected = set(expected_names)
    received = set(value)
    missing = sorted(expected - received)
    extra = sorted(received - expected)
    if missing or extra:
        details = []
        if missing:
            details.append(f"missing {missing}")
        if extra:
            details.append(f"unexpected {extra}")
        raise ValueError(f"{field_name} has invalid joint names: {', '.join(details)}")

    validator = _positive_float if positive else _finite_float
    frozen = {
        name: validator(value[name], f"{field_name}.{name}")
        for name in expected_names
    }
    return MappingProxyType(frozen)


def _limit_value(value: NumericLimit, field_name: str) -> NumericLimit:
    if isinstance(value, Mapping):
        return _numeric_mapping(
            value,
            ARM_JOINT_NAMES,
            field_name,
            positive=True,
        )
    return _positive_float(value, field_name)


def _limit_to_data(value: NumericLimit) -> float | dict[str, float]:
    if isinstance(value, Mapping):
        return dict(value)
    return float(value)


def _partial_limit_value(
    value: PartialNumericLimit | None,
    field_name: str,
) -> PartialNumericLimit | None:
    if value is None:
        return None
    if not isinstance(value, Mapping):
        return _positive_float(value, field_name)

    unknown = sorted(set(value) - set(ARM_JOINT_NAMES))
    if unknown:
        raise ValueError(
            f"{field_name} has unexpected joint names: {unknown}"
        )
    if not value:
        raise ValueError(f"{field_name} mapping cannot be empty")
    return MappingProxyType(
        {
            str(name): _positive_float(
                limit,
                f"{field_name}.{name}",
            )
            for name, limit in value.items()
        }
    )


def _partial_limit_to_data(
    value: PartialNumericLimit | None,
) -> float | dict[str, float] | None:
    if value is None:
        return None
    return _limit_to_data(value)


def _freeze_json_value(value: object, field_name: str = "metadata") -> object:
    if value is None or isinstance(value, (str, bool)):
        return value
    if isinstance(value, int):
        return value
    if isinstance(value, Real):
        return _finite_float(value, field_name)
    if isinstance(value, Mapping):
        frozen: dict[str, object] = {}
        for key, item in value.items():
            if not isinstance(key, str):
                raise TypeError(f"{field_name} keys must be strings")
            frozen[key] = _freeze_json_value(item, f"{field_name}.{key}")
        return MappingProxyType(frozen)
    if isinstance(value, (list, tuple)):
        return tuple(
            _freeze_json_value(item, f"{field_name}[{index}]")
            for index, item in enumerate(value)
        )
    raise TypeError(f"{field_name} must contain only JSON-compatible values")


def _freeze_metadata(value: Mapping[str, object], field_name: str = "metadata") -> Mapping[str, object]:
    frozen = _freeze_json_value(value, field_name)
    assert isinstance(frozen, Mapping)
    return frozen


def _thaw_json_value(value: object) -> object:
    if isinstance(value, Mapping):
        return {key: _thaw_json_value(item) for key, item in value.items()}
    if isinstance(value, tuple):
        return [_thaw_json_value(item) for item in value]
    return value


@dataclass(frozen=True, slots=True)
class MotionLimits:
    """Timing limits for synchronized SO-101 joint motion.

    A scalar arm-joint limit applies to all five arm joints.  A mapping must
    explicitly contain all five names in :data:`ARM_JOINT_NAMES`.
    """

    control_rate_hz: float = 30.0
    max_joint_speed_deg_s: NumericLimit = 10.0
    max_joint_acceleration_deg_s2: NumericLimit = 20.0
    max_gripper_speed_units_s: float = 20.0
    max_gripper_acceleration_units_s2: float = 40.0

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "control_rate_hz",
            _positive_float(self.control_rate_hz, "control_rate_hz"),
        )
        object.__setattr__(
            self,
            "max_joint_speed_deg_s",
            _limit_value(
                self.max_joint_speed_deg_s,
                "max_joint_speed_deg_s",
            ),
        )
        object.__setattr__(
            self,
            "max_joint_acceleration_deg_s2",
            _limit_value(
                self.max_joint_acceleration_deg_s2,
                "max_joint_acceleration_deg_s2",
            ),
        )
        object.__setattr__(
            self,
            "max_gripper_speed_units_s",
            _positive_float(
                self.max_gripper_speed_units_s,
                "max_gripper_speed_units_s",
            ),
        )
        object.__setattr__(
            self,
            "max_gripper_acceleration_units_s2",
            _positive_float(
                self.max_gripper_acceleration_units_s2,
                "max_gripper_acceleration_units_s2",
            ),
        )

    def joint_speed_deg_s(self, joint_name: str) -> float:
        if joint_name not in ARM_JOINT_NAMES:
            raise KeyError(f"Unknown arm joint: {joint_name}")
        value = self.max_joint_speed_deg_s
        return float(value[joint_name] if isinstance(value, Mapping) else value)

    def joint_acceleration_deg_s2(self, joint_name: str) -> float:
        if joint_name not in ARM_JOINT_NAMES:
            raise KeyError(f"Unknown arm joint: {joint_name}")
        value = self.max_joint_acceleration_deg_s2
        return float(value[joint_name] if isinstance(value, Mapping) else value)

    def to_dict(self) -> dict[str, object]:
        return {
            "control_rate_hz": self.control_rate_hz,
            "max_joint_speed_deg_s": _limit_to_data(
                self.max_joint_speed_deg_s
            ),
            "max_joint_acceleration_deg_s2": _limit_to_data(
                self.max_joint_acceleration_deg_s2
            ),
            "max_gripper_speed_units_s": self.max_gripper_speed_units_s,
            "max_gripper_acceleration_units_s2": (
                self.max_gripper_acceleration_units_s2
            ),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "MotionLimits":
        return cls(
            control_rate_hz=data.get("control_rate_hz", 30.0),  # type: ignore[arg-type]
            max_joint_speed_deg_s=data.get(
                "max_joint_speed_deg_s", 10.0
            ),  # type: ignore[arg-type]
            max_joint_acceleration_deg_s2=data.get(
                "max_joint_acceleration_deg_s2", 20.0
            ),  # type: ignore[arg-type]
            max_gripper_speed_units_s=data.get(
                "max_gripper_speed_units_s", 20.0
            ),  # type: ignore[arg-type]
            max_gripper_acceleration_units_s2=data.get(
                "max_gripper_acceleration_units_s2", 40.0
            ),  # type: ignore[arg-type]
        )


@dataclass(frozen=True, slots=True)
class MotionLimitOverrides:
    """Optional per-waypoint changes merged onto the plan's base limits.

    A joint-limit mapping may name only the joints that need a different
    value. Unspecified fields and joints inherit the base :class:`MotionLimits`.
    The trajectory sample rate is deliberately plan-wide and cannot be changed
    per waypoint.
    """

    max_joint_speed_deg_s: PartialNumericLimit | None = None
    max_joint_acceleration_deg_s2: PartialNumericLimit | None = None
    max_gripper_speed_units_s: float | None = None
    max_gripper_acceleration_units_s2: float | None = None

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "max_joint_speed_deg_s",
            _partial_limit_value(
                self.max_joint_speed_deg_s,
                "max_joint_speed_deg_s",
            ),
        )
        object.__setattr__(
            self,
            "max_joint_acceleration_deg_s2",
            _partial_limit_value(
                self.max_joint_acceleration_deg_s2,
                "max_joint_acceleration_deg_s2",
            ),
        )
        for field_name in (
            "max_gripper_speed_units_s",
            "max_gripper_acceleration_units_s2",
        ):
            value = getattr(self, field_name)
            if value is not None:
                object.__setattr__(
                    self,
                    field_name,
                    _positive_float(value, field_name),
                )

    @staticmethod
    def _merge_joint_limit(
        base: MotionLimits,
        override: PartialNumericLimit | None,
        *,
        acceleration: bool,
    ) -> NumericLimit:
        if override is None:
            return (
                base.max_joint_acceleration_deg_s2
                if acceleration
                else base.max_joint_speed_deg_s
            )
        if not isinstance(override, Mapping):
            return float(override)
        return {
            name: (
                float(override[name])
                if name in override
                else (
                    base.joint_acceleration_deg_s2(name)
                    if acceleration
                    else base.joint_speed_deg_s(name)
                )
            )
            for name in ARM_JOINT_NAMES
        }

    def apply_to(self, base: MotionLimits) -> MotionLimits:
        if not isinstance(base, MotionLimits):
            raise TypeError("base must be MotionLimits")
        return MotionLimits(
            control_rate_hz=base.control_rate_hz,
            max_joint_speed_deg_s=self._merge_joint_limit(
                base,
                self.max_joint_speed_deg_s,
                acceleration=False,
            ),
            max_joint_acceleration_deg_s2=self._merge_joint_limit(
                base,
                self.max_joint_acceleration_deg_s2,
                acceleration=True,
            ),
            max_gripper_speed_units_s=(
                base.max_gripper_speed_units_s
                if self.max_gripper_speed_units_s is None
                else self.max_gripper_speed_units_s
            ),
            max_gripper_acceleration_units_s2=(
                base.max_gripper_acceleration_units_s2
                if self.max_gripper_acceleration_units_s2 is None
                else self.max_gripper_acceleration_units_s2
            ),
        )

    def to_dict(self) -> dict[str, object]:
        return {
            "max_joint_speed_deg_s": _partial_limit_to_data(
                self.max_joint_speed_deg_s
            ),
            "max_joint_acceleration_deg_s2": _partial_limit_to_data(
                self.max_joint_acceleration_deg_s2
            ),
            "max_gripper_speed_units_s": self.max_gripper_speed_units_s,
            "max_gripper_acceleration_units_s2": (
                self.max_gripper_acceleration_units_s2
            ),
        }

    @classmethod
    def from_dict(
        cls,
        data: Mapping[str, object],
    ) -> "MotionLimitOverrides":
        return cls(
            max_joint_speed_deg_s=data.get(  # type: ignore[arg-type]
                "max_joint_speed_deg_s"
            ),
            max_joint_acceleration_deg_s2=data.get(  # type: ignore[arg-type]
                "max_joint_acceleration_deg_s2"
            ),
            max_gripper_speed_units_s=data.get(  # type: ignore[arg-type]
                "max_gripper_speed_units_s"
            ),
            max_gripper_acceleration_units_s2=data.get(  # type: ignore[arg-type]
                "max_gripper_acceleration_units_s2"
            ),
        )


@dataclass(frozen=True, slots=True)
class CartesianTarget:
    """A Cartesian waypoint in the URDF base frame."""

    position_m: tuple[float, float, float]
    name: str = ""
    orientation_rotvec_rad: tuple[float, float, float] | None = None
    gripper_position: float | None = None
    hold_s: float = 0.0
    limits: MotionLimitOverrides | None = None
    metadata: Mapping[str, object] = field(default_factory=dict)

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "position_m",
            _float_triplet(self.position_m, "position_m"),
        )
        if not isinstance(self.name, str):
            raise TypeError("name must be a string")
        if self.orientation_rotvec_rad is not None:
            object.__setattr__(
                self,
                "orientation_rotvec_rad",
                _float_triplet(
                    self.orientation_rotvec_rad,
                    "orientation_rotvec_rad",
                ),
            )
        if self.gripper_position is not None:
            gripper = _finite_float(
                self.gripper_position,
                "gripper_position",
            )
            if not 0.0 <= gripper <= 100.0:
                raise ValueError("gripper_position must be within [0, 100]")
            object.__setattr__(self, "gripper_position", gripper)
        object.__setattr__(
            self,
            "hold_s",
            _nonnegative_float(self.hold_s, "hold_s"),
        )
        if self.limits is not None and not isinstance(
            self.limits,
            MotionLimitOverrides,
        ):
            raise TypeError("limits must be MotionLimitOverrides or None")
        object.__setattr__(
            self,
            "metadata",
            _freeze_metadata(self.metadata),
        )

    def to_dict(self) -> dict[str, object]:
        return {
            "name": self.name,
            "position_m": list(self.position_m),
            "orientation_rotvec_rad": (
                None
                if self.orientation_rotvec_rad is None
                else list(self.orientation_rotvec_rad)
            ),
            "gripper_position": self.gripper_position,
            "hold_s": self.hold_s,
            "limits": None if self.limits is None else self.limits.to_dict(),
            "metadata": _thaw_json_value(self.metadata),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "CartesianTarget":
        limits_data = data.get("limits")
        return cls(
            position_m=data["position_m"],  # type: ignore[arg-type]
            name=data.get("name", ""),  # type: ignore[arg-type]
            orientation_rotvec_rad=data.get(
                "orientation_rotvec_rad"
            ),  # type: ignore[arg-type]
            gripper_position=data.get("gripper_position"),  # type: ignore[arg-type]
            hold_s=data.get("hold_s", 0.0),  # type: ignore[arg-type]
            limits=(
                None
                if limits_data is None
                else MotionLimitOverrides.from_dict(  # type: ignore[arg-type]
                    limits_data
                )
            ),
            metadata=data.get("metadata", {}),  # type: ignore[arg-type]
        )


@dataclass(frozen=True, slots=True)
class TrajectorySample:
    """One timestamped actuator sample with explicit arm and gripper units."""

    time_from_start_s: float
    joint_positions_deg: Mapping[str, float]
    joint_velocities_deg_s: Mapping[str, float]
    joint_accelerations_deg_s2: Mapping[str, float]
    gripper_position: float
    gripper_velocity_units_s: float = 0.0
    gripper_acceleration_units_s2: float = 0.0

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "time_from_start_s",
            _nonnegative_float(
                self.time_from_start_s,
                "time_from_start_s",
            ),
        )
        for field_name in (
            "joint_positions_deg",
            "joint_velocities_deg_s",
            "joint_accelerations_deg_s2",
        ):
            object.__setattr__(
                self,
                field_name,
                _numeric_mapping(
                    getattr(self, field_name),
                    ARM_JOINT_NAMES,
                    field_name,
                ),
            )
        gripper = _finite_float(self.gripper_position, "gripper_position")
        if not 0.0 <= gripper <= 100.0:
            raise ValueError("gripper_position must be within [0, 100]")
        object.__setattr__(self, "gripper_position", gripper)
        object.__setattr__(
            self,
            "gripper_velocity_units_s",
            _finite_float(
                self.gripper_velocity_units_s,
                "gripper_velocity_units_s",
            ),
        )
        object.__setattr__(
            self,
            "gripper_acceleration_units_s2",
            _finite_float(
                self.gripper_acceleration_units_s2,
                "gripper_acceleration_units_s2",
            ),
        )

    def to_lerobot_action(self) -> dict[str, float]:
        """Return the joint-position action accepted by ``send_action``."""

        action = {
            f"{name}.pos": self.joint_positions_deg[name]
            for name in ARM_JOINT_NAMES
        }
        action[f"{GRIPPER_NAME}.pos"] = self.gripper_position
        return action

    def to_dict(self) -> dict[str, object]:
        return {
            "time_from_start_s": self.time_from_start_s,
            "joint_positions_deg": dict(self.joint_positions_deg),
            "joint_velocities_deg_s": dict(self.joint_velocities_deg_s),
            "joint_accelerations_deg_s2": dict(
                self.joint_accelerations_deg_s2
            ),
            "gripper_position": self.gripper_position,
            "gripper_velocity_units_s": self.gripper_velocity_units_s,
            "gripper_acceleration_units_s2": (
                self.gripper_acceleration_units_s2
            ),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "TrajectorySample":
        return cls(
            time_from_start_s=data["time_from_start_s"],  # type: ignore[arg-type]
            joint_positions_deg=data["joint_positions_deg"],  # type: ignore[arg-type]
            joint_velocities_deg_s=data[
                "joint_velocities_deg_s"
            ],  # type: ignore[arg-type]
            joint_accelerations_deg_s2=data[
                "joint_accelerations_deg_s2"
            ],  # type: ignore[arg-type]
            gripper_position=data["gripper_position"],  # type: ignore[arg-type]
            gripper_velocity_units_s=data.get(
                "gripper_velocity_units_s", 0.0
            ),  # type: ignore[arg-type]
            gripper_acceleration_units_s2=data.get(
                "gripper_acceleration_units_s2", 0.0
            ),  # type: ignore[arg-type]
        )


@dataclass(frozen=True, slots=True)
class WaypointResult:
    """IK result for one Cartesian target and its trajectory arrival data."""

    target: CartesianTarget
    joint_positions_deg: Mapping[str, float]
    gripper_position: float
    achieved_position_m: tuple[float, float, float]
    position_error_m: float
    ik_iterations: int
    orientation_error_rad: float | None = None
    converged: bool = True
    arrival_sample_index: int | None = None
    arrival_time_from_start_s: float | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.target, CartesianTarget):
            raise TypeError("target must be a CartesianTarget")
        object.__setattr__(
            self,
            "joint_positions_deg",
            _numeric_mapping(
                self.joint_positions_deg,
                ARM_JOINT_NAMES,
                "joint_positions_deg",
            ),
        )
        gripper = _finite_float(self.gripper_position, "gripper_position")
        if not 0.0 <= gripper <= 100.0:
            raise ValueError("gripper_position must be within [0, 100]")
        object.__setattr__(self, "gripper_position", gripper)
        object.__setattr__(
            self,
            "achieved_position_m",
            _float_triplet(
                self.achieved_position_m,
                "achieved_position_m",
            ),
        )
        object.__setattr__(
            self,
            "position_error_m",
            _nonnegative_float(self.position_error_m, "position_error_m"),
        )
        if isinstance(self.ik_iterations, bool) or not isinstance(
            self.ik_iterations, int
        ):
            raise TypeError("ik_iterations must be an integer")
        if self.ik_iterations < 0:
            raise ValueError("ik_iterations cannot be negative")
        if self.orientation_error_rad is not None:
            object.__setattr__(
                self,
                "orientation_error_rad",
                _nonnegative_float(
                    self.orientation_error_rad,
                    "orientation_error_rad",
                ),
            )
        if not isinstance(self.converged, bool):
            raise TypeError("converged must be a bool")

        if (self.arrival_sample_index is None) != (
            self.arrival_time_from_start_s is None
        ):
            raise ValueError(
                "arrival_sample_index and arrival_time_from_start_s "
                "must both be set or both be None"
            )
        if self.arrival_sample_index is not None:
            if isinstance(self.arrival_sample_index, bool) or not isinstance(
                self.arrival_sample_index, int
            ):
                raise TypeError("arrival_sample_index must be an integer")
            if self.arrival_sample_index < 0:
                raise ValueError("arrival_sample_index cannot be negative")
            object.__setattr__(
                self,
                "arrival_time_from_start_s",
                _nonnegative_float(
                    self.arrival_time_from_start_s,
                    "arrival_time_from_start_s",
                ),
            )

    def to_dict(self) -> dict[str, object]:
        return {
            "target": self.target.to_dict(),
            "joint_positions_deg": dict(self.joint_positions_deg),
            "gripper_position": self.gripper_position,
            "achieved_position_m": list(self.achieved_position_m),
            "position_error_m": self.position_error_m,
            "ik_iterations": self.ik_iterations,
            "orientation_error_rad": self.orientation_error_rad,
            "converged": self.converged,
            "arrival_sample_index": self.arrival_sample_index,
            "arrival_time_from_start_s": self.arrival_time_from_start_s,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "WaypointResult":
        return cls(
            target=CartesianTarget.from_dict(data["target"]),  # type: ignore[arg-type]
            joint_positions_deg=data["joint_positions_deg"],  # type: ignore[arg-type]
            gripper_position=data["gripper_position"],  # type: ignore[arg-type]
            achieved_position_m=data["achieved_position_m"],  # type: ignore[arg-type]
            position_error_m=data["position_error_m"],  # type: ignore[arg-type]
            ik_iterations=data["ik_iterations"],  # type: ignore[arg-type]
            orientation_error_rad=data.get(
                "orientation_error_rad"
            ),  # type: ignore[arg-type]
            converged=data.get("converged", True),  # type: ignore[arg-type]
            arrival_sample_index=data.get(
                "arrival_sample_index"
            ),  # type: ignore[arg-type]
            arrival_time_from_start_s=data.get(
                "arrival_time_from_start_s"
            ),  # type: ignore[arg-type]
        )


@dataclass(frozen=True, slots=True)
class MotionPlan:
    """A complete, serializable sequence consumable by either driver."""

    samples: tuple[TrajectorySample, ...]
    waypoints: tuple[WaypointResult, ...]
    control_rate_hz: float
    metadata: Mapping[str, object] = field(default_factory=dict)
    schema_version: int = 1

    def __post_init__(self) -> None:
        samples = tuple(self.samples)
        waypoints = tuple(self.waypoints)
        if not samples:
            raise ValueError("samples cannot be empty")
        if not all(isinstance(item, TrajectorySample) for item in samples):
            raise TypeError("samples must contain only TrajectorySample objects")
        if not all(isinstance(item, WaypointResult) for item in waypoints):
            raise TypeError("waypoints must contain only WaypointResult objects")
        object.__setattr__(self, "samples", samples)
        object.__setattr__(self, "waypoints", waypoints)
        object.__setattr__(
            self,
            "control_rate_hz",
            _positive_float(self.control_rate_hz, "control_rate_hz"),
        )
        if isinstance(self.schema_version, bool) or not isinstance(
            self.schema_version, int
        ):
            raise TypeError("schema_version must be an integer")
        if self.schema_version != 1:
            raise ValueError("Only MotionPlan schema_version=1 is supported")
        object.__setattr__(
            self,
            "metadata",
            _freeze_metadata(self.metadata),
        )

        if not math.isclose(
            samples[0].time_from_start_s,
            0.0,
            rel_tol=0.0,
            abs_tol=1e-12,
        ):
            raise ValueError("the first sample must be at time 0")
        for previous, current in zip(samples, samples[1:]):
            if current.time_from_start_s <= previous.time_from_start_s:
                raise ValueError("sample timestamps must be strictly increasing")

        for waypoint in waypoints:
            if waypoint.arrival_sample_index is None:
                raise ValueError(
                    "planned waypoints must include arrival sample data"
                )
            if waypoint.arrival_sample_index >= len(samples):
                raise ValueError("waypoint arrival_sample_index is out of range")
            arrival = samples[waypoint.arrival_sample_index]
            if not math.isclose(
                arrival.time_from_start_s,
                waypoint.arrival_time_from_start_s,
                rel_tol=0.0,
                abs_tol=1e-9,
            ):
                raise ValueError(
                    "waypoint arrival time does not match its sample"
                )
            for name in ARM_JOINT_NAMES:
                if not math.isclose(
                    arrival.joint_positions_deg[name],
                    waypoint.joint_positions_deg[name],
                    rel_tol=0.0,
                    abs_tol=1e-9,
                ):
                    raise ValueError(
                        f"waypoint {waypoint.target.name!r} does not match "
                        f"its arrival sample for {name}"
                    )
            if not math.isclose(
                arrival.gripper_position,
                waypoint.gripper_position,
                rel_tol=0.0,
                abs_tol=1e-9,
            ):
                raise ValueError(
                    f"waypoint {waypoint.target.name!r} gripper does not "
                    "match its arrival sample"
                )

    @property
    def duration_s(self) -> float:
        return self.samples[-1].time_from_start_s

    @property
    def final_sample(self) -> TrajectorySample:
        return self.samples[-1]

    @property
    def final_position_error_m(self) -> float | None:
        if not self.waypoints:
            return None
        return self.waypoints[-1].position_error_m

    def to_lerobot_actions(self) -> tuple[dict[str, float], ...]:
        return tuple(sample.to_lerobot_action() for sample in self.samples)

    def to_dict(self) -> dict[str, object]:
        return {
            "schema_version": self.schema_version,
            "arm_joint_names": list(ARM_JOINT_NAMES),
            "gripper_name": GRIPPER_NAME,
            "control_rate_hz": self.control_rate_hz,
            "samples": [sample.to_dict() for sample in self.samples],
            "waypoints": [waypoint.to_dict() for waypoint in self.waypoints],
            "metadata": _thaw_json_value(self.metadata),
        }

    def to_json(self, *, indent: int | None = 2) -> str:
        return json.dumps(
            self.to_dict(),
            indent=indent,
            sort_keys=True,
            allow_nan=False,
        )

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "MotionPlan":
        if tuple(data.get("arm_joint_names", ARM_JOINT_NAMES)) != ARM_JOINT_NAMES:
            raise ValueError("MotionPlan arm_joint_names do not match SO-101")
        if data.get("gripper_name", GRIPPER_NAME) != GRIPPER_NAME:
            raise ValueError("MotionPlan gripper_name does not match SO-101")
        return cls(
            samples=tuple(
                TrajectorySample.from_dict(item)
                for item in data["samples"]  # type: ignore[union-attr]
            ),
            waypoints=tuple(
                WaypointResult.from_dict(item)
                for item in data.get("waypoints", ())  # type: ignore[union-attr]
            ),
            control_rate_hz=data["control_rate_hz"],  # type: ignore[arg-type]
            metadata=data.get("metadata", {}),  # type: ignore[arg-type]
            schema_version=data.get("schema_version", 1),  # type: ignore[arg-type]
        )

    @classmethod
    def from_json(cls, payload: str) -> "MotionPlan":
        data = json.loads(payload)
        if not isinstance(data, dict):
            raise ValueError("MotionPlan JSON must contain an object")
        return cls.from_dict(data)


@dataclass(frozen=True, slots=True)
class ExecutionReport:
    """Backend-neutral summary returned by an arm or simulation driver."""

    backend: str
    completed: bool
    planned_sample_count: int
    samples_commanded: int
    planned_duration_s: float
    elapsed_s: float
    final_joint_positions_deg: Mapping[str, float] | None = None
    final_gripper_position: float | None = None
    message: str = ""
    metadata: Mapping[str, object] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not isinstance(self.backend, str) or not self.backend:
            raise ValueError("backend must be a non-empty string")
        if not isinstance(self.completed, bool):
            raise TypeError("completed must be a bool")
        for field_name in ("planned_sample_count", "samples_commanded"):
            value = getattr(self, field_name)
            if isinstance(value, bool) or not isinstance(value, int):
                raise TypeError(f"{field_name} must be an integer")
            if value < 0:
                raise ValueError(f"{field_name} cannot be negative")
        if self.samples_commanded > self.planned_sample_count:
            raise ValueError(
                "samples_commanded cannot exceed planned_sample_count"
            )
        object.__setattr__(
            self,
            "planned_duration_s",
            _nonnegative_float(
                self.planned_duration_s,
                "planned_duration_s",
            ),
        )
        object.__setattr__(
            self,
            "elapsed_s",
            _nonnegative_float(self.elapsed_s, "elapsed_s"),
        )
        if self.final_joint_positions_deg is not None:
            object.__setattr__(
                self,
                "final_joint_positions_deg",
                _numeric_mapping(
                    self.final_joint_positions_deg,
                    ARM_JOINT_NAMES,
                    "final_joint_positions_deg",
                ),
            )
        if self.final_gripper_position is not None:
            gripper = _finite_float(
                self.final_gripper_position,
                "final_gripper_position",
            )
            if not 0.0 <= gripper <= 100.0:
                raise ValueError(
                    "final_gripper_position must be within [0, 100]"
                )
            object.__setattr__(self, "final_gripper_position", gripper)
        if not isinstance(self.message, str):
            raise TypeError("message must be a string")
        object.__setattr__(
            self,
            "metadata",
            _freeze_metadata(self.metadata),
        )

    @property
    def success(self) -> bool:
        return self.completed

    def to_dict(self) -> dict[str, object]:
        return {
            "backend": self.backend,
            "completed": self.completed,
            "planned_sample_count": self.planned_sample_count,
            "samples_commanded": self.samples_commanded,
            "planned_duration_s": self.planned_duration_s,
            "elapsed_s": self.elapsed_s,
            "final_joint_positions_deg": (
                None
                if self.final_joint_positions_deg is None
                else dict(self.final_joint_positions_deg)
            ),
            "final_gripper_position": self.final_gripper_position,
            "message": self.message,
            "metadata": _thaw_json_value(self.metadata),
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, object]) -> "ExecutionReport":
        return cls(
            backend=data["backend"],  # type: ignore[arg-type]
            completed=data["completed"],  # type: ignore[arg-type]
            planned_sample_count=data["planned_sample_count"],  # type: ignore[arg-type]
            samples_commanded=data["samples_commanded"],  # type: ignore[arg-type]
            planned_duration_s=data["planned_duration_s"],  # type: ignore[arg-type]
            elapsed_s=data["elapsed_s"],  # type: ignore[arg-type]
            final_joint_positions_deg=data.get(
                "final_joint_positions_deg"
            ),  # type: ignore[arg-type]
            final_gripper_position=data.get(
                "final_gripper_position"
            ),  # type: ignore[arg-type]
            message=data.get("message", ""),  # type: ignore[arg-type]
            metadata=data.get("metadata", {}),  # type: ignore[arg-type]
        )
