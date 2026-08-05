"""Finite, deterministic trajectory generation from recorded critical points."""

from __future__ import annotations

import hashlib
import itertools
import json
import math
import time
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from types import MappingProxyType
from typing import Mapping, Sequence

import numpy as np

from ..models import (
    ALL_JOINT_NAMES,
    ARM_JOINT_NAMES,
    CartesianTarget,
    MotionLimits,
    MotionPlan,
    TrajectorySample,
    WaypointResult,
)
from ..trajectory import generate_joint_trajectory, minimum_jerk_segment_duration_s
from .artifacts import canonical_json
from .recording import CriticalPoint, KeyframeSession


@dataclass(frozen=True, slots=True)
class GenerationGrid:
    interpolation: tuple[str, ...] = ("stop_quintic", "c2_pass_through_quintic")
    time_scales: tuple[float, ...] = (1.25, 1.0, 0.8)
    dwell_s: tuple[float, ...] = (0.0, 0.25)
    max_grid_cells: int = 32
    max_accepted_candidates: int = 32
    max_runtime_s: float = 20.0
    max_serialized_bytes: int = 50_000_000
    exhaustive: bool = True

    def __post_init__(self) -> None:
        allowed = {"stop_quintic", "c2_pass_through_quintic"}
        if not self.interpolation or set(self.interpolation) - allowed:
            raise ValueError(f"interpolation must be chosen from {sorted(allowed)}")
        if not self.time_scales or any(not math.isfinite(value) or value <= 0 for value in self.time_scales):
            raise ValueError("time_scales must be positive and finite")
        if not self.dwell_s or any(not math.isfinite(value) or value < 0 for value in self.dwell_s):
            raise ValueError("dwell_s must be finite and non-negative")
        for name in ("max_grid_cells", "max_accepted_candidates", "max_serialized_bytes"):
            if getattr(self, name) < 1:
                raise ValueError(f"{name} must be positive")
        if not math.isfinite(self.max_runtime_s) or self.max_runtime_s <= 0:
            raise ValueError("max_runtime_s must be positive and finite")

    def to_dict(self) -> dict[str, object]:
        return asdict(self)


@dataclass(frozen=True, slots=True)
class TrajectoryCandidate:
    candidate_id: str
    parameters: Mapping[str, object]
    state: str
    plan: MotionPlan | None = None
    reason: str = ""
    duplicate_of: str | None = None

    def __post_init__(self) -> None:
        if self.state not in {"accepted", "rejected", "duplicate"}:
            raise ValueError("invalid candidate state")
        object.__setattr__(self, "parameters", MappingProxyType(dict(self.parameters)))

    def to_dict(self) -> dict[str, object]:
        return {
            "candidate_id": self.candidate_id,
            "parameters": dict(self.parameters),
            "state": self.state,
            "plan": None if self.plan is None else self.plan.to_dict(),
            "reason": self.reason,
            "duplicate_of": self.duplicate_of,
        }


@dataclass(frozen=True, slots=True)
class TrajectoryBundle:
    source_session_sha256: str
    seed: int
    grid: GenerationGrid
    candidates: tuple[TrajectoryCandidate, ...]
    counters: Mapping[str, int]
    artifact_hashes: Mapping[str, str]
    status: str
    schema_version: int = 1

    def __post_init__(self) -> None:
        if self.status not in {"COMPLETE", "TRUNCATED"}:
            raise ValueError("bundle status must be COMPLETE or TRUNCATED")
        object.__setattr__(self, "counters", MappingProxyType(dict(self.counters)))
        object.__setattr__(self, "artifact_hashes", MappingProxyType(dict(self.artifact_hashes)))

    def to_dict(self) -> dict[str, object]:
        return {
            "schema_version": self.schema_version,
            "source_session_sha256": self.source_session_sha256,
            "seed": self.seed,
            "grid": self.grid.to_dict(),
            "candidates": [item.to_dict() for item in self.candidates],
            "counters": dict(self.counters),
            "artifact_hashes": dict(self.artifact_hashes),
            "status": self.status,
        }

    @property
    def bundle_sha256(self) -> str:
        return hashlib.sha256(canonical_json(self.to_dict()).encode("utf-8")).hexdigest()

    def save(self, path: str | Path) -> Path:
        destination = Path(path).expanduser().resolve()
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(json.dumps(self.to_dict(), indent=2, allow_nan=False) + "\n", encoding="utf-8")
        return destination


def _waypoint(point: CriticalPoint, name: str) -> WaypointResult:
    arm = {joint: float(point.commanded_joints[joint]) for joint in ARM_JOINT_NAMES}
    return WaypointResult(
        target=CartesianTarget(
            position_m=point.accepted_tcp_position_m,
            gripper_position=float(point.commanded_joints["gripper"]),
            name=name,
        ),
        joint_positions_deg=arm,
        gripper_position=float(point.commanded_joints["gripper"]),
        achieved_position_m=point.measured_tcp_position_m,
        position_error_m=float(
            np.linalg.norm(
                np.asarray(point.measured_tcp_position_m)
                - np.asarray(point.accepted_tcp_position_m)
            )
        ),
        ik_iterations=0,
        converged=True,
    )


def _scaled_limits(limits: MotionLimits, time_scale: float) -> MotionLimits:
    # A lower time scale means faster.  Generate against correspondingly higher
    # requested limits, then validate against these exact declared limits.
    factor = 1.0 / time_scale
    return MotionLimits(
        control_rate_hz=limits.control_rate_hz,
        max_joint_speed_deg_s={
            name: limits.joint_speed_deg_s(name) * factor for name in ARM_JOINT_NAMES
        },
        max_joint_acceleration_deg_s2={
            name: limits.joint_acceleration_deg_s2(name) * factor * factor
            for name in ARM_JOINT_NAMES
        },
        max_gripper_speed_units_s=limits.max_gripper_speed_units_s * factor,
        max_gripper_acceleration_units_s2=limits.max_gripper_acceleration_units_s2 * factor * factor,
    )


def _quintic_coefficients(
    p0: float,
    v0: float,
    a0: float,
    p1: float,
    v1: float,
    a1: float,
    duration: float,
) -> np.ndarray:
    coefficients = np.zeros(6, dtype=float)
    coefficients[:3] = (p0, v0, a0 / 2.0)
    t = duration
    matrix = np.array(
        [[t**3, t**4, t**5], [3*t**2, 4*t**3, 5*t**4], [6*t, 12*t**2, 20*t**3]],
        dtype=float,
    )
    rhs = np.array(
        [
            p1 - (p0 + v0 * t + 0.5 * a0 * t * t),
            v1 - (v0 + a0 * t),
            a1 - a0,
        ]
    )
    coefficients[3:] = np.linalg.solve(matrix, rhs)
    return coefficients


def _evaluate(coefficients: np.ndarray, t: float) -> tuple[float, float, float]:
    position = sum(coefficients[index] * t**index for index in range(6))
    velocity = sum(index * coefficients[index] * t ** (index - 1) for index in range(1, 6))
    acceleration = sum(
        index * (index - 1) * coefficients[index] * t ** (index - 2)
        for index in range(2, 6)
    )
    return float(position), float(velocity), float(acceleration)


def _real_roots_in(coefficients_ascending: Sequence[float], duration: float) -> list[float]:
    polynomial = np.asarray(tuple(reversed(coefficients_ascending)), dtype=float)
    polynomial = np.trim_zeros(polynomial, "f")
    if len(polynomial) <= 1:
        return []
    roots = np.roots(polynomial)
    return sorted(
        float(root.real)
        for root in roots
        if abs(root.imag) < 1e-9 and 0.0 < root.real < duration
    )


def _continuous_extrema(coefficients: np.ndarray, duration: float) -> tuple[float, float]:
    velocity_coefficients = [index * coefficients[index] for index in range(1, 6)]
    acceleration_coefficients = [index * velocity_coefficients[index] for index in range(1, 5)]
    jerk_coefficients = [index * acceleration_coefficients[index] for index in range(1, 4)]
    velocity_times = [0.0, duration, *_real_roots_in(acceleration_coefficients, duration)]
    acceleration_times = [0.0, duration, *_real_roots_in(jerk_coefficients, duration)]
    maximum_velocity = max(abs(_evaluate(coefficients, value)[1]) for value in velocity_times)
    maximum_acceleration = max(abs(_evaluate(coefficients, value)[2]) for value in acceleration_times)
    return maximum_velocity, maximum_acceleration


def generate_c2_pass_through_plan(
    points: Sequence[CriticalPoint],
    limits: MotionLimits,
    *,
    metadata: Mapping[str, object] | None = None,
) -> MotionPlan:
    """Generate C2 quintic Hermite segments with analytic extrema checks."""

    if len(points) < 2:
        raise ValueError("at least two critical points are required")
    poses = [
        np.asarray([float(point.commanded_joints[name]) for name in ALL_JOINT_NAMES])
        for point in points
    ]
    tick = 1.0 / limits.control_rate_hz
    durations: list[float] = []
    for start, end in zip(poses, poses[1:]):
        required = minimum_jerk_segment_duration_s(
            dict(zip(ARM_JOINT_NAMES, start[:5], strict=True)),
            dict(zip(ARM_JOINT_NAMES, end[:5], strict=True)),
            float(start[5]),
            float(end[5]),
            limits,
        )
        durations.append(max(tick, math.ceil(required / tick) * tick))

    coefficients_by_segment: list[list[np.ndarray]] = []
    for _ in range(32):
        velocities = [np.zeros(6) for _ in poses]
        for index in range(1, len(poses) - 1):
            velocities[index] = (poses[index + 1] - poses[index - 1]) / (
                durations[index - 1] + durations[index]
            )
        accelerations = [np.zeros(6) for _ in poses]
        coefficients_by_segment = []
        valid = True
        for index, duration in enumerate(durations):
            segment = [
                _quintic_coefficients(
                    poses[index][axis], velocities[index][axis], accelerations[index][axis],
                    poses[index + 1][axis], velocities[index + 1][axis], accelerations[index + 1][axis],
                    duration,
                )
                for axis in range(6)
            ]
            coefficients_by_segment.append(segment)
            for axis, coefficients in enumerate(segment):
                maximum_velocity, maximum_acceleration = _continuous_extrema(coefficients, duration)
                if axis < 5:
                    name = ARM_JOINT_NAMES[axis]
                    valid &= maximum_velocity <= limits.joint_speed_deg_s(name) + 1e-8
                    valid &= maximum_acceleration <= limits.joint_acceleration_deg_s2(name) + 1e-8
                else:
                    valid &= maximum_velocity <= limits.max_gripper_speed_units_s + 1e-8
                    valid &= maximum_acceleration <= limits.max_gripper_acceleration_units_s2 + 1e-8
        if valid:
            break
        durations = [math.ceil(duration * 1.15 / tick) * tick for duration in durations]
    else:
        raise ValueError("C2 quintic trajectory could not satisfy actuator limits")

    samples: list[TrajectorySample] = []
    planned_waypoints: list[WaypointResult] = []
    global_tick = 0
    for segment_index, (duration, segment) in enumerate(zip(durations, coefficients_by_segment, strict=True)):
        steps = round(duration * limits.control_rate_hz)
        start_step = 0 if segment_index == 0 else 1
        for local_step in range(start_step, steps + 1):
            t = min(duration, local_step / limits.control_rate_hz)
            state = [_evaluate(coefficients, t) for coefficients in segment]
            samples.append(
                TrajectorySample(
                    time_from_start_s=global_tick / limits.control_rate_hz,
                    joint_positions_deg={name: state[index][0] for index, name in enumerate(ARM_JOINT_NAMES)},
                    joint_velocities_deg_s={name: state[index][1] for index, name in enumerate(ARM_JOINT_NAMES)},
                    joint_accelerations_deg_s2={name: state[index][2] for index, name in enumerate(ARM_JOINT_NAMES)},
                    gripper_position=max(0.0, min(100.0, state[5][0])),
                    gripper_velocity_units_s=state[5][1],
                    gripper_acceleration_units_s2=state[5][2],
                )
            )
            global_tick += 1
        arrival_index = len(samples) - 1
        point = points[segment_index + 1]
        planned_waypoints.append(
            replace(
                _waypoint(point, f"critical_{segment_index + 1}"),
                arrival_sample_index=arrival_index,
                arrival_time_from_start_s=samples[arrival_index].time_from_start_s,
            )
        )
    return MotionPlan(
        samples=tuple(samples),
        waypoints=tuple(planned_waypoints),
        control_rate_hz=limits.control_rate_hz,
        metadata={"interpolation": "c2_pass_through_quintic", **dict(metadata or {})},
    )


def _plan_hash(plan: MotionPlan, quantum: float = 1e-5) -> str:
    quantized = [
        [
            *(round(sample.joint_positions_deg[name] / quantum) for name in ARM_JOINT_NAMES),
            round(sample.gripper_position / quantum),
        ]
        for sample in plan.samples
    ]
    return hashlib.sha256(canonical_json({"q": quantized}).encode("utf-8")).hexdigest()


class TrajectoryGenerator:
    def __init__(self, limits: MotionLimits) -> None:
        self.limits = limits

    def generate(
        self,
        keyframes: KeyframeSession,
        grid: GenerationGrid | None = None,
        *,
        seed: int = 0,
    ) -> TrajectoryBundle:
        grid = grid or GenerationGrid()
        points = tuple(point for point in keyframes.critical_points if not point.forced)
        if len(points) < 2:
            raise ValueError("generation requires at least two reviewed critical points")
        cells = list(itertools.product(grid.interpolation, grid.time_scales, grid.dwell_s))
        truncated = len(cells) > grid.max_grid_cells
        cells = cells[: grid.max_grid_cells]
        candidates: list[TrajectoryCandidate] = []
        hashes: dict[str, str] = {}
        serialized_bytes = 0
        started = time.monotonic()
        accepted = 0
        for index, (interpolation, time_scale, dwell_s) in enumerate(cells):
            if time.monotonic() - started > grid.max_runtime_s or accepted >= grid.max_accepted_candidates:
                truncated = True
                break
            parameters = {
                "interpolation": interpolation,
                "time_scale": time_scale,
                "dwell_s": dwell_s,
                "seed": seed,
            }
            candidate_id = f"candidate_{index:04d}"
            try:
                limits = _scaled_limits(self.limits, time_scale)
                if interpolation == "stop_quintic":
                    waypoints = []
                    for item, point in enumerate(points[1:]):
                        waypoint = _waypoint(point, f"critical_{item + 1}")
                        waypoint = replace(
                            waypoint,
                            target=replace(waypoint.target, hold_s=dwell_s),
                        )
                        waypoints.append(waypoint)
                    plan = generate_joint_trajectory(
                        {name: float(points[0].commanded_joints[name]) for name in ARM_JOINT_NAMES},
                        float(points[0].commanded_joints["gripper"]),
                        waypoints,
                        limits,
                        metadata=parameters,
                    )
                else:
                    if dwell_s > 0:
                        raise ValueError("pass-through candidates cannot dwell at transit knots")
                    plan = generate_c2_pass_through_plan(points, limits, metadata=parameters)
                digest = _plan_hash(plan)
                if digest in hashes:
                    candidates.append(
                        TrajectoryCandidate(candidate_id, parameters, "duplicate", duplicate_of=hashes[digest])
                    )
                    continue
                hashes[digest] = candidate_id
                size = len(plan.to_json(indent=None).encode("utf-8"))
                if serialized_bytes + size > grid.max_serialized_bytes:
                    truncated = True
                    break
                serialized_bytes += size
                candidates.append(TrajectoryCandidate(candidate_id, parameters, "accepted", plan=plan))
                accepted += 1
            except Exception as exc:
                candidates.append(
                    TrajectoryCandidate(candidate_id, parameters, "rejected", reason=f"{type(exc).__name__}: {exc}")
                )
        if truncated and grid.exhaustive:
            # Preserve the evidence but make incompleteness unambiguous.
            status = "TRUNCATED"
        else:
            status = "COMPLETE"
        return TrajectoryBundle(
            source_session_sha256=keyframes.session_sha256,
            seed=seed,
            grid=grid,
            candidates=tuple(candidates),
            counters={
                "declared_grid_cells": len(list(itertools.product(grid.interpolation, grid.time_scales, grid.dwell_s))),
                "attempted": len(candidates),
                "accepted": sum(item.state == "accepted" for item in candidates),
                "rejected": sum(item.state == "rejected" for item in candidates),
                "duplicates": sum(item.state == "duplicate" for item in candidates),
                "serialized_bytes": serialized_bytes,
            },
            artifact_hashes=keyframes.artifact_hashes,
            status=status,
        )


class TrajectoryEvaluationLedger:
    """Append-only evaluation events keyed by immutable bundle/candidate hash."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path).expanduser().resolve()

    def append(
        self,
        bundle: TrajectoryBundle,
        candidate_id: str,
        *,
        backend: str,
        verdict: str,
        details: Mapping[str, object] | None = None,
    ) -> None:
        if candidate_id not in {item.candidate_id for item in bundle.candidates}:
            raise ValueError("candidate is not in the supplied bundle")
        event = {
            "schema_version": 1,
            "monotonic_ns": time.monotonic_ns(),
            "bundle_sha256": bundle.bundle_sha256,
            "candidate_id": candidate_id,
            "backend": backend,
            "verdict": verdict,
            "details": dict(details or {}),
        }
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with self.path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(event, sort_keys=True, allow_nan=False) + "\n")
