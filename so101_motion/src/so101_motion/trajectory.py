"""Smooth, synchronized joint-space trajectory generation.

Every moving segment uses the quintic minimum-jerk position profile

``s(u) = 10u^3 - 15u^4 + 6u^5``, for ``u`` in ``[0, 1]``.

Its maximum normalized speed is ``15/8`` and its maximum normalized
acceleration is ``10/sqrt(3)``.  Segment duration is chosen from those exact
continuous-time maxima and then rounded *up* to a whole control period.
Consequently the limits hold between samples as well as at the samples.
Velocity and acceleration are both zero at every waypoint.
"""

from __future__ import annotations

import math
from dataclasses import replace
from numbers import Real
from typing import Mapping, Sequence

from .models import (
    ARM_JOINT_NAMES,
    MotionLimits,
    MotionPlan,
    TrajectorySample,
    WaypointResult,
)


MINIMUM_JERK_MAX_NORMALIZED_SPEED = 15.0 / 8.0
MINIMUM_JERK_MAX_NORMALIZED_ACCELERATION = 10.0 / math.sqrt(3.0)


def _pose(
    values: Mapping[str, float],
    field_name: str,
) -> dict[str, float]:
    expected = set(ARM_JOINT_NAMES)
    received = set(values)
    missing = sorted(expected - received)
    extra = sorted(received - expected)
    if missing or extra:
        details = []
        if missing:
            details.append(f"missing {missing}")
        if extra:
            details.append(f"unexpected {extra}")
        raise ValueError(
            f"{field_name} has invalid joint names: {', '.join(details)}"
        )
    result: dict[str, float] = {}
    for name in ARM_JOINT_NAMES:
        value = values[name]
        if isinstance(value, bool) or not isinstance(value, Real):
            raise TypeError(f"{field_name}.{name} must be a real number")
        result[name] = float(value)
        if not math.isfinite(result[name]):
            raise ValueError(f"{field_name}.{name} must be finite")
    return result


def _gripper(value: float, field_name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise TypeError(f"{field_name} must be a real number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{field_name} must be finite")
    if not 0.0 <= result <= 100.0:
        raise ValueError(f"{field_name} must be within [0, 100]")
    return result


def minimum_jerk_segment_duration_s(
    start_joint_positions_deg: Mapping[str, float],
    end_joint_positions_deg: Mapping[str, float],
    start_gripper_position: float,
    end_gripper_position: float,
    limits: MotionLimits,
) -> float:
    """Return the exact minimum duration required by all actuator limits."""

    if not isinstance(limits, MotionLimits):
        raise TypeError("limits must be a MotionLimits")
    start = _pose(start_joint_positions_deg, "start_joint_positions_deg")
    end = _pose(end_joint_positions_deg, "end_joint_positions_deg")
    start_gripper = _gripper(
        start_gripper_position,
        "start_gripper_position",
    )
    end_gripper = _gripper(end_gripper_position, "end_gripper_position")

    required_duration_s = 0.0
    for name in ARM_JOINT_NAMES:
        displacement_deg = abs(end[name] - start[name])
        speed_duration_s = (
            MINIMUM_JERK_MAX_NORMALIZED_SPEED
            * displacement_deg
            / limits.joint_speed_deg_s(name)
        )
        acceleration_duration_s = math.sqrt(
            MINIMUM_JERK_MAX_NORMALIZED_ACCELERATION
            * displacement_deg
            / limits.joint_acceleration_deg_s2(name)
        )
        required_duration_s = max(
            required_duration_s,
            speed_duration_s,
            acceleration_duration_s,
        )

    gripper_displacement = abs(end_gripper - start_gripper)
    required_duration_s = max(
        required_duration_s,
        MINIMUM_JERK_MAX_NORMALIZED_SPEED
        * gripper_displacement
        / limits.max_gripper_speed_units_s,
        math.sqrt(
            MINIMUM_JERK_MAX_NORMALIZED_ACCELERATION
            * gripper_displacement
            / limits.max_gripper_acceleration_units_s2
        ),
    )
    return required_duration_s


def _minimum_jerk_state(
    normalized_time: float,
    duration_s: float,
) -> tuple[float, float, float]:
    if normalized_time >= 1.0:
        return 1.0, 0.0, 0.0
    if normalized_time <= 0.0:
        return 0.0, 0.0, 0.0

    u = normalized_time
    u2 = u * u
    u3 = u2 * u
    position_fraction = 10.0 * u3 - 15.0 * u3 * u + 6.0 * u3 * u2
    velocity_fraction_s = (
        30.0 * u2 - 60.0 * u3 + 30.0 * u3 * u
    ) / duration_s
    acceleration_fraction_s2 = (
        60.0 * u - 180.0 * u2 + 120.0 * u3
    ) / (duration_s * duration_s)
    return (
        position_fraction,
        velocity_fraction_s,
        acceleration_fraction_s2,
    )


def generate_joint_trajectory(
    start_joint_positions_deg: Mapping[str, float],
    start_gripper_position: float,
    waypoints: Sequence[WaypointResult],
    limits: MotionLimits,
    *,
    metadata: Mapping[str, object] | None = None,
) -> MotionPlan:
    """Time-parameterize solved waypoints into an actuator-ready plan.

    ``WaypointResult.target.limits`` contains partial overrides merged onto the
    plan limits for the segment ending at that target. The sample clock remains
    plan-wide.
    """

    if not isinstance(limits, MotionLimits):
        raise TypeError("limits must be a MotionLimits")
    start = _pose(
        start_joint_positions_deg,
        "start_joint_positions_deg",
    )
    start_gripper = _gripper(
        start_gripper_position,
        "start_gripper_position",
    )
    waypoint_items = tuple(waypoints)
    if not all(isinstance(item, WaypointResult) for item in waypoint_items):
        raise TypeError("waypoints must contain only WaypointResult objects")

    zeros = {name: 0.0 for name in ARM_JOINT_NAMES}
    samples: list[TrajectorySample] = [
        TrajectorySample(
            time_from_start_s=0.0,
            joint_positions_deg=start,
            joint_velocities_deg_s=zeros,
            joint_accelerations_deg_s2=zeros,
            gripper_position=start_gripper,
        )
    ]
    planned_waypoints: list[WaypointResult] = []
    current_joint_positions = start
    current_gripper_position = start_gripper

    for waypoint in waypoint_items:
        if not waypoint.converged:
            target_label = waypoint.target.name or waypoint.target.position_m
            raise ValueError(
                f"Cannot generate a trajectory through unconverged "
                f"waypoint {target_label!r}"
            )

        segment_limits = (
            waypoint.target.limits.apply_to(limits)
            if waypoint.target.limits is not None
            else limits
        )

        target_joint_positions = _pose(
            waypoint.joint_positions_deg,
            "waypoint.joint_positions_deg",
        )
        target_gripper_position = _gripper(
            waypoint.gripper_position,
            "waypoint.gripper_position",
        )
        minimum_duration_s = minimum_jerk_segment_duration_s(
            current_joint_positions,
            target_joint_positions,
            current_gripper_position,
            target_gripper_position,
            segment_limits,
        )

        if minimum_duration_s > 0.0:
            segment_steps = max(
                1,
                math.ceil(
                    minimum_duration_s * limits.control_rate_hz
                ),
            )
            segment_duration_s = (
                segment_steps / limits.control_rate_hz
            )
            joint_displacements = {
                name: (
                    target_joint_positions[name]
                    - current_joint_positions[name]
                )
                for name in ARM_JOINT_NAMES
            }
            gripper_displacement = (
                target_gripper_position - current_gripper_position
            )

            for step in range(1, segment_steps + 1):
                (
                    position_fraction,
                    velocity_fraction_s,
                    acceleration_fraction_s2,
                ) = _minimum_jerk_state(
                    step / segment_steps,
                    segment_duration_s,
                )
                sample_index = len(samples)
                samples.append(
                    TrajectorySample(
                        time_from_start_s=(
                            sample_index / limits.control_rate_hz
                        ),
                        joint_positions_deg={
                            name: (
                                current_joint_positions[name]
                                + joint_displacements[name]
                                * position_fraction
                            )
                            for name in ARM_JOINT_NAMES
                        },
                        joint_velocities_deg_s={
                            name: (
                                joint_displacements[name]
                                * velocity_fraction_s
                            )
                            for name in ARM_JOINT_NAMES
                        },
                        joint_accelerations_deg_s2={
                            name: (
                                joint_displacements[name]
                                * acceleration_fraction_s2
                            )
                            for name in ARM_JOINT_NAMES
                        },
                        gripper_position=(
                            current_gripper_position
                            + gripper_displacement * position_fraction
                        ),
                        gripper_velocity_units_s=(
                            gripper_displacement * velocity_fraction_s
                        ),
                        gripper_acceleration_units_s2=(
                            gripper_displacement
                            * acceleration_fraction_s2
                        ),
                    )
                )

        arrival_sample_index = len(samples) - 1
        arrival_time_s = samples[arrival_sample_index].time_from_start_s
        planned_waypoint = replace(
            waypoint,
            arrival_sample_index=arrival_sample_index,
            arrival_time_from_start_s=arrival_time_s,
        )
        planned_waypoints.append(planned_waypoint)

        hold_steps = math.ceil(
            waypoint.target.hold_s * limits.control_rate_hz
        )
        for _ in range(hold_steps):
            sample_index = len(samples)
            samples.append(
                TrajectorySample(
                    time_from_start_s=(
                        sample_index / limits.control_rate_hz
                    ),
                    joint_positions_deg=target_joint_positions,
                    joint_velocities_deg_s=zeros,
                    joint_accelerations_deg_s2=zeros,
                    gripper_position=target_gripper_position,
                )
            )

        current_joint_positions = target_joint_positions
        current_gripper_position = target_gripper_position

    plan_metadata = dict(metadata or {})
    plan_metadata.update(
        {
            "trajectory_profile": "quintic_minimum_jerk",
            "continuous_time_limits": True,
            "smooth_stop_at_each_waypoint": True,
            "minimum_jerk_max_normalized_speed": (
                MINIMUM_JERK_MAX_NORMALIZED_SPEED
            ),
            "minimum_jerk_max_normalized_acceleration": (
                MINIMUM_JERK_MAX_NORMALIZED_ACCELERATION
            ),
        }
    )
    return MotionPlan(
        samples=tuple(samples),
        waypoints=tuple(planned_waypoints),
        control_rate_hz=limits.control_rate_hz,
        metadata=plan_metadata,
    )
