#!/usr/bin/env python3
"""Sweep the simulated SO-101 EE over coarse circles covering a sphere.

The path starts at the sphere's positive-X pole, draws latitude circles in
planes perpendicular to world X, connects them along one meridian, and ends at
the negative-X pole. This example is simulation-only and never opens a robot
serial port.
"""

from __future__ import annotations

import argparse
import json
import math
from dataclasses import replace
from pathlib import Path

import numpy as np

from so101_motion import (
    ARM_JOINT_NAMES,
    CartesianTarget,
    IKOptions,
    MotionLimits,
    MotionPlan,
    MuJoCoArmDriver,
    SO101MotionPlanner,
    TrajectorySample,
)


DEFAULT_RADIUS_MM = 30.0
DEFAULT_RING_COUNT = 5
DEFAULT_POINTS_PER_CIRCLE = 16
DEFAULT_CENTER_X_OFFSET_MM = -15.0
CONTROL_RATE_HZ = 30.0
TARGET_CARTESIAN_SPEED_M_S = 0.025
MAX_JOINT_SPEED_DEG_S = 25.0
MAX_JOINT_ACCELERATION_DEG_S2 = 50.0
MAX_VERIFIED_RADIUS_MM = 45.0
MAX_VERIFIED_CARTESIAN_SPEED_MM_S = 100.0
MAX_VERIFIED_JOINT_SPEED_DEG_S = 70.0
MAX_VERIFIED_JOINT_ACCELERATION_DEG_S2 = 250.0


def _positive_finite(value: float, name: str) -> float:
    result = float(value)
    if not math.isfinite(result) or result <= 0.0:
        raise ValueError(f"{name} must be finite and greater than zero")
    return result


def _sphere_targets(
    sphere_center_m: np.ndarray,
    *,
    radius_m: float,
    ring_count: int,
    points_per_circle: int,
) -> list[CartesianTarget]:
    """Return a continuous pole-to-pole sequence of closed latitude rings."""

    targets = [
        CartesianTarget(
            name="north_pole",
            position_m=tuple(
                sphere_center_m + np.array([radius_m, 0.0, 0.0])
            ),
            metadata={"surface": "pole", "hemisphere": "north"},
        )
    ]

    polar_angles = np.linspace(
        math.pi / (ring_count + 1),
        math.pi - math.pi / (ring_count + 1),
        ring_count,
    )
    for ring_index, polar_angle in enumerate(polar_angles, start=1):
        x = sphere_center_m[0] + radius_m * math.cos(polar_angle)
        circle_radius = radius_m * math.sin(polar_angle)
        direction = 1.0 if ring_index % 2 else -1.0

        # Including both 0 and 2*pi closes each coarse circle. The next ring
        # begins at the same azimuth, creating one continuous meridian link.
        for point_index in range(points_per_circle + 1):
            azimuth = (
                direction
                * 2.0
                * math.pi
                * point_index
                / points_per_circle
            )
            position = (
                x,
                sphere_center_m[1]
                + circle_radius * math.cos(azimuth),
                sphere_center_m[2]
                + circle_radius * math.sin(azimuth),
            )
            targets.append(
                CartesianTarget(
                    name=(
                        f"latitude_{ring_index:02d}_"
                        f"point_{point_index:02d}"
                    ),
                    position_m=position,
                    metadata={
                        "surface": "latitude_circle",
                        "ring_index": ring_index,
                        "point_index": point_index,
                    },
                )
            )

    targets.append(
        CartesianTarget(
            name="south_pole",
            position_m=tuple(
                sphere_center_m - np.array([radius_m, 0.0, 0.0])
            ),
            metadata={"surface": "pole", "hemisphere": "south"},
        )
    )
    return targets


def _polyline_length_m(points: list[np.ndarray]) -> float:
    return float(
        np.linalg.norm(
            np.diff(np.asarray(points), axis=0),
            axis=1,
        ).sum()
    )


def _sampled_fk_positions_m(
    planner: SO101MotionPlanner,
    plan: MotionPlan,
) -> list[np.ndarray]:
    positions = []
    for sample in plan.samples:
        joints_with_gripper = [
            sample.joint_positions_deg[name]
            for name in planner.joint_names
        ]
        joints_with_gripper.append(sample.gripper_position)
        positions.append(
            planner.forward(joints_with_gripper)[:3, 3]
        )
    return positions


def _hermite_samples(
    joint_knots_deg: np.ndarray,
    segment_steps: np.ndarray,
    *,
    gripper_position: float,
) -> tuple[list[TrajectorySample], list[int]]:
    """Sample a C1 cubic joint spline without stopping at every waypoint."""

    knot_times_s = np.concatenate(
        [
            np.zeros(1),
            np.cumsum(segment_steps) / CONTROL_RATE_HZ,
        ]
    )
    tangents_deg_s = np.zeros_like(joint_knots_deg)
    for index in range(1, len(joint_knots_deg) - 1):
        tangents_deg_s[index] = (
            joint_knots_deg[index + 1]
            - joint_knots_deg[index - 1]
        ) / (knot_times_s[index + 1] - knot_times_s[index - 1])

    samples: list[TrajectorySample] = []
    arrival_indices: list[int] = []
    sample_index = 0
    for segment_index, steps in enumerate(segment_steps):
        duration_s = float(steps) / CONTROL_RATE_HZ
        start = joint_knots_deg[segment_index]
        end = joint_knots_deg[segment_index + 1]
        start_velocity = tangents_deg_s[segment_index]
        end_velocity = tangents_deg_s[segment_index + 1]

        first_step = 0 if segment_index == 0 else 1
        for step in range(first_step, int(steps) + 1):
            u = step / float(steps)
            u2 = u * u
            u3 = u2 * u

            h00 = 2.0 * u3 - 3.0 * u2 + 1.0
            h10 = u3 - 2.0 * u2 + u
            h01 = -2.0 * u3 + 3.0 * u2
            h11 = u3 - u2
            position = (
                h00 * start
                + h10 * duration_s * start_velocity
                + h01 * end
                + h11 * duration_s * end_velocity
            )

            dh00 = 6.0 * u2 - 6.0 * u
            dh10 = 3.0 * u2 - 4.0 * u + 1.0
            dh01 = -6.0 * u2 + 6.0 * u
            dh11 = 3.0 * u2 - 2.0 * u
            velocity = (
                dh00 * start
                + dh10 * duration_s * start_velocity
                + dh01 * end
                + dh11 * duration_s * end_velocity
            ) / duration_s

            d2h00 = 12.0 * u - 6.0
            d2h10 = 6.0 * u - 4.0
            d2h01 = -12.0 * u + 6.0
            d2h11 = 6.0 * u - 2.0
            acceleration = (
                d2h00 * start
                + d2h10 * duration_s * start_velocity
                + d2h01 * end
                + d2h11 * duration_s * end_velocity
            ) / (duration_s * duration_s)

            joint_position = {
                name: float(position[joint_index])
                for joint_index, name in enumerate(ARM_JOINT_NAMES)
            }
            joint_velocity = {
                name: float(velocity[joint_index])
                for joint_index, name in enumerate(ARM_JOINT_NAMES)
            }
            joint_acceleration = {
                name: float(acceleration[joint_index])
                for joint_index, name in enumerate(ARM_JOINT_NAMES)
            }
            samples.append(
                TrajectorySample(
                    time_from_start_s=sample_index / CONTROL_RATE_HZ,
                    joint_positions_deg=joint_position,
                    joint_velocities_deg_s=joint_velocity,
                    joint_accelerations_deg_s2=joint_acceleration,
                    gripper_position=gripper_position,
                )
            )
            sample_index += 1

        arrival_indices.append(len(samples) - 1)

    return samples, arrival_indices


def _smooth_pass_through_plan(
    planner: SO101MotionPlanner,
    solved_plan: MotionPlan,
    *,
    start_joints_deg: np.ndarray,
    start_xyz_m: np.ndarray,
    target_positions_m: list[np.ndarray],
    start_gripper_position: float,
    target_cartesian_speed_m_s: float,
    max_joint_speed_deg_s: float,
    max_joint_acceleration_deg_s2: float,
    conservative_segment_acceleration_timing: bool = True,
) -> MotionPlan:
    """Replace stop-at-waypoint timing with a bounded C1 simulation spline."""

    joint_knots_deg = np.vstack(
        [
            start_joints_deg,
            *(
                np.array(
                    [
                        waypoint.joint_positions_deg[name]
                        for name in ARM_JOINT_NAMES
                    ]
                )
                for waypoint in solved_plan.waypoints
            ),
        ]
    )
    cartesian_knots_m = np.vstack(
        [start_xyz_m, *target_positions_m]
    )
    cartesian_lengths_m = np.linalg.norm(
        np.diff(cartesian_knots_m, axis=0),
        axis=1,
    )
    joint_displacements_deg = np.max(
        np.abs(np.diff(joint_knots_deg, axis=0)),
        axis=1,
    )
    duration_constraints = [
        cartesian_lengths_m / target_cartesian_speed_m_s,
        joint_displacements_deg / (0.70 * max_joint_speed_deg_s),
        np.full_like(cartesian_lengths_m, 2.0 / CONTROL_RATE_HZ),
    ]
    if conservative_segment_acceleration_timing:
        duration_constraints.append(
            np.sqrt(
                joint_displacements_deg
                / (0.35 * max_joint_acceleration_deg_s2)
            )
        )
    initial_duration_s = np.maximum.reduce(duration_constraints)
    segment_steps = np.maximum(
        2,
        np.ceil(initial_duration_s * CONTROL_RATE_HZ),
    ).astype(int)

    for _ in range(8):
        samples, arrival_indices = _hermite_samples(
            joint_knots_deg,
            segment_steps,
            gripper_position=start_gripper_position,
        )
        maximum_speed = max(
            abs(value)
            for sample in samples
            for value in sample.joint_velocities_deg_s.values()
        )
        maximum_acceleration = max(
            abs(value)
            for sample in samples
            for value in sample.joint_accelerations_deg_s2.values()
        )
        scale = max(
            1.0,
            maximum_speed / max_joint_speed_deg_s,
            math.sqrt(
                maximum_acceleration
                / max_joint_acceleration_deg_s2
            ),
        )
        if scale <= 1.000001:
            break
        segment_steps = np.ceil(
            segment_steps * scale * 1.02
        ).astype(int)
    else:
        raise RuntimeError(
            "Could not time-scale the smooth sphere trajectory within limits"
        )

    interior_rest_sample_count = sum(
        max(
            abs(value)
            for value in sample.joint_velocities_deg_s.values()
        )
        < 1e-9
        for sample in samples[1:-1]
    )

    limits = planner.joint_limits_deg
    for sample_index, sample in enumerate(samples):
        for name in ARM_JOINT_NAMES:
            lower, upper = limits[name]
            value = sample.joint_positions_deg[name]
            if not lower + 5.0 <= value <= upper - 5.0:
                raise RuntimeError(
                    "Smooth sphere trajectory left the five-degree model "
                    f"margin at sample {sample_index}: "
                    f"{name}={value:.3f} deg"
                )

    waypoints = tuple(
        replace(
            waypoint,
            arrival_sample_index=arrival_index,
            arrival_time_from_start_s=(
                arrival_index / CONTROL_RATE_HZ
            ),
        )
        for waypoint, arrival_index in zip(
            solved_plan.waypoints,
            arrival_indices,
            strict=True,
        )
    )
    return MotionPlan(
        samples=tuple(samples),
        waypoints=waypoints,
        control_rate_hz=CONTROL_RATE_HZ,
        metadata={
            **dict(solved_plan.metadata),
            "trajectory_profile": "cubic_hermite_pass_through",
            "conservative_segment_acceleration_timing": (
                conservative_segment_acceleration_timing
            ),
            "target_cartesian_speed_m_s": target_cartesian_speed_m_s,
            "sampled_joint_speed_limit_deg_s": max_joint_speed_deg_s,
            "sampled_joint_acceleration_limit_deg_s2": (
                max_joint_acceleration_deg_s2
            ),
            "maximum_sampled_joint_speed_deg_s": maximum_speed,
            "maximum_sampled_joint_acceleration_deg_s2": (
                maximum_acceleration
            ),
            "interior_rest_sample_count": interior_rest_sample_count,
        },
    )


def main(argv: list[str] | None = None) -> int:
    workspace = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--viewer",
        action="store_true",
        help="Open MuJoCo and keep the final pose visible until it is closed.",
    )
    parser.add_argument(
        "--realtime",
        action=argparse.BooleanOptionalAction,
        default=None,
        help=(
            "Pace physics in real time. It defaults on with --viewer and "
            "off for headless execution."
        ),
    )
    parser.add_argument(
        "--hold-seconds",
        type=float,
        default=None,
        help=(
            "Close the viewer this many seconds after completion. By default "
            "the viewer remains open until you close it."
        ),
    )
    parser.add_argument(
        "--radius-mm",
        type=float,
        default=DEFAULT_RADIUS_MM,
        help=(
            "Sphere radius in millimetres. The bounded demo accepts 5 "
            "through 45 mm. The 30 mm default and dedicated 45 mm fast "
            "profile are fully verified."
        ),
    )
    parser.add_argument(
        "--center-x-offset-mm",
        type=float,
        default=DEFAULT_CENTER_X_OFFSET_MM,
        help=(
            "Sphere-center X offset from the initial gripper pose in "
            "millimetres; accepted range is -15 through 15."
        ),
    )
    parser.add_argument(
        "--cartesian-speed-mm-s",
        type=float,
        default=TARGET_CARTESIAN_SPEED_M_S * 1000.0,
        help=(
            "Target Cartesian chord speed in mm/s; accepted range is 5 "
            "through 100."
        ),
    )
    parser.add_argument(
        "--max-joint-speed-deg-s",
        type=float,
        default=MAX_JOINT_SPEED_DEG_S,
        help="Sampled joint-speed limit in deg/s; accepted range is 5 to 70.",
    )
    parser.add_argument(
        "--max-joint-acceleration-deg-s2",
        type=float,
        default=MAX_JOINT_ACCELERATION_DEG_S2,
        help=(
            "Sampled joint-acceleration limit in deg/s^2; accepted range "
            "is 10 to 250."
        ),
    )
    parser.add_argument(
        "--rings",
        type=int,
        default=DEFAULT_RING_COUNT,
        help="Number of latitude circles; accepted range is 3 through 9.",
    )
    parser.add_argument(
        "--points-per-circle",
        type=int,
        default=DEFAULT_POINTS_PER_CIRCLE,
        help=(
            "Circle resolution; accepted range is 8 through 24. "
            "The closing point is added automatically."
        ),
    )
    args = parser.parse_args(argv)

    if args.hold_seconds is not None and not args.viewer:
        parser.error("--hold-seconds requires --viewer")
    if args.hold_seconds is not None:
        try:
            _positive_finite(args.hold_seconds, "--hold-seconds")
        except ValueError as exc:
            parser.error(str(exc))
    try:
        radius_mm = _positive_finite(args.radius_mm, "--radius-mm")
    except ValueError as exc:
        parser.error(str(exc))
    if not 5.0 <= radius_mm <= MAX_VERIFIED_RADIUS_MM:
        parser.error("--radius-mm must be within the verified [5, 45] range")
    if not math.isfinite(args.center_x_offset_mm):
        parser.error("--center-x-offset-mm must be finite")
    if not -15.0 <= args.center_x_offset_mm <= 15.0:
        parser.error("--center-x-offset-mm must be within [-15, 15]")
    try:
        cartesian_speed_mm_s = _positive_finite(
            args.cartesian_speed_mm_s,
            "--cartesian-speed-mm-s",
        )
        max_joint_speed_deg_s = _positive_finite(
            args.max_joint_speed_deg_s,
            "--max-joint-speed-deg-s",
        )
        max_joint_acceleration_deg_s2 = _positive_finite(
            args.max_joint_acceleration_deg_s2,
            "--max-joint-acceleration-deg-s2",
        )
    except ValueError as exc:
        parser.error(str(exc))
    if not 5.0 <= cartesian_speed_mm_s <= MAX_VERIFIED_CARTESIAN_SPEED_MM_S:
        parser.error("--cartesian-speed-mm-s must be within [5, 100]")
    if not 5.0 <= max_joint_speed_deg_s <= MAX_VERIFIED_JOINT_SPEED_DEG_S:
        parser.error("--max-joint-speed-deg-s must be within [5, 70]")
    if not (
        10.0
        <= max_joint_acceleration_deg_s2
        <= MAX_VERIFIED_JOINT_ACCELERATION_DEG_S2
    ):
        parser.error(
            "--max-joint-acceleration-deg-s2 must be within [10, 250]"
        )
    if not 3 <= args.rings <= 9:
        parser.error("--rings must be within [3, 9]")
    if not 8 <= args.points_per_circle <= 24:
        parser.error("--points-per-circle must be within [8, 24]")

    realtime = args.viewer if args.realtime is None else args.realtime
    radius_m = radius_mm / 1000.0

    planner = SO101MotionPlanner(
        workspace / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf"
    )
    start_joints = np.array([0.0, -50.0, 65.0, 0.0, 0.0])
    start_gripper = 3.36
    start_xyz = planner.forward(
        np.concatenate([start_joints, [start_gripper]])
    )[:3, 3]

    # The default places the center 15 mm behind the initial pose. The
    # dedicated 45 mm profile moves it 15 mm outward to preserve model margin
    # on the hemisphere nearest the base.
    sphere_center_m = start_xyz + np.array(
        [args.center_x_offset_mm / 1000.0, 0.0, 0.0]
    )
    targets = _sphere_targets(
        sphere_center_m,
        radius_m=radius_m,
        ring_count=args.rings,
        points_per_circle=args.points_per_circle,
    )

    target_positions = [
        np.asarray(target.position_m, dtype=float)
        for target in targets
    ]
    maximum_surface_error_m = max(
        abs(
            float(np.linalg.norm(position - sphere_center_m))
            - radius_m
        )
        for position in target_positions
    )
    if maximum_surface_error_m > 1e-12:
        raise RuntimeError(
            "Generated circle waypoint left the requested sphere surface: "
            f"{maximum_surface_error_m:.12f} m"
        )

    solved_plan = planner.plan_path(
        targets,
        start_joint_positions_deg=start_joints,
        start_gripper_position=start_gripper,
        limits=MotionLimits(
            control_rate_hz=CONTROL_RATE_HZ,
            max_joint_speed_deg_s=max_joint_speed_deg_s,
            max_joint_acceleration_deg_s2=max_joint_acceleration_deg_s2,
        ),
        ik_options=IKOptions(
            max_iterations=100,
            position_tolerance_m=0.0005,
            max_joint_travel_deg=90.0,
        ),
        metadata={
            "example": "sweep_sphere_circles_mujoco",
            "simulation_only": True,
            "sphere_center_m": tuple(float(v) for v in sphere_center_m),
            "sphere_center_x_offset_mm": args.center_x_offset_mm,
            "sphere_radius_m": radius_m,
            "latitude_ring_count": args.rings,
            "points_per_circle": args.points_per_circle,
        },
    )
    plan = _smooth_pass_through_plan(
        planner,
        solved_plan,
        start_joints_deg=start_joints,
        start_xyz_m=start_xyz,
        target_positions_m=target_positions,
        start_gripper_position=start_gripper,
        target_cartesian_speed_m_s=cartesian_speed_mm_s / 1000.0,
        max_joint_speed_deg_s=max_joint_speed_deg_s,
        max_joint_acceleration_deg_s2=max_joint_acceleration_deg_s2,
    )

    surface_polyline_length_m = _polyline_length_m(
        target_positions
    )
    all_sampled_fk_positions_m = _sampled_fk_positions_m(planner, plan)
    north_pole_arrival_index = (
        plan.waypoints[0].arrival_sample_index
    )
    if north_pole_arrival_index is None:
        raise RuntimeError(
            "The north-pole waypoint has no trajectory arrival index"
        )
    surface_sampled_fk_positions_m = all_sampled_fk_positions_m[
        north_pole_arrival_index:
    ]
    sampled_fk_length_m = _polyline_length_m(
        surface_sampled_fk_positions_m
    )
    total_sampled_fk_length_m = _polyline_length_m(
        all_sampled_fk_positions_m
    )
    maximum_sampled_radial_deviation_mm = (
        max(
            abs(
                float(
                    np.linalg.norm(position - sphere_center_m)
                )
                - radius_m
            )
            for position in surface_sampled_fk_positions_m
        )
        * 1000.0
    )
    maximum_ik_error_mm = (
        max(waypoint.position_error_m for waypoint in plan.waypoints)
        * 1000.0
    )

    print(
        f"Sphere: radius={radius_mm:.1f} mm, "
        f"diameter={2.0 * radius_mm:.1f} mm, "
        f"rings={args.rings}, "
        f"segments/circle={args.points_per_circle}, "
        f"target speed={cartesian_speed_mm_s:.1f} mm/s"
    )
    print(
        f"Path: {len(targets)} Cartesian targets, "
        f"surface polyline={surface_polyline_length_m:.3f} m, "
        f"surface sampled FK={sampled_fk_length_m:.3f} m"
    )
    print(
        f"Initial approach + surface sampled FK: "
        f"{total_sampled_fk_length_m:.3f} m"
    )
    print(
        "Surface joint-space interpolation: "
        f"max radial deviation={maximum_sampled_radial_deviation_mm:.3f} mm"
    )
    print(
        "Smooth pass-through: "
        f"max speed={plan.metadata['maximum_sampled_joint_speed_deg_s']:.3f} "
        "deg/s, "
        "max acceleration="
        f"{plan.metadata['maximum_sampled_joint_acceleration_deg_s2']:.3f} "
        "deg/s^2, "
        f"interior rest samples={plan.metadata['interior_rest_sample_count']}"
    )
    print(
        f"Plan: {len(plan.samples)} samples, "
        f"{plan.duration_s:.3f} s, "
        f"max IK error={maximum_ik_error_mm:.3f} mm"
    )
    if args.viewer:
        hold_description = (
            "until you close the window"
            if args.hold_seconds is None
            else f"for {args.hold_seconds:g} seconds after completion"
        )
        print(
            "Viewer: real-time playback "
            f"{'enabled' if realtime else 'disabled'}; "
            f"final pose held {hold_description}."
        )

    driver = MuJoCoArmDriver(
        scene_path=workspace / "SO-ARM100/Simulation/SO101/scene.xml"
    )
    report = driver.execute(
        plan,
        realtime=realtime,
        viewer=args.viewer,
        viewer_hold_s=args.hold_seconds if args.viewer else 0.0,
    )
    print(json.dumps(report.to_dict(), indent=2))
    return 0 if report.completed else 1


if __name__ == "__main__":
    raise SystemExit(main())
