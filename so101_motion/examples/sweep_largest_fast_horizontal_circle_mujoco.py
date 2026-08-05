#!/usr/bin/env python3
"""Draw the largest verified fast horizontal SO-101 circle in MuJoCo.

The end effector follows one circle in the world-Z = +62 mm plane, which is
parallel to and positively offset from the world XY plane. This example is
simulation-only and never opens a robot serial port.
"""

from __future__ import annotations

import argparse
from dataclasses import replace
import json
import math
from pathlib import Path

import numpy as np

from so101_motion import (
    ARM_JOINT_NAMES,
    CartesianTarget,
    IKOptions,
    IKPlanningError,
    MotionLimits,
    MuJoCoArmDriver,
    SO101MotionPlanner,
    WaypointResult,
    generate_joint_trajectory,
)
from sweep_sphere_circles_mujoco import (
    _polyline_length_m,
    _sampled_fk_positions_m,
    _smooth_pass_through_plan,
)


CIRCLE_RADIUS_M = 0.160
CIRCLE_CENTER_M = np.array([0.3165, 0.0, 0.062])
CIRCLE_POINT_COUNT = 32
CONTROL_RATE_HZ = 30.0
TARGET_CARTESIAN_SPEED_M_S = 0.100
MAX_JOINT_SPEED_DEG_S = 70.0
MAX_JOINT_ACCELERATION_DEG_S2 = 250.0
MAX_CIRCLE_WAYPOINT_JUMP_DEG = 35.0


def _positive_finite(value: float, name: str) -> float:
    result = float(value)
    if not math.isfinite(result) or result <= 0.0:
        raise ValueError(f"{name} must be finite and greater than zero")
    return result


def _circle_targets() -> list[CartesianTarget]:
    return [
        CartesianTarget(
            name=f"horizontal_circle_{index:03d}",
            position_m=(
                CIRCLE_CENTER_M[0]
                + CIRCLE_RADIUS_M
                * math.cos(2.0 * math.pi * index / CIRCLE_POINT_COUNT),
                CIRCLE_CENTER_M[1]
                + CIRCLE_RADIUS_M
                * math.sin(2.0 * math.pi * index / CIRCLE_POINT_COUNT),
                CIRCLE_CENTER_M[2],
            ),
            metadata={
                "surface": "horizontal_circle",
                "point_index": index,
            },
        )
        for index in range(CIRCLE_POINT_COUNT)
    ]


def _joint_vector(waypoint: WaypointResult) -> np.ndarray:
    return np.array(
        [
            waypoint.joint_positions_deg[name]
            for name in ARM_JOINT_NAMES
        ]
    )


def _candidate_seeds(target: CartesianTarget) -> list[np.ndarray]:
    x, y, _ = target.position_m
    yaw_deg = -math.degrees(math.atan2(y, x))
    return [
        np.array([yaw_deg, -80.0, 80.0, 30.0, 0.0]),
        np.array([yaw_deg, -50.0, 65.0, 0.0, 0.0]),
        np.array([yaw_deg, -20.0, 20.0, 0.0, 0.0]),
        np.array([yaw_deg, 0.0, 40.0, -20.0, 0.0]),
        np.array([yaw_deg, 45.0, -20.0, -35.0, 0.0]),
        np.array([yaw_deg, 80.0, -60.0, -10.0, 0.0]),
    ]


def _solve_candidate_layers(
    planner: SO101MotionPlanner,
    targets: list[CartesianTarget],
    *,
    gripper_position: float,
) -> list[list[WaypointResult]]:
    """Use official LeRobot IK from several seeds at every circle point."""

    layers: list[list[WaypointResult]] = []
    options = IKOptions(
        max_iterations=200,
        position_tolerance_m=0.0005,
        max_joint_travel_deg=None,
    )
    for target in targets:
        candidates: list[WaypointResult] = []
        for seed in _candidate_seeds(target):
            try:
                waypoint = planner.solve_target(
                    target,
                    seed_joint_positions_deg=seed,
                    seed_gripper_position=gripper_position,
                    options=options,
                )
            except IKPlanningError:
                continue

            joints = _joint_vector(waypoint)
            if all(
                np.max(np.abs(joints - _joint_vector(existing))) > 0.25
                for existing in candidates
            ):
                candidates.append(waypoint)

        if not candidates:
            raise RuntimeError(
                f"No valid IK candidate for {target.name!r}"
            )
        layers.append(candidates)
    return layers


def _select_continuous_closed_cycle(
    candidate_layers: list[list[WaypointResult]],
) -> list[WaypointResult]:
    """Select the minimum-total-joint-motion closed path through IK branches."""

    best_cycle: tuple[
        float,
        int,
        int,
        list[np.ndarray],
    ] | None = None

    for start_index in range(len(candidate_layers[0])):
        costs = np.full(len(candidate_layers[0]), np.inf)
        costs[start_index] = 0.0
        predecessors: list[np.ndarray] = []

        for layer_index in range(1, len(candidate_layers)):
            previous_layer = candidate_layers[layer_index - 1]
            current_layer = candidate_layers[layer_index]
            next_costs = np.full(len(current_layer), np.inf)
            layer_predecessors = np.full(
                len(current_layer),
                -1,
                dtype=int,
            )
            for current_index, current in enumerate(current_layer):
                current_joints = _joint_vector(current)
                for previous_index, previous in enumerate(previous_layer):
                    delta = current_joints - _joint_vector(previous)
                    candidate_cost = (
                        costs[previous_index]
                        + float(np.dot(delta, delta))
                    )
                    if candidate_cost < next_costs[current_index]:
                        next_costs[current_index] = candidate_cost
                        layer_predecessors[current_index] = previous_index
            costs = next_costs
            predecessors.append(layer_predecessors)

        start_joints = _joint_vector(candidate_layers[0][start_index])
        for final_index, final in enumerate(candidate_layers[-1]):
            closure_delta = _joint_vector(final) - start_joints
            total_cost = costs[final_index] + float(
                np.dot(closure_delta, closure_delta)
            )
            if best_cycle is None or total_cost < best_cycle[0]:
                best_cycle = (
                    total_cost,
                    start_index,
                    final_index,
                    predecessors,
                )

    if best_cycle is None:
        raise RuntimeError("Could not select a closed IK cycle")

    _, selected_start, selected_final, predecessors = best_cycle
    indices = [selected_final]
    for layer_predecessors in reversed(predecessors):
        indices.append(int(layer_predecessors[indices[-1]]))
    indices.reverse()
    if indices[0] != selected_start:
        raise RuntimeError("Closed-cycle IK backtracking failed")

    selected = [
        layer[index]
        for layer, index in zip(candidate_layers, indices, strict=True)
    ]
    closure_target = CartesianTarget(
        name=f"horizontal_circle_{CIRCLE_POINT_COUNT:03d}",
        position_m=selected[0].target.position_m,
        metadata={
            "surface": "horizontal_circle",
            "point_index": CIRCLE_POINT_COUNT,
            "closure": True,
        },
    )
    selected.append(replace(selected[0], target=closure_target))

    circle_jumps_deg = [
        float(
            np.max(
                np.abs(
                    _joint_vector(current)
                    - _joint_vector(previous)
                )
            )
        )
        for previous, current in zip(selected, selected[1:])
    ]
    maximum_jump_deg = max(circle_jumps_deg)
    if maximum_jump_deg > MAX_CIRCLE_WAYPOINT_JUMP_DEG:
        raise RuntimeError(
            "Selected IK cycle is not sufficiently continuous: "
            f"maximum waypoint jump={maximum_jump_deg:.3f} deg"
        )
    return selected


def main() -> int:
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
    args = parser.parse_args()
    if args.hold_seconds is not None and not args.viewer:
        parser.error("--hold-seconds requires --viewer")
    if args.hold_seconds is not None:
        try:
            _positive_finite(args.hold_seconds, "--hold-seconds")
        except ValueError as exc:
            parser.error(str(exc))
    realtime = args.viewer if args.realtime is None else args.realtime

    planner = SO101MotionPlanner(
        workspace / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf"
    )
    start_joints = np.array([0.0, -50.0, 65.0, 0.0, 0.0])
    start_gripper = 3.36
    start_xyz = planner.forward(
        np.concatenate([start_joints, [start_gripper]])
    )[:3, 3]

    targets = _circle_targets()
    candidate_layers = _solve_candidate_layers(
        planner,
        targets,
        gripper_position=start_gripper,
    )
    solved_waypoints = _select_continuous_closed_cycle(candidate_layers)
    limits = MotionLimits(
        control_rate_hz=CONTROL_RATE_HZ,
        max_joint_speed_deg_s=MAX_JOINT_SPEED_DEG_S,
        max_joint_acceleration_deg_s2=MAX_JOINT_ACCELERATION_DEG_S2,
    )
    solved_plan = generate_joint_trajectory(
        dict(zip(ARM_JOINT_NAMES, start_joints, strict=True)),
        start_gripper,
        solved_waypoints,
        limits,
        metadata={
            "example": "sweep_largest_fast_horizontal_circle_mujoco",
            "simulation_only": True,
            "circle_center_m": tuple(float(v) for v in CIRCLE_CENTER_M),
            "circle_radius_m": CIRCLE_RADIUS_M,
            "plane_z_m": float(CIRCLE_CENTER_M[2]),
            "point_count": CIRCLE_POINT_COUNT,
            "ik_branch_selection": "minimum_total_joint_motion_cycle",
        },
    )
    target_positions = [
        np.asarray(waypoint.target.position_m, dtype=float)
        for waypoint in solved_waypoints
    ]
    plan = _smooth_pass_through_plan(
        planner,
        solved_plan,
        start_joints_deg=start_joints,
        start_xyz_m=start_xyz,
        target_positions_m=target_positions,
        start_gripper_position=start_gripper,
        target_cartesian_speed_m_s=TARGET_CARTESIAN_SPEED_M_S,
        max_joint_speed_deg_s=MAX_JOINT_SPEED_DEG_S,
        max_joint_acceleration_deg_s2=(
            MAX_JOINT_ACCELERATION_DEG_S2
        ),
        conservative_segment_acceleration_timing=False,
    )

    sampled_positions = _sampled_fk_positions_m(planner, plan)
    first_arrival = plan.waypoints[0].arrival_sample_index
    if first_arrival is None:
        raise RuntimeError("First circle waypoint has no arrival index")
    circle_positions = sampled_positions[first_arrival:]
    maximum_radial_deviation_mm = (
        max(
            abs(
                math.hypot(
                    position[0] - CIRCLE_CENTER_M[0],
                    position[1] - CIRCLE_CENTER_M[1],
                )
                - CIRCLE_RADIUS_M
            )
            for position in circle_positions
        )
        * 1000.0
    )
    maximum_plane_deviation_mm = (
        max(
            abs(position[2] - CIRCLE_CENTER_M[2])
            for position in circle_positions
        )
        * 1000.0
    )
    if maximum_radial_deviation_mm > 2.0:
        raise RuntimeError(
            "Sampled FK left the two-millimetre radial tolerance: "
            f"{maximum_radial_deviation_mm:.3f} mm"
        )
    if maximum_plane_deviation_mm > 4.0:
        raise RuntimeError(
            "Sampled FK left the four-millimetre plane tolerance: "
            f"{maximum_plane_deviation_mm:.3f} mm"
        )

    circle_polyline_length_m = _polyline_length_m(target_positions)
    sampled_circle_length_m = _polyline_length_m(circle_positions)
    maximum_ik_error_mm = (
        max(waypoint.position_error_m for waypoint in plan.waypoints)
        * 1000.0
    )
    maximum_waypoint_jump_deg = max(
        float(
            np.max(
                np.abs(
                    _joint_vector(current)
                    - _joint_vector(previous)
                )
            )
        )
        for previous, current in zip(
            plan.waypoints,
            plan.waypoints[1:],
        )
    )

    print(
        "Horizontal circle: "
        f"radius={CIRCLE_RADIUS_M * 1000.0:.1f} mm, "
        f"diameter={CIRCLE_RADIUS_M * 2000.0:.1f} mm, "
        f"center=({CIRCLE_CENTER_M[0] * 1000.0:.1f}, "
        f"{CIRCLE_CENTER_M[1] * 1000.0:.1f}, "
        f"{CIRCLE_CENTER_M[2] * 1000.0:.1f}) mm, "
        f"target speed={TARGET_CARTESIAN_SPEED_M_S * 1000.0:.1f} mm/s"
    )
    print(
        f"Path: {len(plan.waypoints)} Cartesian targets, "
        f"requested circle={circle_polyline_length_m:.3f} m, "
        f"sampled FK circle={sampled_circle_length_m:.3f} m"
    )
    print(
        "Accuracy: "
        f"max IK error={maximum_ik_error_mm:.3f} mm, "
        f"max radial deviation={maximum_radial_deviation_mm:.3f} mm, "
        f"max plane deviation={maximum_plane_deviation_mm:.3f} mm"
    )
    print(
        "Continuity: "
        f"max circle waypoint jump={maximum_waypoint_jump_deg:.3f} deg, "
        f"interior rest samples="
        f"{plan.metadata['interior_rest_sample_count']}"
    )
    print(
        f"Plan: {len(plan.samples)} samples, {plan.duration_s:.3f} s, "
        f"max speed="
        f"{plan.metadata['maximum_sampled_joint_speed_deg_s']:.3f} deg/s, "
        f"max acceleration="
        f"{plan.metadata['maximum_sampled_joint_acceleration_deg_s2']:.3f} "
        "deg/s^2"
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
