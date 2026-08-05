#!/usr/bin/env python3
"""Move the simulated SO-101 EE through a 0.50 m three-axis waypoint path.

This example is simulation-only. It makes positive and negative X, Y, and Z
excursions, returning through the starting Cartesian position between them,
then executes the resulting joint trajectory in the official MuJoCo scene.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from so101_motion import (
    CartesianTarget,
    IKOptions,
    MotionPlan,
    MotionLimits,
    MuJoCoArmDriver,
    SO101MotionPlanner,
)


EXPECTED_CARTESIAN_PATH_LENGTH_M = 0.50
EXCURSIONS_M = (
    ("forward_left_up", np.array([0.040, 0.024, 0.018])),
    ("forward_right_high", np.array([0.024, -0.018, 0.040])),
    ("back_left_down", np.array([-0.018, 0.040, -0.024])),
    ("back_right_up", np.array([-0.040, -0.024, 0.018])),
    ("back_left_low", np.array([-0.024, 0.018, -0.040])),
)


def _targets(start_xyz: np.ndarray) -> list[CartesianTarget]:
    targets: list[CartesianTarget] = []
    center = np.zeros(3)
    for index, (name, offset) in enumerate(EXCURSIONS_M):
        targets.append(
            CartesianTarget(
                name=name,
                position_m=tuple(start_xyz + offset),
                hold_s=0.20,
            )
        )
        targets.append(
            CartesianTarget(
                name=f"center_after_{name}",
                position_m=tuple(start_xyz + center),
                hold_s=(
                    0.10
                    if index < len(EXCURSIONS_M) - 1
                    else 0.0
                ),
            )
        )
    return targets


def _waypoint_path_length_m(
    start_xyz: np.ndarray,
    targets: list[CartesianTarget],
) -> float:
    points = np.vstack(
        [
            start_xyz,
            *(np.asarray(target.position_m) for target in targets),
        ]
    )
    return float(np.linalg.norm(np.diff(points, axis=0), axis=1).sum())


def _sampled_fk_path_length_m(
    planner: SO101MotionPlanner,
    plan: MotionPlan,
) -> float:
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
    return float(
        np.linalg.norm(
            np.diff(np.asarray(positions), axis=0),
            axis=1,
        ).sum()
    )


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
    realtime = args.viewer if args.realtime is None else args.realtime

    planner = SO101MotionPlanner(
        workspace / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf"
    )
    start_joints = np.array([0.0, -50.0, 65.0, 0.0, 0.0])
    start_gripper = 3.36
    start_xyz = planner.forward(
        np.concatenate([start_joints, [start_gripper]])
    )[:3, 3]

    targets = _targets(start_xyz)
    waypoint_path_length_m = _waypoint_path_length_m(
        start_xyz,
        targets,
    )
    if not np.isclose(
        waypoint_path_length_m,
        EXPECTED_CARTESIAN_PATH_LENGTH_M,
        rtol=0.0,
        atol=1e-12,
    ):
        raise RuntimeError(
            "Demo waypoint path must total exactly "
            f"{EXPECTED_CARTESIAN_PATH_LENGTH_M:.2f} m; "
            f"got {waypoint_path_length_m:.12f} m"
        )

    plan = planner.plan_path(
        targets,
        start_joint_positions_deg=start_joints,
        start_gripper_position=start_gripper,
        limits=MotionLimits(
            control_rate_hz=30.0,
            max_joint_speed_deg_s=20.0,
            max_joint_acceleration_deg_s2=40.0,
        ),
        ik_options=IKOptions(
            max_iterations=100,
            position_tolerance_m=0.0005,
            orientation_weight=0.0001,
            max_joint_travel_deg=40.0,
        ),
        metadata={
            "example": "plan_and_simulate",
            "simulation_only": True,
            "cartesian_waypoint_path_length_m": (
                waypoint_path_length_m
            ),
            "axis_span_m": {
                "x": 0.080,
                "y": 0.064,
                "z": 0.080,
            },
        },
    )
    sampled_fk_path_length_m = _sampled_fk_path_length_m(
        planner,
        plan,
    )

    print(
        f"Plan: {len(plan.samples)} samples, "
        f"{plan.duration_s:.3f} s, "
        f"max IK error={max(w.position_error_m for w in plan.waypoints) * 1000:.3f} mm"
    )
    print(
        "Cartesian waypoint path: "
        f"{waypoint_path_length_m:.3f} m total; "
        "axis spans: X=80 mm, Y=64 mm, Z=80 mm"
    )
    print(
        "Sampled FK path through the joint trajectory: "
        f"{sampled_fk_path_length_m:.3f} m"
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
