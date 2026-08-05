#!/usr/bin/env python3
"""Inspect the recorded wrist-camera/base-joint contact boundary offline."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from so101_motion import (
    ARM_JOINTS,
    SO101MotionPlanner,
    WristCameraSafetyBoundary,
)


def signed_angular_delta_deg(angle_deg: float, reference_deg: float) -> float:
    return (angle_deg - reference_deg + 180.0) % 360.0 - 180.0


def main() -> int:
    workspace = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--boundary",
        type=Path,
        default=(
            workspace
            / "calibration/wrist_camera/"
            "waveshare_follower_base_contact.json"
        ),
    )
    parser.add_argument(
        "--motor-calibration",
        type=Path,
        default=(
            workspace
            / "calibration/so_follower/waveshare_follower.json"
        ),
    )
    parser.add_argument(
        "--pose",
        type=float,
        nargs=5,
        metavar=(
            "SHOULDER_PAN",
            "SHOULDER_LIFT",
            "ELBOW_FLEX",
            "WRIST_FLEX",
            "WRIST_ROLL",
        ),
        help="Optional calibrated joint pose in degrees",
    )
    args = parser.parse_args()

    planner = SO101MotionPlanner(
        workspace / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf"
    )
    boundary = WristCameraSafetyBoundary.load(args.boundary)
    boundary.validate_kinematics(planner)
    boundary.validate_motor_calibration(args.motor_calibration)

    if args.pose is not None:
        pose = dict(zip(ARM_JOINTS, args.pose, strict=True))
        assessment = boundary.assess_joint_pose(planner, pose)
        print(json.dumps(assessment.to_dict(), indent=2))
        return 1 if assessment.hazardous else 0

    contact = dict(boundary.contact_joint_positions_deg)
    pan_rotated = dict(contact)
    pan_rotated["shoulder_pan"] += 90.0
    one_degree_down = dict(contact)
    one_degree_down["wrist_flex"] += 1.0
    one_degree_up = dict(contact)
    one_degree_up["wrist_flex"] -= 1.0

    cases = {
        "recorded_contact_boundary": contact,
        "same_relative_pose_base_pan_plus_90": pan_rotated,
        "near_contact_one_degree_more_down": one_degree_down,
        "near_contact_one_degree_less_down": one_degree_up,
    }
    if boundary.safe_wrist_roll_center_deg is not None:
        safe_roll_more_down = dict(one_degree_down)
        safe_roll_more_down["wrist_roll"] = (
            boundary.safe_wrist_roll_center_deg
        )
        assert (
            boundary.minimum_dangerous_wrist_roll_deviation_deg
            is not None
        )
        opposite_danger_more_down = dict(one_degree_down)
        opposite_danger_more_down["wrist_roll"] = (
            boundary.safe_wrist_roll_center_deg
            - boundary.minimum_dangerous_wrist_roll_deviation_deg
        )
        cases["near_contact_more_down_at_safe_roll"] = (
            safe_roll_more_down
        )
        cases["near_contact_more_down_at_opposite_danger_roll"] = (
            opposite_danger_more_down
        )
    if boundary.dangerous_wrist_roll_endpoint_a_deg is not None:
        endpoint_a = boundary.dangerous_wrist_roll_endpoint_a_deg
        endpoint_b = boundary.dangerous_wrist_roll_endpoint_b_deg
        assert endpoint_b is not None
        signed_span = signed_angular_delta_deg(endpoint_b, endpoint_a)

        second_edge_more_down = dict(one_degree_down)
        second_edge_more_down["wrist_roll"] = endpoint_b
        middle_more_down = dict(one_degree_down)
        middle_more_down["wrist_roll"] = endpoint_a + signed_span / 2.0
        outside_more_down = dict(one_degree_down)
        outside_more_down["wrist_roll"] = (
            endpoint_a - 1.0 if signed_span > 0.0 else endpoint_a + 1.0
        )
        cases["near_contact_more_down_at_second_roll_edge"] = (
            second_edge_more_down
        )
        cases["near_contact_more_down_inside_roll_arc"] = middle_more_down
        cases["near_contact_more_down_outside_roll_arc"] = outside_more_down
    output = {
        "reference_frame": boundary.reference_frame_name,
        "target_frame": boundary.target_frame_name,
        "position_radius_mm": boundary.position_radius_m * 1000.0,
        "contact_downward_elevation_deg": (
            boundary.contact_downward_elevation_deg
        ),
        "safe_wrist_roll_center_deg": (
            boundary.safe_wrist_roll_center_deg
        ),
        "minimum_dangerous_wrist_roll_deviation_deg": (
            boundary.minimum_dangerous_wrist_roll_deviation_deg
        ),
        "dangerous_wrist_roll_endpoint_a_deg": (
            boundary.dangerous_wrist_roll_endpoint_a_deg
        ),
        "dangerous_wrist_roll_endpoint_b_deg": (
            boundary.dangerous_wrist_roll_endpoint_b_deg
        ),
        "cases": {
            name: {
                "joint_positions_deg": pose,
                "assessment": boundary.assess_joint_pose(
                    planner,
                    pose,
                ).to_dict(),
            }
            for name, pose in cases.items()
        },
    }
    print(json.dumps(output, indent=2))

    expected = {
        "recorded_contact_boundary": False,
        "same_relative_pose_base_pan_plus_90": False,
        "near_contact_one_degree_more_down": True,
        "near_contact_one_degree_less_down": False,
    }
    if boundary.safe_wrist_roll_center_deg is not None:
        expected["near_contact_more_down_at_safe_roll"] = False
        expected[
            "near_contact_more_down_at_opposite_danger_roll"
        ] = True
    if boundary.dangerous_wrist_roll_endpoint_a_deg is not None:
        expected["near_contact_more_down_at_second_roll_edge"] = True
        expected["near_contact_more_down_inside_roll_arc"] = True
        expected["near_contact_more_down_outside_roll_arc"] = False
    actual = {
        name: details["assessment"]["hazardous"]
        for name, details in output["cases"].items()
    }
    if actual != expected:
        raise RuntimeError(
            f"Boundary self-check failed: expected={expected}, actual={actual}"
        )
    print("Boundary self-check: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
