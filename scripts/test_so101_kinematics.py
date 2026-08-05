#!/usr/bin/env python3
"""Run an offline SO-101 FK/IK round-trip test without connecting hardware."""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from lerobot.model.kinematics import RobotKinematics


ARM_JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
]
TARGET_JOINTS_DEG = np.array([10.0, -20.0, 30.0, 15.0, 5.0, 25.0])
SEED_JOINTS_DEG = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 25.0])


def rotation_error_deg(target: np.ndarray, actual: np.ndarray) -> float:
    relative_rotation = target[:3, :3].T @ actual[:3, :3]
    cosine = np.clip((np.trace(relative_rotation) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.degrees(np.arccos(cosine)))


def main() -> int:
    workspace = Path(__file__).resolve().parents[1]
    default_urdf = workspace / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf"

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, default=default_urdf)
    parser.add_argument("--iterations", type=int, default=20)
    parser.add_argument("--position-tolerance-mm", type=float, default=0.1)
    parser.add_argument("--rotation-tolerance-deg", type=float, default=0.1)
    args = parser.parse_args()

    if not args.urdf.is_file():
        parser.error(f"URDF not found: {args.urdf}")
    if args.iterations < 1:
        parser.error("--iterations must be at least 1")

    kinematics = RobotKinematics(
        urdf_path=str(args.urdf),
        target_frame_name="gripper_frame_link",
        joint_names=ARM_JOINTS,
    )

    # FK: create a known, reachable end-effector target from safe joint values.
    target_pose = kinematics.forward_kinematics(TARGET_JOINTS_DEG)

    # IK: solve from a different seed. The sixth value is the gripper and must
    # pass through unchanged because it does not determine the target frame pose.
    ik_joints = SEED_JOINTS_DEG.copy()
    for _ in range(args.iterations):
        ik_joints = kinematics.inverse_kinematics(
            current_joint_pos=ik_joints,
            desired_ee_pose=target_pose,
            position_weight=1.0,
            orientation_weight=0.01,
        )

    recovered_pose = kinematics.forward_kinematics(ik_joints)
    position_error_mm = float(
        1000.0 * np.linalg.norm(recovered_pose[:3, 3] - target_pose[:3, 3])
    )
    orientation_error_deg = rotation_error_deg(target_pose, recovered_pose)
    gripper_preserved = bool(np.isclose(ik_joints[-1], SEED_JOINTS_DEG[-1]))

    np.set_printoptions(precision=6, suppress=True)
    print(f"URDF: {args.urdf}")
    print(f"Arm joints: {ARM_JOINTS}")
    print(f"FK input, degrees:       {TARGET_JOINTS_DEG}")
    print(f"FK end-effector xyz, m:  {target_pose[:3, 3]}")
    print("FK transform:")
    print(target_pose)
    print(f"IK seed, degrees:        {SEED_JOINTS_DEG}")
    print(f"IK result, degrees:      {ik_joints}")
    print(f"Position error, mm:      {position_error_mm:.9f}")
    print(f"Orientation error, deg:  {orientation_error_deg:.9f}")
    print(f"Gripper preserved:       {gripper_preserved}")

    passed = (
        position_error_mm <= args.position_tolerance_mm
        and orientation_error_deg <= args.rotation_tolerance_deg
        and gripper_preserved
    )
    print(f"Result: {'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
