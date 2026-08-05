#!/usr/bin/env python3
"""Supervised LeRobot torque/hold test using the measured joint pose.

This performs no Cartesian planning and requests no displacement after the
pose is read. Official LeRobot connection re-enables torque before that read,
however, so the arm can still snap or settle toward a stale servo goal.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from so101_motion import (
    ARM_JOINT_NAMES,
    LeRobotArmDriver,
    MotionLimits,
    generate_joint_trajectory,
)


CONFIRMATION = "ENABLE SO101 TORQUE"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--port",
        default="/dev/cu.usbmodem5B610368921",
        help="Current follower serial port",
    )
    parser.add_argument(
        "--robot-id",
        default="waveshare_follower",
        help="LeRobot follower calibration ID",
    )
    parser.add_argument(
        "--calibration-dir",
        type=Path,
        default=Path("calibration/so_follower"),
        help="Directory containing <robot-id>.json",
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="Enable torque, read the pose, and validate an identical-pose plan",
    )
    args = parser.parse_args()

    port = Path(args.port)
    calibration_file = (
        args.calibration_dir.expanduser().resolve()
        / f"{args.robot_id}.json"
    )
    if not port.exists():
        raise FileNotFoundError(f"Follower port not found: {port}")
    if not calibration_file.is_file():
        raise FileNotFoundError(
            f"Calibration file not found: {calibration_file}"
        )

    print(f"Follower port: {port}")
    print(f"Calibration: {calibration_file}")
    if not args.execute:
        print(
            "Static preflight PASS. No serial connection was opened and no "
            "torque or target command was applied."
        )
        print("Add --execute only while physically supervising the arm.")
        return 0

    print()
    print("PHYSICAL TORQUE/HOLD TEST REQUESTED")
    print(
        "LeRobot connection enables follower torque before the current pose "
        "can be read. The arm may snap or settle toward a stale servo goal. "
        "The package will not send a target for an already-satisfied plan."
    )
    print(
        "Clear the full arm and wrist-camera envelope, do not hold the arm, "
        "and keep immediate access to power."
    )
    typed = input(f"Type {CONFIRMATION} to continue: ")
    if typed.strip() != CONFIRMATION:
        print("Cancelled before connecting.")
        return 2

    driver = LeRobotArmDriver.from_port(
        port=str(port),
        robot_id=args.robot_id,
        calibration_dir=args.calibration_dir,
        max_relative_target_deg=0.25,
        start_tolerance_deg=0.25,
        start_gripper_tolerance=0.25,
        final_tracking_tolerance=1.0,
        camera_mounted=True,
    )

    try:
        driver.connect(
            confirmed=True,
            camera_clearance_confirmed=True,
        )
        measured = driver.read_joint_positions()
        print("Measured calibrated pose:")
        print(json.dumps(measured, indent=2))

        plan = generate_joint_trajectory(
            start_joint_positions_deg={
                name: measured[name] for name in ARM_JOINT_NAMES
            },
            start_gripper_position=measured["gripper"],
            waypoints=(),
            limits=MotionLimits(
                control_rate_hz=20.0,
                max_joint_speed_deg_s=1.0,
                max_joint_acceleration_deg_s2=2.0,
            ),
            metadata={
                "example": "hardware_hold_test",
                "requested_joint_displacement_deg": 0.0,
                "wrist_camera_mounted": True,
            },
        )
        report = driver.execute(
            plan,
            confirmed=True,
            camera_clearance_confirmed=True,
        )
    finally:
        driver.disconnect()

    print(json.dumps(report.to_dict(), indent=2))
    return 0 if report.completed else 1


if __name__ == "__main__":
    raise SystemExit(main())
