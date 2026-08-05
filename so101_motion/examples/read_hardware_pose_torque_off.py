#!/usr/bin/env python3
"""Read the calibrated SO-101 pose without changing torque or motor targets."""

from __future__ import annotations

import argparse
import json
import math
from datetime import datetime
from pathlib import Path

from lerobot.robots.so_follower import (
    SOFollower,
    SOFollowerRobotConfig,
)

from so101_motion import (
    ALL_JOINT_NAMES,
    SO101MotionPlanner,
    WristCameraSafetyBoundary,
)


CONFIRMATION = "READ SO101"


def require_torque_disabled(
    values: dict[str, int | float],
    *,
    phase: str,
) -> None:
    unexpected = {
        name: int(values[name])
        for name in ALL_JOINT_NAMES
        if int(values[name]) != 0
    }
    if unexpected:
        raise RuntimeError(
            f"Torque was not disabled during {phase}: {unexpected}. "
            "No position, torque, or configuration command was sent."
        )


def main() -> int:
    workspace = Path(__file__).resolve().parents[2]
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
        "--save-boundary",
        type=Path,
        help=(
            "After the read-only capture, save this pose as an empirical "
            "wrist-camera/base-joint contact boundary"
        ),
    )
    parser.add_argument(
        "--overwrite-boundary",
        action="store_true",
        help="Allow --save-boundary to replace an existing file",
    )
    parser.add_argument(
        "--urdf",
        type=Path,
        default=(
            workspace
            / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf"
        ),
    )
    parser.add_argument(
        "--reference-frame",
        default="shoulder_link",
        help="Rotating base-joint frame for the relative boundary",
    )
    parser.add_argument(
        "--position-radius-mm",
        type=float,
        default=30.0,
        help="Localized contact-position neighborhood",
    )
    args = parser.parse_args()

    calibration_dir = args.calibration_dir.expanduser().resolve()
    calibration_file = calibration_dir / f"{args.robot_id}.json"
    boundary_output = (
        None
        if args.save_boundary is None
        else args.save_boundary.expanduser().resolve()
    )
    if not Path(args.port).exists():
        raise FileNotFoundError(f"Follower port not found: {args.port}")
    if not calibration_file.is_file():
        raise FileNotFoundError(
            f"Calibration file not found: {calibration_file}"
        )
    if (
        boundary_output is not None
        and boundary_output.exists()
        and not args.overwrite_boundary
    ):
        raise FileExistsError(
            f"Boundary already exists: {boundary_output}. "
            "Pass --overwrite-boundary only after deliberately placing "
            "the camera at the new contact boundary."
        )

    print("READ-ONLY FOLLOWER POSE CHECK")
    print(f"Port: {args.port}")
    print(f"Calibration: {calibration_file}")
    print(
        "This opens only LeRobot's low-level bus. It aborts unless all six "
        "torque registers are already 0, and it sends no Goal_Position, "
        "configuration, or torque writes."
    )
    if input(f"Type {CONFIRMATION} to continue: ").strip() != CONFIRMATION:
        print("Cancelled; serial port was not opened.")
        return 2

    config = SOFollowerRobotConfig(
        port=args.port,
        id=args.robot_id,
        calibration_dir=calibration_dir,
        use_degrees=True,
        cameras={},
        max_relative_target=None,
        disable_torque_on_disconnect=True,
    )
    robot = SOFollower(config)
    if set(robot.calibration) != set(ALL_JOINT_NAMES):
        raise RuntimeError(
            "Calibration does not contain exactly the expected six motors: "
            f"{sorted(robot.calibration)}"
        )

    bus = robot.bus
    capture: dict[str, object] | None = None
    normalized_positions: dict[str, float] | None = None
    try:
        # Do not call robot.connect(): it configures motors and enables torque.
        bus.connect(handshake=True)
        torque_before = bus.sync_read(
            "Torque_Enable",
            normalize=False,
        )
        require_torque_disabled(
            torque_before,
            phase="pre-read check",
        )

        # This property reads the calibration registers; it does not write.
        if not robot.is_calibrated:
            raise RuntimeError(
                "Servo calibration registers do not match the selected file. "
                "No calibration was written."
            )

        positions = bus.sync_read(
            "Present_Position",
            normalize=True,
        )
        torque_after = bus.sync_read(
            "Torque_Enable",
            normalize=False,
        )
        require_torque_disabled(
            torque_after,
            phase="post-read check",
        )

        if set(positions) != set(ALL_JOINT_NAMES):
            raise RuntimeError(
                f"Unexpected position fields: {sorted(positions)}"
            )
        normalized_positions = {
            name: float(positions[name]) for name in ALL_JOINT_NAMES
        }
        if any(
            not math.isfinite(value)
            for value in normalized_positions.values()
        ):
            raise RuntimeError("A calibrated position was not finite")

        capture = {
            "port": args.port,
            "robot_id": args.robot_id,
            "torque_before": torque_before,
            "joint_positions": normalized_positions,
            "torque_after": torque_after,
            "goal_position_writes": 0,
            "configuration_writes": 0,
            "torque_writes": 0,
        }
    finally:
        if bus.is_connected:
            # Passing False is essential: the default disconnect writes the
            # torque and lock registers.
            bus.disconnect(disable_torque=False)

    assert capture is not None
    assert normalized_positions is not None
    print(json.dumps(capture, indent=2))

    if boundary_output is not None:
        planner = SO101MotionPlanner(args.urdf)
        boundary = WristCameraSafetyBoundary.from_contact_pose(
            planner,
            normalized_positions,
            position_radius_m=args.position_radius_mm / 1000.0,
            reference_frame_name=args.reference_frame,
            motor_calibration_path=calibration_file,
            robot_id=args.robot_id,
            recorded_at=datetime.now().astimezone().isoformat(),
            metadata={
                "contact_description": (
                    "Operator-designated wrist-camera/base-joint "
                    "contact boundary"
                ),
                "capture_method": (
                    "LeRobot low-level bus with Torque_Enable=0 before "
                    "and after; zero motor writes"
                ),
                "source_port": args.port,
            },
        )
        boundary.save(boundary_output)
        print(f"Saved camera boundary: {boundary_output}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
