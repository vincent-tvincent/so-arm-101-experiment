#!/usr/bin/env python3
"""Move an SO-101 follower through Cartesian IK waypoints and mirror it in MuJoCo.

On macOS, run visualization modes with ``mjpython``:

    .venv/bin/mjpython scripts/drive_so101_waypoints_with_mujoco.py

The default mode is simulation-only preview. Physical motion requires
``--execute``, an explicit serial port, an existing calibration file, and an
interactive safety confirmation. A successful physical run returns to the
measured starting pose before torque is disabled.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np


DEMO_DESCRIPTION = __doc__
DEFAULT_MAX_JOINT_TRAVEL_DEG = 25.0
DEFAULT_MAX_SETTLING_OFFSET_DEG = 2.5
MIN_VISIBLE_JOINTS_PER_WAYPOINT = 0
VISIBLE_JOINT_DELTA_DEG = 2.0

ARM_JOINTS = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
]
ALL_JOINTS = [*ARM_JOINTS, "gripper"]

# Small Cartesian offsets from the gripper pose measured when the physical demo
# starts. Each target is solved independently relative to that starting pose.
CARTESIAN_OFFSETS_M = [
    ("start", np.array([0.0, 0.0, 0.0])),
    ("forward_x", np.array([0.015, 0.0, 0.0])),
    ("left_y", np.array([0.0, 0.015, 0.0])),
    ("up_z", np.array([0.0, 0.0, 0.015])),
    ("return_to_start", np.array([0.0, 0.0, 0.0])),
]

# A centered pose used for simulation preview and as the staging target before
# physical Cartesian IK. This is deliberately different from the folded storage
# pose, which places the elbow close to its positive limit.
IK_READY_POSE = {
    "shoulder_pan": 0.0,
    "shoulder_lift": -60.0,
    "elbow_flex": 85.0,
    "wrist_flex": 0.0,
    "wrist_roll": 0.0,
    "gripper": 50.0,
}


@dataclass(frozen=True)
class CartesianWaypoint:
    name: str
    target_xyz_m: np.ndarray
    joint_pose: dict[str, float]
    position_error_mm: float


def parse_args() -> argparse.Namespace:
    workspace = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=DEMO_DESCRIPTION)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--execute",
        action="store_true",
        help="Enable the real follower arm after interactive confirmation.",
    )
    mode.add_argument(
        "--check",
        action="store_true",
        help="Validate dependencies, model mappings, and waypoints without opening a viewer or robot.",
    )
    parser.add_argument(
        "--stage-only",
        action="store_true",
        help=(
            "Move to the IK-ready pose, return to the measured starting pose, "
            "then disconnect without running Cartesian waypoints."
        ),
    )
    parser.add_argument(
        "--port",
        help="Follower serial port. Required with --execute; recheck it after reconnecting USB.",
    )
    parser.add_argument("--robot-id", default="waveshare_follower")
    parser.add_argument(
        "--calibration-dir",
        type=Path,
        help="Directory containing ROBOT_ID.json. Defaults to LeRobot's SO follower cache.",
    )
    parser.add_argument(
        "--mjcf",
        type=Path,
        default=workspace / "SO-ARM100/Simulation/SO101/scene.xml",
    )
    parser.add_argument(
        "--urdf",
        type=Path,
        default=workspace / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf",
    )
    parser.add_argument("--ik-iterations", type=int, default=40)
    parser.add_argument(
        "--ik-position-tolerance-mm",
        type=float,
        default=0.5,
    )
    parser.add_argument(
        "--orientation-weight",
        type=float,
        default=0.0,
        help="IK orientation weight. Zero makes this a position-only demo.",
    )
    parser.add_argument(
        "--max-joint-travel-deg",
        type=float,
        default=DEFAULT_MAX_JOINT_TRAVEL_DEG,
        help=(
            "Reject an IK waypoint or consecutive segment with more than this "
            "joint travel from the measured IK-ready pose."
        ),
    )
    parser.add_argument(
        "--speed-deg-s",
        type=float,
        default=10.0,
        help="Maximum interpolated arm-joint speed in degrees per second.",
    )
    parser.add_argument("--fps", type=float, default=20.0)
    parser.add_argument("--hold-seconds", type=float, default=1.0)
    parser.add_argument(
        "--limit-margin-deg",
        type=float,
        default=5.0,
        help="Required margin inside the MJCF arm-joint limits.",
    )
    parser.add_argument(
        "--max-relative-target",
        type=float,
        default=5.0,
        help=(
            "LeRobot per-command safety clipping in degrees. This also bounds "
            "the tracking lead available to overcome gravity."
        ),
    )
    parser.add_argument(
        "--hardware-step-deg",
        type=float,
        default=0.8,
        help="Maximum trajectory-reference advance per hardware update.",
    )
    parser.add_argument(
        "--joint-tolerance-deg",
        type=float,
        default=0.75,
        help="All arm joints must be this close to a target before advancing.",
    )
    parser.add_argument(
        "--motion-timeout-seconds",
        type=float,
        default=180.0,
        help="Maximum time allowed for one physical joint target.",
    )
    parser.add_argument(
        "--stall-timeout-seconds",
        type=float,
        default=8.0,
        help="Abort if a required joint makes no measurable progress for this long.",
    )
    parser.add_argument(
        "--minimum-progress-deg",
        type=float,
        default=0.25,
        help="Joint-error reduction that counts as measurable physical progress.",
    )
    parser.add_argument(
        "--settling-integral-gain",
        type=float,
        default=0.75,
        help=(
            "Software integral gain used after the reference reaches a target "
            "to compensate steady gravity/load error."
        ),
    )
    parser.add_argument(
        "--max-settling-offset-deg",
        type=float,
        default=DEFAULT_MAX_SETTLING_OFFSET_DEG,
        help="Maximum bounded target offset produced by settling compensation.",
    )
    return parser.parse_args()


def validate_args(args: argparse.Namespace) -> None:
    if not args.mjcf.is_file():
        raise FileNotFoundError(f"MuJoCo scene not found: {args.mjcf}")
    if not args.urdf.is_file():
        raise FileNotFoundError(f"URDF not found: {args.urdf}")
    if args.ik_iterations < 1:
        raise ValueError("--ik-iterations must be at least 1")
    if args.ik_position_tolerance_mm <= 0:
        raise ValueError("--ik-position-tolerance-mm must be positive")
    if args.orientation_weight < 0:
        raise ValueError("--orientation-weight cannot be negative")
    if args.max_joint_travel_deg <= 0:
        raise ValueError("--max-joint-travel-deg must be positive")
    if args.speed_deg_s <= 0:
        raise ValueError("--speed-deg-s must be positive")
    if args.fps <= 0:
        raise ValueError("--fps must be positive")
    if args.hold_seconds < 0:
        raise ValueError("--hold-seconds cannot be negative")
    if args.limit_margin_deg < 0:
        raise ValueError("--limit-margin-deg cannot be negative")
    if args.max_relative_target <= 0:
        raise ValueError("--max-relative-target must be positive")
    if args.hardware_step_deg <= 0:
        raise ValueError("--hardware-step-deg must be positive")
    if args.joint_tolerance_deg <= 0:
        raise ValueError("--joint-tolerance-deg must be positive")
    if args.motion_timeout_seconds <= 0:
        raise ValueError("--motion-timeout-seconds must be positive")
    if args.stall_timeout_seconds <= 0:
        raise ValueError("--stall-timeout-seconds must be positive")
    if args.minimum_progress_deg <= 0:
        raise ValueError("--minimum-progress-deg must be positive")
    if args.settling_integral_gain < 0:
        raise ValueError("--settling-integral-gain cannot be negative")
    if args.max_settling_offset_deg <= 0:
        raise ValueError("--max-settling-offset-deg must be positive")
    if args.max_settling_offset_deg >= args.limit_margin_deg:
        raise ValueError(
            "--max-settling-offset-deg must be smaller than "
            "--limit-margin-deg"
        )
    if args.execute:
        if not args.port:
            raise ValueError("--port is required with --execute")
        if not Path(args.port).exists():
            raise FileNotFoundError(f"Serial port does not exist: {args.port}")


def load_mujoco(args: argparse.Namespace) -> tuple[mujoco.MjModel, mujoco.MjData]:
    model = mujoco.MjModel.from_xml_path(str(args.mjcf.resolve()))
    data = mujoco.MjData(model)

    missing = [
        name
        for name in ALL_JOINTS
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) < 0
    ]
    if missing:
        raise ValueError(f"MuJoCo model is missing joints: {missing}")
    return model, data


def joint_id(model: mujoco.MjModel, name: str) -> int:
    return int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name))


def validate_joint_pose(
    model: mujoco.MjModel,
    pose_name: str,
    pose: dict[str, float],
    margin_deg: float,
) -> None:
    errors: list[str] = []
    for name in ARM_JOINTS:
        jid = joint_id(model, name)
        lower_deg, upper_deg = np.rad2deg(model.jnt_range[jid])
        lower_deg += margin_deg
        upper_deg -= margin_deg
        if not lower_deg <= pose[name] <= upper_deg:
            errors.append(
                f"{pose_name}.{name}={pose[name]:.1f} deg is outside "
                f"[{lower_deg:.1f}, {upper_deg:.1f}] deg"
            )

    if not 0.0 <= pose["gripper"] <= 100.0:
        errors.append(
            f"{pose_name}.gripper={pose['gripper']:.1f} is outside [0, 100]"
        )

    if errors:
        raise ValueError("Unsafe joint pose:\n  " + "\n  ".join(errors))


def solve_cartesian_waypoints(
    args: argparse.Namespace,
    model: mujoco.MjModel,
    starting_pose: dict[str, float],
) -> list[CartesianWaypoint]:
    from lerobot.model.kinematics import RobotKinematics

    validate_joint_pose(
        model, "measured_or_preview_start", starting_pose, args.limit_margin_deg
    )
    kinematics = RobotKinematics(
        urdf_path=str(args.urdf.resolve()),
        target_frame_name="gripper_frame_link",
        joint_names=ARM_JOINTS,
    )
    starting_vector = np.array(
        [starting_pose[name] for name in ALL_JOINTS], dtype=float
    )
    starting_ee_pose = kinematics.forward_kinematics(starting_vector)
    seed = starting_vector.copy()
    waypoints: list[CartesianWaypoint] = []
    previous_joint_pose = starting_pose

    for name, offset_m in CARTESIAN_OFFSETS_M:
        target_ee_pose = starting_ee_pose.copy()
        target_ee_pose[:3, 3] += offset_m

        if name == "return_to_start":
            # Position-only IK is redundant and could return the gripper to the
            # same xyz with a different joint pose. End at the known ready pose.
            solution = starting_vector.copy()
        else:
            solution = seed.copy()
            for _ in range(args.ik_iterations):
                solution = kinematics.inverse_kinematics(
                    current_joint_pos=solution,
                    desired_ee_pose=target_ee_pose,
                    position_weight=1.0,
                    orientation_weight=args.orientation_weight,
                )

        solved_ee_pose = kinematics.forward_kinematics(solution)
        position_error_mm = float(
            1000.0
            * np.linalg.norm(
                solved_ee_pose[:3, 3] - target_ee_pose[:3, 3]
            )
        )
        if position_error_mm > args.ik_position_tolerance_mm:
            raise ValueError(
                f"IK waypoint {name} has {position_error_mm:.3f} mm position "
                f"error, above {args.ik_position_tolerance_mm:.3f} mm"
            )

        joint_pose = {
            joint_name: float(solution[index])
            for index, joint_name in enumerate(ALL_JOINTS)
        }
        validate_joint_pose(model, name, joint_pose, args.limit_margin_deg)

        excessive_travel = {
            joint_name: joint_pose[joint_name] - starting_pose[joint_name]
            for joint_name in ARM_JOINTS
            if abs(joint_pose[joint_name] - starting_pose[joint_name])
            > args.max_joint_travel_deg
        }
        if excessive_travel:
            raise ValueError(
                f"IK waypoint {name} exceeds --max-joint-travel-deg: "
                f"{excessive_travel}"
            )

        if (
            MIN_VISIBLE_JOINTS_PER_WAYPOINT
            and name not in {"start", "return_to_start"}
        ):
            visibly_changed_joints = [
                joint_name
                for joint_name in ARM_JOINTS
                if abs(
                    joint_pose[joint_name]
                    - starting_pose[joint_name]
                )
                >= VISIBLE_JOINT_DELTA_DEG
            ]
            if (
                len(visibly_changed_joints)
                < MIN_VISIBLE_JOINTS_PER_WAYPOINT
            ):
                raise ValueError(
                    f"IK waypoint {name} visibly changes only "
                    f"{visibly_changed_joints}; expected at least "
                    f"{MIN_VISIBLE_JOINTS_PER_WAYPOINT} joints to move "
                    f"{VISIBLE_JOINT_DELTA_DEG:.1f} degrees"
                )

        excessive_segment_travel = {
            joint_name: joint_pose[joint_name]
            - previous_joint_pose[joint_name]
            for joint_name in ARM_JOINTS
            if abs(
                joint_pose[joint_name]
                - previous_joint_pose[joint_name]
            )
            > args.max_joint_travel_deg
        }
        if excessive_segment_travel:
            raise ValueError(
                f"IK segment ending at {name} exceeds "
                f"--max-joint-travel-deg: {excessive_segment_travel}"
            )

        waypoints.append(
            CartesianWaypoint(
                name=name,
                target_xyz_m=target_ee_pose[:3, 3].copy(),
                joint_pose=joint_pose,
                position_error_mm=position_error_mm,
            )
        )
        seed = solution
        previous_joint_pose = joint_pose

    return waypoints


def set_mujoco_pose(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    pose: dict[str, float],
) -> None:
    for name in ARM_JOINTS:
        jid = joint_id(model, name)
        qpos_address = int(model.jnt_qposadr[jid])
        data.qpos[qpos_address] = math.radians(pose[name])

    # LeRobot exposes the gripper as calibrated 0..100 rather than degrees.
    # Map that percentage onto the MJCF gripper joint range for visualization.
    gripper_id = joint_id(model, "gripper")
    gripper_qpos_address = int(model.jnt_qposadr[gripper_id])
    lower, upper = model.jnt_range[gripper_id]
    gripper_fraction = np.clip(pose["gripper"] / 100.0, 0.0, 1.0)
    data.qpos[gripper_qpos_address] = lower + gripper_fraction * (upper - lower)
    mujoco.mj_forward(model, data)


def interpolate_poses(
    start: dict[str, float],
    target: dict[str, float],
    speed_deg_s: float,
    fps: float,
):
    largest_change = max(abs(target[name] - start[name]) for name in ALL_JOINTS)
    duration = largest_change / speed_deg_s
    steps = max(1, math.ceil(duration * fps))
    for step in range(1, steps + 1):
        alpha = step / steps
        yield {
            name: float(start[name] + alpha * (target[name] - start[name]))
            for name in ALL_JOINTS
        }


def configure_camera(viewer) -> None:
    viewer.cam.lookat[:] = [0.08, 0.0, 0.14]
    viewer.cam.distance = 0.65
    viewer.cam.azimuth = 135
    viewer.cam.elevation = -20


def require_mjpython_on_macos() -> None:
    if sys.platform == "darwin" and not os.environ.get("MJPYTHON_BIN"):
        raise RuntimeError(
            "MuJoCo passive visualization on macOS must use mjpython:\n"
            f"  .venv/bin/mjpython {sys.argv[0]}"
        )


def sleep_to_rate(start_time: float, fps: float) -> None:
    remaining = (1.0 / fps) - (time.perf_counter() - start_time)
    if remaining > 0:
        time.sleep(remaining)


def hold_preview(
    viewer,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    pose: dict[str, float],
    seconds: float,
    fps: float,
) -> bool:
    end_time = time.perf_counter() + seconds
    while time.perf_counter() < end_time:
        if not viewer.is_running():
            return False
        tick = time.perf_counter()
        set_mujoco_pose(model, data, pose)
        viewer.sync()
        sleep_to_rate(tick, fps)
    return True


def run_preview(
    args: argparse.Namespace,
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> None:
    waypoints = solve_cartesian_waypoints(args, model, IK_READY_POSE)
    current = IK_READY_POSE.copy()
    set_mujoco_pose(model, data, current)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        configure_camera(viewer)
        for waypoint in waypoints:
            print(
                f"Preview Cartesian waypoint: {waypoint.name}, "
                f"xyz={waypoint.target_xyz_m}, "
                f"IK error={waypoint.position_error_mm:.4f} mm"
            )
            for pose in interpolate_poses(
                current, waypoint.joint_pose, args.speed_deg_s, args.fps
            ):
                if not viewer.is_running():
                    return
                tick = time.perf_counter()
                set_mujoco_pose(model, data, pose)
                viewer.sync()
                sleep_to_rate(tick, args.fps)
            current = waypoint.joint_pose
            if not hold_preview(
                viewer,
                model,
                data,
                current,
                args.hold_seconds,
                args.fps,
            ):
                return


def observation_to_pose(observation: dict[str, float]) -> dict[str, float]:
    return {name: float(observation[f"{name}.pos"]) for name in ALL_JOINTS}


def pose_to_action(pose: dict[str, float]) -> dict[str, float]:
    return {f"{name}.pos": float(pose[name]) for name in ALL_JOINTS}


def calibration_directory(args: argparse.Namespace) -> Path:
    if args.calibration_dir is not None:
        return args.calibration_dir.expanduser().resolve()

    from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, ROBOTS

    return HF_LEROBOT_CALIBRATION / ROBOTS / "so_follower"


def calibration_file(args: argparse.Namespace) -> Path:
    return calibration_directory(args) / f"{args.robot_id}.json"


def print_check(
    args: argparse.Namespace,
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> None:
    waypoints = solve_cartesian_waypoints(args, model, IK_READY_POSE)
    if MIN_VISIBLE_JOINTS_PER_WAYPOINT:
        for waypoint in waypoints:
            if waypoint.name in {"start", "return_to_start"}:
                continue
            deltas = {
                name: waypoint.joint_pose[name]
                - IK_READY_POSE[name]
                for name in ARM_JOINTS
            }
            visible = [
                name
                for name, delta in deltas.items()
                if abs(delta) >= VISIBLE_JOINT_DELTA_DEG
            ]
            print(
                f"{waypoint.name} joint deltas, deg: "
                + ", ".join(
                    f"{name}={delta:+.2f}"
                    for name, delta in deltas.items()
                )
                + f"; visibly moving: {visible}"
            )
    for waypoint in waypoints:
        set_mujoco_pose(model, data, waypoint.joint_pose)
    if not np.all(np.isfinite(data.qpos)):
        raise ValueError("MuJoCo produced a non-finite qpos while checking waypoints")

    from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

    print(f"MuJoCo scene: {args.mjcf.resolve()}")
    print(f"MuJoCo joints: {ALL_JOINTS}")
    print(f"LeRobot classes: {SO101Follower.__name__}, {SO101FollowerConfig.__name__}")
    print(
        "Cartesian IK waypoints validated: "
        f"{[waypoint.name for waypoint in waypoints]}"
    )
    print(
        "Maximum IK position error, mm: "
        f"{max(waypoint.position_error_mm for waypoint in waypoints):.6f}"
    )
    path = calibration_file(args)
    print(f"Expected calibration: {path}")
    print(f"Calibration present: {path.is_file()}")
    print("Offline check: PASS")


def confirm_physical_motion(args: argparse.Namespace) -> None:
    maximum_offset_mm = max(
        float(np.linalg.norm(offset_m))
        for _, offset_m in CARTESIAN_OFFSETS_M
    ) * 1000.0
    print("\nPHYSICAL MOTION REQUESTED")
    print(f"Follower port: {args.port}")
    print(f"Calibration: {calibration_file(args)}")
    print("The arm will first move slowly to a centered IK-ready pose.")
    print(
        "The demo will then IK-solve Cartesian offsets up to "
        f"{maximum_offset_mm:.0f} mm from that pose."
    )
    print(
        "After a successful run, the arm will return to its measured starting "
        "pose before torque is disabled."
    )
    print("Clear the workspace, keep access to power, and do not hold the arm.")
    confirmation = input("Type MOVE SO101 to enable torque and start: ")
    if confirmation != "MOVE SO101":
        raise RuntimeError("Motion cancelled; confirmation did not match.")


def make_ready_pose(measured_pose: dict[str, float]) -> dict[str, float]:
    ready_pose = IK_READY_POSE.copy()
    # Never actuate the gripper as part of automatic staging.
    ready_pose["gripper"] = measured_pose["gripper"]
    return ready_pose


def validate_ready_transition(
    args: argparse.Namespace,
    model: mujoco.MjModel,
    measured_pose: dict[str, float],
    ready_pose: dict[str, float],
) -> None:
    measured_values = np.array(
        [measured_pose[name] for name in ALL_JOINTS],
        dtype=float,
    )
    if not np.all(np.isfinite(measured_values)):
        raise ValueError(
            "Measured starting pose contains a non-finite sensor value: "
            f"{measured_pose}"
        )

    # The physical follower's calibrated range can extend beyond the MJCF
    # model's nominal joint range. This pose is an observation, not a generated
    # target, so accept it as the staging start and final return snapshot.
    outside_model = {}
    for name in ARM_JOINTS:
        jid = joint_id(model, name)
        lower_deg, upper_deg = np.rad2deg(model.jnt_range[jid])
        if not lower_deg <= measured_pose[name] <= upper_deg:
            outside_model[name] = {
                "measured_deg": round(measured_pose[name], 2),
                "model_range_deg": [
                    round(float(lower_deg), 2),
                    round(float(upper_deg), 2),
                ],
            }
    if outside_model:
        print(
            "WARNING: Measured starting pose is outside the MuJoCo model range "
            f"for {outside_model}. Accepting it as an observed start/return "
            "pose; generated staging and IK targets remain limit-checked."
        )

    validate_joint_pose(
        model,
        "ik_ready_pose",
        ready_pose,
        args.limit_margin_deg,
    )


def move_hardware_to_pose(
    robot,
    viewer,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    start: dict[str, float],
    target: dict[str, float],
    args: argparse.Namespace,
    *,
    enable_settling_compensation: bool = True,
) -> dict[str, float] | None:
    current = start.copy()
    reference = start.copy()
    settling_offsets = {
        name: 0.0
        for name in ARM_JOINTS
    }
    deadline = time.perf_counter() + args.motion_timeout_seconds
    progress_errors = {
        name: abs(target[name] - current[name])
        for name in ARM_JOINTS
    }
    progress_times = {
        name: time.perf_counter()
        for name in ARM_JOINTS
    }
    next_progress_report = time.perf_counter()

    while True:
        if not viewer.is_running():
            print("Viewer closed; stopping motion.")
            return None
        errors = {
            name: target[name] - current[name]
            for name in ARM_JOINTS
        }
        if all(
            abs(error) <= args.joint_tolerance_deg
            for error in errors.values()
        ):
            break
        if time.perf_counter() >= deadline:
            raise TimeoutError(
                "Physical joint target did not converge before "
                f"{args.motion_timeout_seconds:.2f} seconds.\n"
                f"Target: {target}\n"
                f"Measured: {current}\n"
                f"Errors: {errors}"
            )

        now = time.perf_counter()
        stalled = {}
        for name, error in errors.items():
            absolute_error = abs(error)
            if absolute_error <= args.joint_tolerance_deg:
                progress_errors[name] = absolute_error
                progress_times[name] = now
                continue
            if (
                progress_errors[name] - absolute_error
                >= args.minimum_progress_deg
            ):
                progress_errors[name] = absolute_error
                progress_times[name] = now
            elif now - progress_times[name] >= args.stall_timeout_seconds:
                stalled[name] = {
                    "target_deg": target[name],
                    "measured_deg": current[name],
                    "error_deg": error,
                }
        if stalled:
            raise RuntimeError(
                "Physical motion stalled; torque will be disabled.\n"
                f"Stalled joints: {stalled}\n"
                "Check for a mechanical obstruction, a blinking/dark servo LED, "
                "loose three-wire cabling, and the correct power supply."
            )

        if now >= next_progress_report:
            print(
                "  measured: "
                + ", ".join(
                    f"{name}={current[name]:.1f}°"
                    for name in ARM_JOINTS
                ),
                flush=True,
            )
            active_offsets = {
                name: round(offset, 2)
                for name, offset in settling_offsets.items()
                if abs(offset) >= 0.05
            }
            if active_offsets:
                print(
                    f"  settling offsets: {active_offsets}",
                    flush=True,
                )
            next_progress_report = now + 1.0

        # Advance a slow reference trajectory for every joint at the same time.
        # If a loaded joint lags, the reference can move farther ahead and
        # produce enough position-control effort to overcome gravity. LeRobot's
        # max_relative_target still bounds that tracking lead from the measured
        # pose on every send_action()/sync_write call.
        reference_step = min(
            args.hardware_step_deg,
            args.speed_deg_s / args.fps,
        )
        command = reference.copy()
        for name in ARM_JOINTS:
            next_reference = reference[name] + float(
                np.clip(
                    target[name] - reference[name],
                    -reference_step,
                    reference_step,
                )
            )
            reference[name] = next_reference
            if enable_settling_compensation and math.isclose(
                next_reference,
                target[name],
                abs_tol=1e-9,
            ):
                settling_offsets[name] = float(
                    np.clip(
                        settling_offsets[name]
                        + args.settling_integral_gain
                        * errors[name]
                        / args.fps,
                        -args.max_settling_offset_deg,
                        args.max_settling_offset_deg,
                    )
                )
            else:
                settling_offsets[name] = 0.0
            command[name] = (
                next_reference
                + settling_offsets[name]
            )
        command["gripper"] = current["gripper"]
        reference["gripper"] = current["gripper"]

        tick = time.perf_counter()
        robot.send_action(pose_to_action(command))
        current = observation_to_pose(robot.get_observation())
        set_mujoco_pose(model, data, current)
        viewer.sync()
        sleep_to_rate(tick, args.fps)

    hold_end = time.perf_counter() + args.hold_seconds
    while time.perf_counter() < hold_end:
        if not viewer.is_running():
            print("Viewer closed; stopping motion.")
            return None
        tick = time.perf_counter()
        current = observation_to_pose(robot.get_observation())
        set_mujoco_pose(model, data, current)
        viewer.sync()
        sleep_to_rate(tick, args.fps)
    return current


def run_hardware(
    args: argparse.Namespace,
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> None:
    from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

    calibration_path = calibration_file(args)
    if not calibration_path.is_file():
        raise FileNotFoundError(
            f"Calibration file not found: {calibration_path}\n"
            "Calibrate the follower first; this demo will not start calibration automatically."
        )

    confirm_physical_motion(args)
    config = SO101FollowerConfig(
        port=args.port,
        id=args.robot_id,
        calibration_dir=calibration_directory(args),
        disable_torque_on_disconnect=True,
        max_relative_target=args.max_relative_target,
        use_degrees=True,
    )
    robot = SO101Follower(config)
    connected = False

    try:
        robot.connect(calibrate=False)
        connected = True
        if not robot.is_calibrated:
            raise RuntimeError(
                "Follower calibration does not match the connected motors. "
                "Stopping without commanding motion."
            )

        measured_storage_pose = observation_to_pose(robot.get_observation())
        ready_target = make_ready_pose(measured_storage_pose)
        print(f"Measured storage/start pose: {measured_storage_pose}")
        print(f"IK-ready staging target: {ready_target}")
        validate_ready_transition(
            args,
            model,
            measured_storage_pose,
            ready_target,
        )
        # Prove that the nominal ready pose has valid IK waypoints before the
        # first staging command is sent.
        solve_cartesian_waypoints(args, model, ready_target)

        set_mujoco_pose(model, data, measured_storage_pose)
        with mujoco.viewer.launch_passive(model, data) as viewer:
            configure_camera(viewer)
            print("Staging slowly to the centered IK-ready pose.")
            current = move_hardware_to_pose(
                robot,
                viewer,
                model,
                data,
                measured_storage_pose,
                ready_target,
                args,
            )
            if current is None:
                return

            validate_joint_pose(
                model,
                "measured_ik_ready_pose",
                current,
                args.limit_margin_deg,
            )
            if args.stage_only:
                print(f"Stage-only target reached: {current}")
            else:
                waypoints = solve_cartesian_waypoints(args, model, current)
                print(f"Measured IK-ready pose: {current}")

                for waypoint in waypoints:
                    print(
                        f"Moving to Cartesian waypoint {waypoint.name}, "
                        f"xyz={waypoint.target_xyz_m}, "
                        f"IK error={waypoint.position_error_mm:.4f} mm"
                    )
                    segment_start = observation_to_pose(robot.get_observation())
                    current = move_hardware_to_pose(
                        robot,
                        viewer,
                        model,
                        data,
                        segment_start,
                        waypoint.joint_pose,
                        args,
                    )
                    if current is None:
                        return

            print(
                "Returning to the measured starting/folded pose before "
                "disabling torque."
            )
            fold_start = observation_to_pose(robot.get_observation())
            current = move_hardware_to_pose(
                robot,
                viewer,
                model,
                data,
                fold_start,
                measured_storage_pose,
                args,
                enable_settling_compensation=False,
            )
            if current is None:
                return
            print(f"Measured starting/folded pose restored: {current}")

        print(f"Final measured pose before torque disable: {current}")
    finally:
        if connected:
            robot.disconnect()
            print("Follower disconnected; torque disabled.")


def main() -> int:
    args = parse_args()
    validate_args(args)
    model, data = load_mujoco(args)

    if args.check:
        print_check(args, model, data)
        return 0

    require_mjpython_on_macos()
    if args.execute:
        run_hardware(args, model, data)
    else:
        run_preview(args, model, data)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nStopped by user.", file=sys.stderr)
        raise SystemExit(130)
