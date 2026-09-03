"""SO-101 leader input and jump-free follower pickup coordination."""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from enum import Enum
from pathlib import Path
from typing import Callable, Mapping

from ..models import ALL_JOINT_NAMES, ARM_JOINT_NAMES


SKELETON_FRAME_NAMES: Mapping[str, str] = {
    "base": "base_link",
    "shoulder": "shoulder_link",
    "upper_arm": "upper_arm_link",
    "lower_arm": "lower_arm_link",
    "wrist": "wrist_link",
    "gripper_root": "gripper_link",
    "fixed_jaw": "gripper_frame_link",
    "gripper_hinge": "moving_jaw_so101_v1_link",
}

SKELETON_SEGMENTS: tuple[tuple[str, str], ...] = (
    ("base", "shoulder"),
    ("shoulder", "upper_arm"),
    ("upper_arm", "lower_arm"),
    ("lower_arm", "wrist"),
    ("wrist", "gripper_root"),
    ("gripper_root", "fixed_jaw"),
    ("gripper_root", "gripper_hinge"),
    ("gripper_hinge", "moving_jaw"),
)

SKELETON_JOINT_POINTS: Mapping[str, str] = {
    "shoulder_pan": "shoulder",
    "shoulder_lift": "upper_arm",
    "elbow_flex": "lower_arm",
    "wrist_flex": "wrist",
    "wrist_roll": "gripper_root",
    "gripper": "gripper_hinge",
}

SKELETON_VECTOR_POINTS: Mapping[str, str] = {
    **SKELETON_JOINT_POINTS,
    "gripper": "moving_jaw",
}

SKELETON_HELPER_POINTS: tuple[str, ...] = (
    "base",
    "fixed_jaw",
    "moving_jaw",
)


class ControlSource(str, Enum):
    KEYBOARD = "keyboard"
    LEADER = "leader"


def normalized_leader_pose(action: Mapping[str, float]) -> dict[str, float]:
    """Normalize the official LeRobot ``SOLeader.get_action`` result."""

    pose = {
        str(key).removesuffix(".pos"): float(value)
        for key, value in action.items()
        if str(key).endswith(".pos")
    }
    missing = sorted(set(ALL_JOINT_NAMES) - set(pose))
    if missing:
        raise ValueError(f"leader action is missing joints: {missing}")
    result = {name: pose[name] for name in ALL_JOINT_NAMES}
    if not all(math.isfinite(value) for value in result.values()):
        raise ValueError("leader action contains a non-finite position")
    return result


def leader_alignment_errors(
    leader: Mapping[str, float],
    follower: Mapping[str, float],
    *,
    include_gripper: bool,
) -> dict[str, float]:
    names = (*ARM_JOINT_NAMES, "gripper") if include_gripper else ARM_JOINT_NAMES
    return {name: float(leader[name]) - float(follower[name]) for name in names}


def leader_is_aligned(
    errors: Mapping[str, float],
    *,
    arm_tolerance_deg: float,
    gripper_tolerance_units: float,
) -> bool:
    return all(
        abs(float(error))
        <= (gripper_tolerance_units if name == "gripper" else arm_tolerance_deg)
        for name, error in errors.items()
    )


def arm_pose_skeleton(planner, pose: Mapping[str, float]) -> dict[str, object]:
    """Return a small FK-derived line/sphere model for browser rendering.

    Every real point comes from one official LeRobot-backed FK update. The
    fixed jaw terminates at the URDF's fixed ``gripper_frame_link`` while the
    moving jaw extends from its real revolute-link frame, so both fingers are
    visible without mirroring geometry or introducing an invented joint.
    """

    missing = sorted(set(ALL_JOINT_NAMES) - set(pose))
    if missing:
        raise ValueError(f"skeleton pose is missing joints: {missing}")
    transforms = planner.forward_frames_with_gripper(
        pose,
        tuple(SKELETON_FRAME_NAMES.values()),
    )
    points: dict[str, list[float]] = {}
    for point_name, frame_name in SKELETON_FRAME_NAMES.items():
        transform = transforms[frame_name]
        xyz = [float(value) for value in transform[:3, 3]]
        if not all(math.isfinite(value) for value in xyz):
            raise ValueError(f"non-finite FK point for {frame_name}")
        points[point_name] = xyz
        if point_name == "gripper_hinge":
            # The mesh extends primarily along local -Y from its revolute
            # pivot. Use a representative jaw-tip point so opening is visible.
            jaw_tip = transform[:3, :3] @ [0.0, -0.065, 0.0] + transform[:3, 3]
            points["moving_jaw"] = [float(value) for value in jaw_tip]
    return {
        "points": points,
        "segments": [list(segment) for segment in SKELETON_SEGMENTS],
        "joint_points": dict(SKELETON_JOINT_POINTS),
        "vector_points": dict(SKELETON_VECTOR_POINTS),
        "helper_points": list(SKELETON_HELPER_POINTS),
        "jaw_position": float(pose["gripper"]),
    }


class LeaderArmReader:
    """Background owner around the official LeRobot leader object.

    The leader serial read is intentionally independent from follower motor,
    telemetry, camera, and browser work.  Consumers only copy the newest
    sample, so a slow UI frame cannot lower the leader polling cadence.
    """

    def __init__(self, factory: Callable[[], object], *, poll_rate_hz: float = 260.0) -> None:
        if not math.isfinite(float(poll_rate_hz)) or float(poll_rate_hz) < 240.0:
            raise ValueError("leader poll_rate_hz must be finite and at least 240 Hz")
        self._factory = factory
        self._poll_rate_hz = float(poll_rate_hz)
        self._leader = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._latest_pose: dict[str, float] | None = None
        self._latest_sample_ns: int | None = None
        self._sample_times_ns: deque[int] = deque(maxlen=512)
        self._read_error: str | None = None

    @property
    def connected(self) -> bool:
        with self._lock:
            return self._leader is not None

    def connect(self) -> None:
        with self._lock:
            if self._leader is not None:
                return
            leader = self._factory()
            leader.connect(calibrate=False)
            try:
                pose = normalized_leader_pose(leader.get_action())
            except BaseException:
                leader.disconnect()
                raise
            self._leader = leader
            sampled_ns = time.monotonic_ns()
            self._latest_pose = pose
            self._latest_sample_ns = sampled_ns
            self._sample_times_ns.append(sampled_ns)
            self._read_error = None
            self._stop.clear()
            self._thread = threading.Thread(
                target=self._poll_loop,
                name="so101-leader-poll",
                daemon=True,
            )
            self._thread.start()

    def _poll_loop(self) -> None:
        period_s = 1.0 / self._poll_rate_hz
        next_sample = time.monotonic() + period_s
        while not self._stop.is_set():
            remaining = next_sample - time.monotonic()
            if remaining > 0.0 and self._stop.wait(remaining):
                return
            with self._lock:
                leader = self._leader
            if leader is None:
                return
            try:
                pose = normalized_leader_pose(leader.get_action())
                sampled_ns = time.monotonic_ns()
                with self._lock:
                    self._latest_pose = pose
                    self._latest_sample_ns = sampled_ns
                    self._sample_times_ns.append(sampled_ns)
                    self._read_error = None
            except Exception as exc:
                with self._lock:
                    self._read_error = f"{type(exc).__name__}: {exc}"
            # Avoid accumulating a large catch-up burst if serial I/O takes
            # longer than the requested polling period.
            next_sample = max(next_sample + period_s, time.monotonic())

    def read_pose(self) -> dict[str, float]:
        with self._lock:
            if self._leader is None:
                raise RuntimeError("leader arm is not connected")
            if self._latest_pose is None or self._latest_sample_ns is None:
                raise RuntimeError(self._read_error or "leader has not produced a pose")
            age_s = (time.monotonic_ns() - self._latest_sample_ns) / 1e9
            if age_s > 0.25:
                raise RuntimeError(
                    f"leader sample is stale ({age_s * 1000.0:.0f} ms): "
                    f"{self._read_error or 'poller is not advancing'}"
                )
            return dict(self._latest_pose)

    def polling_stats(self) -> dict[str, float | int | str | None]:
        with self._lock:
            times = tuple(self._sample_times_ns)
            latest = self._latest_sample_ns
            error = self._read_error
        actual_hz = 0.0
        if len(times) >= 2 and times[-1] > times[0]:
            actual_hz = (len(times) - 1) * 1e9 / (times[-1] - times[0])
        return {
            "target_hz": self._poll_rate_hz,
            "actual_hz": actual_hz,
            "sample_age_ms": None if latest is None else (time.monotonic_ns() - latest) / 1e6,
            "samples": len(times),
            "error": error,
        }

    def close(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        with self._lock:
            leader, self._leader = self._leader, None
            self._thread = None
            if leader is not None:
                leader.disconnect()


def make_official_leader_factory(
    *, port: str, robot_id: str, calibration_dir: Path
) -> Callable[[], object]:
    """Build the official LeRobot SO-101 leader lazily."""

    def factory():
        from lerobot.teleoperators.so_leader import SOLeader, SOLeaderTeleopConfig

        return SOLeader(
            SOLeaderTeleopConfig(
                port=port,
                id=robot_id,
                calibration_dir=calibration_dir,
                use_degrees=True,
            )
        )

    return factory
