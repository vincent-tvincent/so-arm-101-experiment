"""Semantic SO-101 pose constraints resolved through official LeRobot IK."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Sequence

import numpy as np

from lerobot.utils.rotation import Rotation

from ..kinematics import ARM_JOINTS, IKOptions, IKPlanningError, SO101MotionPlanner
from ..models import CartesianTarget
from .frames import (
    camera_plane_error_rad,
    camera_plane_rotation,
    gripper_to_tool_rotation,
    quaternion_xyzw_to_rotation,
    rotation_to_quaternion_xyzw,
    semantic_from_tool_rotation,
    tool_rotation_from_semantic,
    tool_to_gripper_rotation,
    wrap_angle_rad,
)
from .models import InteractiveTarget, OrientationMode, ResolvedPose


def _angular_distance(first: float, second: float) -> float:
    return abs(wrap_angle_rad(first - second))


def _rotation_error(first: np.ndarray, second: np.ndarray) -> float:
    relative = first.T @ second
    cosine = float(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))
    return math.acos(cosine)


@dataclass(frozen=True, slots=True)
class SemanticIKConfig:
    coarse_free_angle_samples: int = 12
    refinement_levels: int = 2
    # LeRobot's numerical IK uses this as a relative objective weight, not a
    # hard orientation constraint.  At 0.05, a 1.3 mm lateral jog from a
    # measured camera-mounted wrist pose could stall just outside the 0.5 mm
    # position tolerance despite a sub-degree orientation residual.  The
    # explicit semantic tolerance below remains the hard orientation check.
    orientation_weight: float = 0.02
    position_tolerance_m: float = 0.0005
    semantic_tolerance_rad: float = math.radians(2.0)
    max_iterations: int = 40
    # Interactive jogging needs useful travel near the SO-101 wrist's narrow
    # +/-95 degree range. Absolute URDF limits and the camera boundary remain
    # hard gates; the generic offline planner keeps its conservative 5 degrees.
    joint_limit_margin_deg: float = 1.0
    max_joint_travel_deg: float | None = 20.0
    wrist_roll_travel_weight: float = 1.5

    def __post_init__(self) -> None:
        if self.coarse_free_angle_samples < 4:
            raise ValueError("coarse_free_angle_samples must be at least 4")
        if self.refinement_levels < 0:
            raise ValueError("refinement_levels cannot be negative")
        for name in (
            "orientation_weight",
            "position_tolerance_m",
            "semantic_tolerance_rad",
            "wrist_roll_travel_weight",
        ):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be positive and finite")
        if self.max_iterations < 1:
            raise ValueError("max_iterations must be positive")
        if not math.isfinite(self.joint_limit_margin_deg) or self.joint_limit_margin_deg < 0.0:
            raise ValueError("joint_limit_margin_deg must be finite and non-negative")
        if self.max_joint_travel_deg is not None and (
            not math.isfinite(self.max_joint_travel_deg)
            or self.max_joint_travel_deg <= 0.0
        ):
            raise ValueError("max_joint_travel_deg must be positive and finite")


class SemanticIKResolver:
    """Adapt semantic orientation modes to :class:`SO101MotionPlanner`.

    This class searches only the task's one free orientation angle.  Every
    candidate still calls ``SO101MotionPlanner.solve_target()``, which in turn
    delegates all numerical FK/IK updates to LeRobot ``RobotKinematics``.
    """

    def __init__(
        self,
        planner: SO101MotionPlanner,
        *,
        config: SemanticIKConfig | None = None,
        camera_rotation_GK: Sequence[Sequence[float]] | None = None,
    ) -> None:
        self.planner = planner
        self.config = config or SemanticIKConfig()
        self.camera_rotation_GK = (
            None
            if camera_rotation_GK is None
            else np.asarray(camera_rotation_GK, dtype=float)
        )
        if self.camera_rotation_GK is not None:
            if self.camera_rotation_GK.shape != (3, 3):
                raise ValueError("camera_rotation_GK must be 3x3")
            if not np.allclose(
                self.camera_rotation_GK.T @ self.camera_rotation_GK,
                np.eye(3),
                atol=1e-7,
            ) or not math.isclose(
                float(np.linalg.det(self.camera_rotation_GK)), 1.0, abs_tol=1e-7
            ):
                raise ValueError("camera_rotation_GK must be a proper rotation")

    def _ik_options(
        self,
        *,
        orientation: bool,
        locked_joint_positions_deg: Mapping[str, float] | None = None,
    ) -> IKOptions:
        return IKOptions(
            max_iterations=self.config.max_iterations,
            position_tolerance_m=self.config.position_tolerance_m,
            orientation_weight=self.config.orientation_weight if orientation else 0.0,
            orientation_tolerance_rad=(
                self.config.semantic_tolerance_rad if orientation else None
            ),
            joint_limit_margin_deg=self.config.joint_limit_margin_deg,
            max_joint_travel_deg=self.config.max_joint_travel_deg,
            locked_joint_positions_deg=locked_joint_positions_deg,
            # A leader can legitimately leave the follower inside the nominal
            # generated-target margin while still remaining within the URDF
            # mechanical limits.  Permit an interactive IK step to stay level
            # with or move back out of that margin, never farther into it.
            allow_joint_margin_escape_from_seed=True,
        )

    def latch_from_measured(
        self,
        joint_positions_deg: Sequence[float] | Mapping[str, float],
        *,
        jaw_position: float | None = None,
        orientation_mode: OrientationMode = OrientationMode.ELEVATION_ROLL,
        previous_azimuth_rad: float = 0.0,
    ) -> InteractiveTarget:
        pose = self.planner.forward(joint_positions_deg)
        tool_rotation = gripper_to_tool_rotation(pose[:3, :3])
        elevation, roll, azimuth = semantic_from_tool_rotation(
            tool_rotation,
            previous_azimuth_rad=previous_azimuth_rad,
        )
        if jaw_position is None:
            if isinstance(joint_positions_deg, Mapping) and "gripper" in joint_positions_deg:
                jaw_position = float(joint_positions_deg["gripper"])
            elif not isinstance(joint_positions_deg, Mapping) and len(joint_positions_deg) == 6:
                jaw_position = float(joint_positions_deg[5])
            else:
                jaw_position = 0.0
        camera_sign: int | None = None
        preferred_yaw: float | None = None
        if self.camera_rotation_GK is not None:
            _, camera_sign = camera_plane_error_rad(
                pose[:3, :3], self.camera_rotation_GK
            )
            camera_world = pose[:3, :3] @ self.camera_rotation_GK
            preferred_yaw = math.atan2(
                float(camera_world[1, 0]), float(camera_world[0, 0])
            )
        return InteractiveTarget(
            position_W_m=tuple(float(value) for value in pose[:3, 3]),
            orientation_mode=orientation_mode,
            orientation_quaternion_xyzw=rotation_to_quaternion_xyzw(pose[:3, :3]),
            elevation_rad=elevation,
            tool_roll_rad=roll,
            free_azimuth_rad=azimuth,
            jaw_position=float(jaw_position),
            camera_normal_sign=camera_sign,
            preferred_camera_in_plane_yaw_rad=preferred_yaw,
        )

    def _solve_rotation(
        self,
        target: InteractiveTarget,
        seed: Sequence[float] | Mapping[str, float],
        gripper_rotation_WG: np.ndarray | None,
        locked_joint_positions_deg: Mapping[str, float] | None = None,
    ):
        rotation_rotvec = (
            None
            if gripper_rotation_WG is None
            else tuple(
                float(value)
                for value in Rotation.from_matrix(gripper_rotation_WG).as_rotvec()
            )
        )
        return self.planner.solve_target(
            CartesianTarget(
                position_m=target.position_W_m,
                orientation_rotvec_rad=rotation_rotvec,
                gripper_position=target.jaw_position,
                name="interactive_jog",
            ),
            seed_joint_positions_deg=seed,
            seed_gripper_position=target.jaw_position,
            options=self._ik_options(
                orientation=gripper_rotation_WG is not None,
                locked_joint_positions_deg=locked_joint_positions_deg,
            ),
        )

    def _score(
        self,
        joints: Mapping[str, float],
        seed: Sequence[float] | Mapping[str, float],
        semantic_error_rad: float,
    ) -> float:
        if isinstance(seed, Mapping):
            seed_values = {name: float(seed[name]) for name in ARM_JOINTS}
        else:
            seed_values = {
                name: float(seed[index]) for index, name in enumerate(ARM_JOINTS)
            }
        travel = 0.0
        for name in ARM_JOINTS:
            weight = self.config.wrist_roll_travel_weight if name == "wrist_roll" else 1.0
            travel += weight * abs(float(joints[name]) - seed_values[name])
        return travel + math.degrees(semantic_error_rad) * 10.0

    def _resolved(
        self,
        target: InteractiveTarget,
        waypoint,
        *,
        chosen_free_angle_rad: float | None,
        semantic_error_rad: float | None,
    ) -> ResolvedPose:
        joints = dict(waypoint.joint_positions_deg)
        achieved = self.planner.forward(
            [*(joints[name] for name in ARM_JOINTS), target.jaw_position]
        )
        return ResolvedPose(
            target=target,
            joint_positions_deg=joints,
            achieved_position_W_m=tuple(float(value) for value in achieved[:3, 3]),
            achieved_orientation_quaternion_xyzw=rotation_to_quaternion_xyzw(
                achieved[:3, :3]
            ),
            position_error_m=float(
                np.linalg.norm(achieved[:3, 3] - np.asarray(target.position_W_m))
            ),
            semantic_error_rad=semantic_error_rad,
            chosen_free_angle_rad=chosen_free_angle_rad,
            ik_iterations=int(waypoint.ik_iterations),
        )

    def _initial_angles(self, preferred: float) -> list[float]:
        step = 2.0 * math.pi / self.config.coarse_free_angle_samples
        ordered = [wrap_angle_rad(preferred)]
        for offset in range(1, self.config.coarse_free_angle_samples):
            direction = 1 if offset % 2 else -1
            distance = (offset + 1) // 2
            ordered.append(wrap_angle_rad(preferred + direction * distance * step))
        deduplicated: list[float] = []
        for angle in ordered:
            if not any(_angular_distance(angle, existing) < 1e-10 for existing in deduplicated):
                deduplicated.append(angle)
        return deduplicated

    def _search_free_angle(
        self,
        target: InteractiveTarget,
        seed: Sequence[float] | Mapping[str, float],
        *,
        camera_plane: bool,
        locked_joint_positions_deg: Mapping[str, float] | None = None,
    ) -> ResolvedPose:
        preferred = (
            target.preferred_camera_in_plane_yaw_rad
            if camera_plane
            else target.free_azimuth_rad
        )
        if preferred is None:
            preferred = 0.0
        angles = self._initial_angles(float(preferred))
        coarse_step = 2.0 * math.pi / self.config.coarse_free_angle_samples
        tried: list[float] = []
        best: tuple[float, ResolvedPose] | None = None
        errors: list[str] = []

        for level in range(self.config.refinement_levels + 1):
            current_angles = angles
            angles = []
            for angle in current_angles:
                if any(_angular_distance(angle, existing) < 1e-10 for existing in tried):
                    continue
                tried.append(angle)
                if camera_plane:
                    if self.camera_rotation_GK is None:
                        raise IKPlanningError(
                            "camera-plane IK requires a calibrated camera_rotation_GK"
                        )
                    if target.camera_normal_sign not in (-1, 1):
                        raise IKPlanningError(
                            "camera-plane IK requires camera_normal_sign=-1 or +1"
                        )
                    desired_camera = camera_plane_rotation(
                        target.camera_normal_sign, angle
                    )
                    desired_gripper = desired_camera @ self.camera_rotation_GK.T
                else:
                    desired_tool = tool_rotation_from_semantic(
                        target.elevation_rad,
                        target.tool_roll_rad,
                        angle,
                    )
                    desired_gripper = tool_to_gripper_rotation(desired_tool)
                try:
                    waypoint = self._solve_rotation(
                        target,
                        seed,
                        desired_gripper,
                        locked_joint_positions_deg,
                    )
                    achieved = self.planner.forward(
                        [
                            *(waypoint.joint_positions_deg[name] for name in ARM_JOINTS),
                            target.jaw_position,
                        ]
                    )
                    if camera_plane:
                        plane_error, branch = camera_plane_error_rad(
                            achieved[:3, :3], self.camera_rotation_GK
                        )
                        semantic_error = plane_error
                        if branch != target.camera_normal_sign:
                            semantic_error = math.pi
                    else:
                        achieved_tool = gripper_to_tool_rotation(achieved[:3, :3])
                        achieved_elevation, achieved_roll, _ = semantic_from_tool_rotation(
                            achieved_tool,
                            previous_azimuth_rad=angle,
                        )
                        semantic_error = max(
                            abs(achieved_elevation - target.elevation_rad),
                            _angular_distance(achieved_roll, target.tool_roll_rad),
                        )
                    if semantic_error > self.config.semantic_tolerance_rad:
                        errors.append(
                            f"angle={math.degrees(angle):.1f} deg residual="
                            f"{math.degrees(semantic_error):.3f} deg"
                        )
                        continue
                    resolved = self._resolved(
                        target,
                        waypoint,
                        chosen_free_angle_rad=angle,
                        semantic_error_rad=semantic_error,
                    )
                    # Interactive jogging normally keeps the previously
                    # accepted free angle.  If that preferred branch remains
                    # valid, use it immediately instead of evaluating eleven
                    # unrelated branches on every 20 Hz tick.  The bounded
                    # search below remains the fallback near singularities or
                    # joint limits.
                    if level == 0 and len(tried) == 1:
                        return resolved
                    score = self._score(
                        waypoint.joint_positions_deg, seed, semantic_error
                    )
                    if best is None or score < best[0]:
                        best = (score, resolved)
                except (IKPlanningError, ValueError) as exc:
                    lines = [line.strip() for line in str(exc).splitlines() if line.strip()]
                    # The first line is often only "failed validation"; retain
                    # the first concrete joint/range detail so the runtime
                    # diagnostic identifies what actually blocked the jog.
                    errors.append(" ".join(lines[:2]))
            if best is not None and level < self.config.refinement_levels:
                width = coarse_step / (2.0 ** (level + 1))
                center = best[1].chosen_free_angle_rad
                assert center is not None
                angles = [
                    wrap_angle_rad(center - width),
                    wrap_angle_rad(center + width),
                ]
            elif best is None and level < self.config.refinement_levels:
                break

        if best is None:
            mode = "camera-plane" if camera_plane else "elevation/roll"
            detail = "; ".join(errors[-3:])
            raise IKPlanningError(
                f"No {mode} IK candidate passed {len(tried)} bounded free-angle "
                f"evaluations" + (f": {detail}" if detail else "")
            )
        return best[1]

    def resolve(
        self,
        target: InteractiveTarget,
        *,
        seed_joint_positions_deg: Sequence[float] | Mapping[str, float],
        locked_joint_positions_deg: Mapping[str, float] | None = None,
    ) -> ResolvedPose:
        mode = target.orientation_mode
        if mode is OrientationMode.POSITION_ONLY:
            waypoint = self._solve_rotation(
                target,
                seed_joint_positions_deg,
                None,
                locked_joint_positions_deg,
            )
            return self._resolved(
                target,
                waypoint,
                chosen_free_angle_rad=None,
                semantic_error_rad=None,
            )
        if mode is OrientationMode.ELEVATION_ROLL:
            return self._search_free_angle(
                target,
                seed_joint_positions_deg,
                camera_plane=False,
                locked_joint_positions_deg=locked_joint_positions_deg,
            )
        if mode is OrientationMode.CAMERA_PLANE_LOCKED:
            return self._search_free_angle(
                target,
                seed_joint_positions_deg,
                camera_plane=True,
                locked_joint_positions_deg=locked_joint_positions_deg,
            )
        desired_gripper = quaternion_xyzw_to_rotation(
            target.orientation_quaternion_xyzw
        )
        waypoint = self._solve_rotation(
            target,
            seed_joint_positions_deg,
            desired_gripper,
            locked_joint_positions_deg,
        )
        achieved = self.planner.forward(
            [
                *(waypoint.joint_positions_deg[name] for name in ARM_JOINTS),
                target.jaw_position,
            ]
        )
        semantic_error = _rotation_error(desired_gripper, achieved[:3, :3])
        if semantic_error > self.config.semantic_tolerance_rad:
            raise IKPlanningError(
                "Straight-down locked IK exceeded orientation tolerance: "
                f"{math.degrees(semantic_error):.3f} deg"
            )
        return self._resolved(
            target,
            waypoint,
            chosen_free_angle_rad=None,
            semantic_error_rad=semantic_error,
        )
