"""LeRobot-backed Cartesian planning for the SO-101.

This module deliberately delegates FK and IK to LeRobot's public
``RobotKinematics`` class.  It adds iteration-to-tolerance, validation, and
conversion of solved Cartesian waypoints into a backend-neutral trajectory.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, replace as dataclass_replace
from pathlib import Path
from types import MappingProxyType
from typing import Mapping, Sequence
from xml.etree import ElementTree

import numpy as np

from lerobot.model import RobotKinematics
from lerobot.utils.rotation import Rotation

from .models import CartesianTarget, MotionLimits, MotionPlan, WaypointResult
from .trajectory import generate_joint_trajectory


ARM_JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
)
GRIPPER = "gripper"


class IKPlanningError(RuntimeError):
    """Raised when an end-effector target cannot produce a validated solution."""


@dataclass(frozen=True)
class IKOptions:
    """Numerical IK and generated-target validation options.

    ``joint_limit_margin_deg`` applies only to generated IK targets. Cartesian
    planning requires an in-model start by default because LeRobot's numerical
    solver can jump away from an out-of-model seed. Set
    ``require_start_within_model_limits=False`` only for offline investigation,
    never as a substitute for verifying wrist-camera clearance.
    """

    max_iterations: int = 40
    position_tolerance_m: float = 0.0005
    orientation_weight: float = 0.0
    orientation_tolerance_rad: float | None = None
    joint_limit_margin_deg: float = 5.0
    max_joint_travel_deg: float | None = None
    require_start_within_model_limits: bool = True
    locked_joint_positions_deg: Mapping[str, float] | None = None
    allow_joint_margin_escape_from_seed: bool = False

    def __post_init__(self) -> None:
        if self.max_iterations < 1:
            raise ValueError("max_iterations must be at least 1")
        if self.position_tolerance_m <= 0:
            raise ValueError("position_tolerance_m must be positive")
        if self.orientation_weight < 0:
            raise ValueError("orientation_weight cannot be negative")
        if (
            self.orientation_tolerance_rad is not None
            and self.orientation_tolerance_rad <= 0
        ):
            raise ValueError("orientation_tolerance_rad must be positive")
        if self.joint_limit_margin_deg < 0:
            raise ValueError("joint_limit_margin_deg cannot be negative")
        if self.max_joint_travel_deg is not None and self.max_joint_travel_deg <= 0:
            raise ValueError("max_joint_travel_deg must be positive")
        if self.locked_joint_positions_deg is not None:
            unexpected = set(self.locked_joint_positions_deg) - set(ARM_JOINTS)
            if unexpected:
                raise ValueError(
                    "locked_joint_positions_deg contains unknown joints: "
                    f"{sorted(unexpected)}"
                )
            locked = {
                name: float(value)
                for name, value in self.locked_joint_positions_deg.items()
            }
            if any(not np.isfinite(value) for value in locked.values()):
                raise ValueError("locked joint positions must be finite")
            object.__setattr__(
                self,
                "locked_joint_positions_deg",
                MappingProxyType(locked),
            )


def _rotation_error_rad(target: np.ndarray, actual: np.ndarray) -> float:
    relative = target.T @ actual
    cosine = float(np.clip((np.trace(relative) - 1.0) / 2.0, -1.0, 1.0))
    return float(np.arccos(cosine))


def _as_finite_vector(
    values: Sequence[float],
    *,
    length: int,
    name: str,
) -> np.ndarray:
    result = np.asarray(values, dtype=float)
    if result.shape != (length,):
        raise ValueError(f"{name} must contain exactly {length} values")
    if not np.all(np.isfinite(result)):
        raise ValueError(f"{name} must contain only finite values")
    return result


def _as_joint_vector(
    values: Sequence[float] | Mapping[str, float],
    *,
    joint_names: Sequence[str],
    name: str,
) -> np.ndarray:
    if not isinstance(values, Mapping):
        return _as_finite_vector(
            values,
            length=len(joint_names),
            name=name,
        )

    allowed = {*joint_names, GRIPPER}
    missing = set(joint_names) - set(values)
    extra = set(values) - allowed
    if missing or extra:
        raise ValueError(
            f"{name} has invalid joint names: missing={sorted(missing)}, "
            f"unexpected={sorted(extra)}"
        )
    return _as_finite_vector(
        [values[joint_name] for joint_name in joint_names],
        length=len(joint_names),
        name=name,
    )


def _resolve_gripper_position(
    joint_values: Sequence[float] | Mapping[str, float],
    explicit_gripper_position: float | None,
    *,
    field_name: str,
) -> float:
    value = explicit_gripper_position
    if value is None and isinstance(joint_values, Mapping):
        value = joint_values.get(GRIPPER)
    if value is None:
        value = 0.0
    result = float(value)
    if not np.isfinite(result):
        raise ValueError(f"{field_name} must be finite")
    if not 0.0 <= result <= 100.0:
        raise ValueError(f"{field_name} must be within [0, 100]")
    return result


class SO101MotionPlanner:
    """Plan point-to-point and multi-waypoint SO-101 Cartesian motion."""

    def __init__(
        self,
        urdf_path: str | Path,
        *,
        target_frame_name: str = "gripper_frame_link",
        joint_names: Sequence[str] = ARM_JOINTS,
    ) -> None:
        self.urdf_path = Path(urdf_path).expanduser().resolve()
        if not self.urdf_path.is_file():
            raise FileNotFoundError(f"URDF not found: {self.urdf_path}")

        self.target_frame_name = target_frame_name
        self.joint_names = tuple(joint_names)
        if self.joint_names != ARM_JOINTS:
            raise ValueError(
                "SO101MotionPlanner currently requires the standard ordered "
                f"arm joints {ARM_JOINTS}"
            )

        self._kinematics = RobotKinematics(
            urdf_path=str(self.urdf_path),
            target_frame_name=self.target_frame_name,
            joint_names=list(self.joint_names),
        )
        self._frame_kinematics: dict[str, RobotKinematics] = {
            self.target_frame_name: self._kinematics
        }
        self._full_kinematics: RobotKinematics | None = None
        self._joint_limits_deg = self._read_urdf_joint_limits()
        self._gripper_limit_deg = self._read_urdf_limit_deg(GRIPPER)

    def _read_urdf_limit_deg(self, joint_name: str) -> tuple[float, float]:
        root = ElementTree.parse(self.urdf_path).getroot()
        joint = next(
            (item for item in root.findall("joint") if item.attrib.get("name") == joint_name),
            None,
        )
        if joint is None:
            raise ValueError(f"URDF is missing joint {joint_name!r}")
        limit = joint.find("limit")
        if limit is None or "lower" not in limit.attrib or "upper" not in limit.attrib:
            raise ValueError(f"URDF joint {joint_name!r} has no finite position limits")
        lower, upper = np.rad2deg(
            [float(limit.attrib["lower"]), float(limit.attrib["upper"])]
        )
        return float(lower), float(upper)

    def _read_urdf_joint_limits(self) -> dict[str, tuple[float, float]]:
        root = ElementTree.parse(self.urdf_path).getroot()
        limits: dict[str, tuple[float, float]] = {}
        for joint in root.findall("joint"):
            name = joint.attrib.get("name")
            if name not in self.joint_names:
                continue
            limit = joint.find("limit")
            if limit is None or "lower" not in limit.attrib or "upper" not in limit.attrib:
                raise ValueError(f"URDF joint {name!r} has no finite position limits")
            lower, upper = np.rad2deg(
                [
                    float(limit.attrib["lower"]),
                    float(limit.attrib["upper"]),
                ]
            )
            limits[name] = (float(lower), float(upper))

        missing = set(self.joint_names) - set(limits)
        if missing:
            raise ValueError(f"URDF is missing limits for joints: {sorted(missing)}")
        return limits

    @property
    def joint_limits_deg(self) -> Mapping[str, tuple[float, float]]:
        return self._joint_limits_deg.copy()

    def _forward_values(
        self,
        joint_positions_deg: Sequence[float] | Mapping[str, float],
    ) -> np.ndarray:
        if isinstance(joint_positions_deg, Mapping):
            arm = _as_joint_vector(
                joint_positions_deg,
                joint_names=self.joint_names,
                name="joint_positions_deg",
            )
            if GRIPPER in joint_positions_deg:
                values = np.concatenate(
                    [
                        arm,
                        np.array(
                            [
                                _resolve_gripper_position(
                                    joint_positions_deg,
                                    None,
                                    field_name="gripper_position",
                                )
                            ]
                        ),
                    ]
                )
            else:
                values = arm
        else:
            values = np.asarray(joint_positions_deg, dtype=float)
        if values.shape not in {(5,), (6,)}:
            raise ValueError("joint_positions_deg must contain five joints or five plus gripper")
        if not np.all(np.isfinite(values)):
            raise ValueError("joint_positions_deg must contain only finite values")
        return values

    def _kinematics_for_frame(
        self,
        frame_name: str,
    ) -> RobotKinematics:
        if not isinstance(frame_name, str) or not frame_name:
            raise ValueError("frame_name must be a non-empty string")
        if frame_name not in self._frame_kinematics:
            self._frame_kinematics[frame_name] = RobotKinematics(
                urdf_path=str(self.urdf_path),
                target_frame_name=frame_name,
                joint_names=list(self.joint_names),
            )
        return self._frame_kinematics[frame_name]

    def forward_frame(
        self,
        joint_positions_deg: Sequence[float] | Mapping[str, float],
        frame_name: str,
    ) -> np.ndarray:
        """Return the official LeRobot world transform for any URDF frame."""

        values = self._forward_values(joint_positions_deg)
        kinematics = self._kinematics_for_frame(frame_name)
        return np.asarray(
            kinematics.forward_kinematics(values),
            dtype=float,
        )

    def forward_frames_with_gripper(
        self,
        joint_positions_deg: Mapping[str, float],
        frame_names: Sequence[str],
    ) -> dict[str, np.ndarray]:
        """Return several frame transforms from one gripper-aware FK update.

        LeRobot represents the real gripper feature in normalized units while
        the URDF represents the same revolute joint in degrees. This applies
        the same linear endpoint mapping used by the existing MuJoCo driver,
        delegates FK to one LeRobot ``RobotKinematics`` instance, and reads all
        requested frames from that solved robot state. The multi-frame adapter
        avoids constructing or solving a separate kinematics model per link.
        """

        values = self._forward_values(joint_positions_deg)
        if values.shape != (6,):
            raise ValueError("joint_positions_deg must include gripper")
        gripper_units = float(values[5])
        lower, upper = self._gripper_limit_deg
        gripper_deg = lower + (gripper_units / 100.0) * (upper - lower)
        full_values = np.array([*values[:5], gripper_deg], dtype=float)
        requested = tuple(frame_names)
        if not requested or any(not isinstance(name, str) or not name for name in requested):
            raise ValueError("frame_names must contain non-empty strings")
        if self._full_kinematics is None:
            self._full_kinematics = RobotKinematics(
                urdf_path=str(self.urdf_path),
                target_frame_name=self.target_frame_name,
                joint_names=[*self.joint_names, GRIPPER],
            )
        self._full_kinematics.forward_kinematics(full_values)
        return {
            name: np.asarray(
                self._full_kinematics.robot.get_T_world_frame(name),
                dtype=float,
            )
            for name in requested
        }

    def forward(
        self,
        joint_positions_deg: Sequence[float] | Mapping[str, float],
    ) -> np.ndarray:
        """Return the official LeRobot 4x4 world-to-end-effector transform."""

        return self.forward_frame(
            joint_positions_deg,
            self.target_frame_name,
        )

    def forward_relative_to(
        self,
        joint_positions_deg: Sequence[float] | Mapping[str, float],
        reference_frame_name: str,
    ) -> np.ndarray:
        """Return the target-frame pose expressed in ``reference_frame_name``.

        Both world transforms come from LeRobot's official
        :class:`RobotKinematics`; this method only performs the standard frame
        composition ``inv(T_world_reference) @ T_world_target``.
        """

        world_reference = self.forward_frame(
            joint_positions_deg,
            reference_frame_name,
        )
        world_target = self.forward(joint_positions_deg)
        return np.linalg.inv(world_reference) @ world_target

    def _validate_generated_joints(
        self,
        joints_deg: np.ndarray,
        seed_deg: np.ndarray,
        options: IKOptions,
        target_name: str,
    ) -> None:
        errors: list[str] = []
        for index, name in enumerate(self.joint_names):
            model_lower, model_upper = self._joint_limits_deg[name]
            lower = model_lower + options.joint_limit_margin_deg
            upper = model_upper - options.joint_limit_margin_deg
            value = float(joints_deg[index])
            seed = float(seed_deg[index])
            escaping_lower_margin = (
                options.allow_joint_margin_escape_from_seed
                and model_lower <= seed < lower
                and seed <= value <= lower
            )
            escaping_upper_margin = (
                options.allow_joint_margin_escape_from_seed
                and upper < seed <= model_upper
                and upper <= value <= seed
            )
            if not (lower <= value <= upper) and not (
                escaping_lower_margin or escaping_upper_margin
            ):
                errors.append(
                    f"{name}={value:.2f} deg is outside generated-target range "
                    f"[{lower:.2f}, {upper:.2f}] deg"
                )

            if (
                options.max_joint_travel_deg is not None
                and abs(value - seed)
                > options.max_joint_travel_deg
            ):
                errors.append(
                    f"{name} travel {value - seed:+.2f} deg "
                    f"exceeds {options.max_joint_travel_deg:.2f} deg"
                )

        if errors:
            label = target_name or "<unnamed>"
            raise IKPlanningError(
                f"Generated IK target {label!r} failed validation:\n  "
                + "\n  ".join(errors)
            )

    def _model_limit_violations(
        self,
        joints_deg: np.ndarray,
        *,
        margin_deg: float,
    ) -> dict[str, dict[str, float | list[float]]]:
        violations: dict[str, dict[str, float | list[float]]] = {}
        for index, name in enumerate(self.joint_names):
            lower, upper = self._joint_limits_deg[name]
            accepted_lower = lower + margin_deg
            accepted_upper = upper - margin_deg
            value = float(joints_deg[index])
            if not accepted_lower <= value <= accepted_upper:
                violations[name] = {
                    "value_deg": value,
                    "accepted_range_deg": [accepted_lower, accepted_upper],
                }
        return violations

    def solve_target(
        self,
        target: CartesianTarget,
        *,
        seed_joint_positions_deg: Sequence[float] | Mapping[str, float],
        seed_gripper_position: float | None = None,
        options: IKOptions | None = None,
    ) -> WaypointResult:
        """Solve one target by iterating LeRobot's official one-step IK solver."""

        options = options or IKOptions()
        if (
            target.orientation_rotvec_rad is not None
            and options.orientation_weight <= 0.0
        ):
            raise ValueError(
                "orientation_rotvec_rad requires IKOptions.orientation_weight "
                "to be greater than zero; otherwise LeRobot would ignore the "
                "orientation target"
            )
        seed = _as_joint_vector(
            seed_joint_positions_deg,
            joint_names=self.joint_names,
            name="seed_joint_positions_deg",
        )
        resolved_gripper = _resolve_gripper_position(
            seed_joint_positions_deg,
            seed_gripper_position,
            field_name="seed_gripper_position",
        )

        seed_with_gripper = np.concatenate(
            [seed, np.array([resolved_gripper])]
        )
        locked_indices = {
            self.joint_names.index(name): float(value)
            for name, value in (options.locked_joint_positions_deg or {}).items()
        }
        for index, value in locked_indices.items():
            seed_with_gripper[index] = value
        current_pose = self.forward(seed_with_gripper)
        desired_pose = current_pose.copy()
        desired_pose[:3, 3] = np.asarray(target.position_m, dtype=float)
        if target.orientation_rotvec_rad is not None:
            desired_pose[:3, :3] = Rotation.from_rotvec(
                np.asarray(target.orientation_rotvec_rad, dtype=float)
            ).as_matrix()

        solution = seed_with_gripper.copy()
        position_error_m = float("inf")
        orientation_error_rad: float | None = None
        iterations_used = 0
        converged = False

        for iterations_used in range(1, options.max_iterations + 1):
            solution = self._kinematics.inverse_kinematics(
                current_joint_pos=solution,
                desired_ee_pose=desired_pose,
                position_weight=1.0,
                orientation_weight=options.orientation_weight,
            )
            # LeRobot owns every numerical IK update.  Project explicitly
            # locked joints back to their requested values before evaluating
            # convergence, allowing the remaining joints to settle around the
            # constraint on subsequent official solver iterations.
            for index, value in locked_indices.items():
                solution[index] = value
            achieved = self.forward(solution)
            position_error_m = float(
                np.linalg.norm(achieved[:3, 3] - desired_pose[:3, 3])
            )
            if target.orientation_rotvec_rad is not None:
                orientation_error_rad = _rotation_error_rad(
                    desired_pose[:3, :3],
                    achieved[:3, :3],
                )

            orientation_ok = (
                options.orientation_tolerance_rad is None
                or orientation_error_rad is None
                or orientation_error_rad <= options.orientation_tolerance_rad
            )
            if position_error_m <= options.position_tolerance_m and orientation_ok:
                converged = True
                break

        if not converged:
            label = target.name or "<unnamed>"
            orientation_text = (
                ""
                if orientation_error_rad is None
                else f", orientation error={orientation_error_rad:.6f} rad"
            )
            raise IKPlanningError(
                f"IK target {label!r} did not converge after "
                f"{options.max_iterations} official LeRobot solver updates: "
                f"position error={position_error_m:.6f} m"
                f"{orientation_text}"
            )

        solved_joints = np.asarray(solution[: len(self.joint_names)], dtype=float)
        self._validate_generated_joints(
            solved_joints,
            seed,
            options,
            target.name,
        )
        achieved_pose = self.forward(solution)
        gripper = (
            resolved_gripper
            if target.gripper_position is None
            else float(target.gripper_position)
        )

        return WaypointResult(
            target=target,
            joint_positions_deg={
                name: float(solved_joints[index])
                for index, name in enumerate(self.joint_names)
            },
            gripper_position=gripper,
            achieved_position_m=tuple(
                float(value) for value in achieved_pose[:3, 3]
            ),
            position_error_m=position_error_m,
            ik_iterations=iterations_used,
            orientation_error_rad=orientation_error_rad,
            converged=True,
        )

    def plan_to(
        self,
        position_m: Sequence[float],
        *,
        start_joint_positions_deg: Sequence[float] | Mapping[str, float],
        start_gripper_position: float | None = None,
        limits: MotionLimits | None = None,
        ik_options: IKOptions | None = None,
        orientation_rotvec_rad: Sequence[float] | None = None,
        gripper_position: float | None = None,
        hold_s: float = 0.0,
        name: str = "target",
        metadata: Mapping[str, object] | None = None,
    ) -> MotionPlan:
        """Generate a complete plan to one absolute XYZ position in meters."""

        target = CartesianTarget(
            position_m=tuple(float(value) for value in position_m),
            name=name,
            orientation_rotvec_rad=(
                None
                if orientation_rotvec_rad is None
                else tuple(float(value) for value in orientation_rotvec_rad)
            ),
            gripper_position=gripper_position,
            hold_s=hold_s,
        )
        return self.plan_path(
            [target],
            start_joint_positions_deg=start_joint_positions_deg,
            start_gripper_position=start_gripper_position,
            limits=limits,
            ik_options=ik_options,
            metadata=metadata,
        )

    def plan_path(
        self,
        targets: Sequence[CartesianTarget | Sequence[float]],
        *,
        start_joint_positions_deg: Sequence[float] | Mapping[str, float],
        start_gripper_position: float | None = None,
        limits: MotionLimits | None = None,
        ik_options: IKOptions | None = None,
        metadata: Mapping[str, object] | None = None,
    ) -> MotionPlan:
        """Solve an ordered Cartesian waypoint series and time-parameterize it."""

        if not targets:
            raise ValueError("targets must contain at least one Cartesian point")

        normalized_targets = [
            target
            if isinstance(target, CartesianTarget)
            else CartesianTarget(
                position_m=tuple(float(value) for value in target),
                name=f"waypoint_{index}",
            )
            for index, target in enumerate(targets)
        ]
        start_joints = _as_joint_vector(
            start_joint_positions_deg,
            joint_names=self.joint_names,
            name="start_joint_positions_deg",
        )
        resolved_start_gripper = _resolve_gripper_position(
            start_joint_positions_deg,
            start_gripper_position,
            field_name="start_gripper_position",
        )

        limits = limits or MotionLimits()
        options = ik_options or IKOptions()
        start_limit_violations = self._model_limit_violations(
            start_joints,
            margin_deg=0.0,
        )
        if options.require_start_within_model_limits and start_limit_violations:
            raise IKPlanningError(
                "Cartesian planning start is outside the URDF joint limits: "
                f"{start_limit_violations}. Move to a deliberately verified "
                "in-model staging pose before Cartesian planning. This is "
                "especially important when a wrist camera is mounted because "
                "the camera and cable are absent from the robot model."
            )

        seed_joints = start_joints.copy()
        seed_gripper = resolved_start_gripper
        solved: list[WaypointResult] = []

        for target in normalized_targets:
            waypoint = self.solve_target(
                target,
                seed_joint_positions_deg=seed_joints,
                seed_gripper_position=seed_gripper,
                options=options,
            )
            solved.append(waypoint)
            seed_joints = np.asarray(
                [
                    waypoint.joint_positions_deg[name]
                    for name in self.joint_names
                ],
                dtype=float,
            )
            seed_gripper = waypoint.gripper_position

        plan_metadata: dict[str, object] = {
            "planner": "SO101MotionPlanner",
            "kinematics_backend": "lerobot.model.RobotKinematics",
            "urdf_path": str(self.urdf_path),
            "target_frame_name": self.target_frame_name,
            "joint_names": list(self.joint_names),
            "ik_options": {
                **asdict(
                    dataclass_replace(
                        options,
                        locked_joint_positions_deg=None,
                    )
                ),
                "locked_joint_positions_deg": (
                    None
                    if options.locked_joint_positions_deg is None
                    else dict(options.locked_joint_positions_deg)
                ),
            },
            "start_outside_model_limits": start_limit_violations,
            "wrist_camera_collision_modelled": False,
            "path_semantics": (
                "minimum-jerk joint-space segments that stop at each Cartesian "
                "waypoint; not guaranteed straight-line Cartesian motion"
            ),
        }
        if metadata:
            plan_metadata.update(dict(metadata))

        return generate_joint_trajectory(
            start_joint_positions_deg={
                name: float(start_joints[index])
                for index, name in enumerate(self.joint_names)
            },
            start_gripper_position=resolved_start_gripper,
            waypoints=solved,
            limits=limits,
            metadata=plan_metadata,
        )
