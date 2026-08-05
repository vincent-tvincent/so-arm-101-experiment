"""Execute a :class:`~so101_motion.models.MotionPlan` on an SO-101 follower.

This module intentionally delegates all serial communication, calibration, and
per-command relative-target clipping to LeRobot's official follower class.  It
only schedules already-planned joint samples and applies package-level safety
gates before the first command is sent.
"""

from __future__ import annotations

import math
import time
from numbers import Real
from pathlib import Path
from typing import TYPE_CHECKING, Any, Callable, Mapping, Sequence

from ..kinematics import SO101MotionPlanner
from ..models import (
    ALL_JOINT_NAMES,
    ARM_JOINT_NAMES,
    ExecutionReport,
)
from ..safety import (
    CameraPoseAssessment,
    CameraSegmentAssessment,
    WristCameraSafetyBoundary,
)

if TYPE_CHECKING:
    from ..models import MotionPlan, TrajectorySample


DEFAULT_CAMERA_SAFE_EXCURSION_DEG: dict[str, float] = {
    "shoulder_pan": 1.0,
    "shoulder_lift": 1.0,
    "elbow_flex": 1.0,
    "wrist_flex": 1.0,
    "wrist_roll": 0.0,
    # The gripper is calibrated as 0..100 rather than degrees.
    "gripper": 0.0,
}

ConfirmationHook = Callable[["MotionPlan"], bool]


def _finite_nonnegative_real(value: object, name: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, Real)
        or not math.isfinite(float(value))
        or float(value) < 0.0
    ):
        raise ValueError(f"{name} must be a finite, non-negative real number")
    return float(value)


def _import_lerobot_follower() -> tuple[type[Any], type[Any]]:
    """Load the installed official SO-101 follower API lazily.

    LeRobot 0.6 uses ``SOFollower`` in ``so_follower``. Newer releases expose
    the same robot as ``SO101Follower`` in ``so101_follower``. Supporting both
    import names keeps this adapter thin without copying either implementation.
    """

    try:
        from lerobot.robots.so101_follower import (  # type: ignore[import-not-found]
            SO101Follower,
            SO101FollowerConfig,
        )

        return SO101Follower, SO101FollowerConfig
    except ImportError:
        from lerobot.robots.so_follower import (
            SOFollower,
            SOFollowerRobotConfig,
        )

        return SOFollower, SOFollowerRobotConfig


def _official_precise_sleep(seconds: float) -> None:
    if seconds <= 0.0:
        return
    from lerobot.utils.robot_utils import precise_sleep

    precise_sleep(seconds)


def _is_connected(robot: Any) -> bool:
    state = getattr(robot, "is_connected", False)
    return bool(state() if callable(state) else state)


def _sample_positions(
    sample: "TrajectorySample",
    joint_names: Sequence[str],
) -> tuple[float, ...]:
    positions: list[float] = []
    for name in joint_names:
        if name == "gripper":
            positions.append(float(sample.gripper_position))
        else:
            try:
                positions.append(float(sample.joint_positions_deg[name]))
            except KeyError as exc:
                raise ValueError(
                    f"Trajectory sample is missing arm joint {name!r}"
                ) from exc
    return tuple(positions)


def _sample_action(
    sample: "TrajectorySample",
    joint_names: Sequence[str],
) -> dict[str, float]:
    """Convert one package sample to LeRobot's official action schema."""

    converter = getattr(sample, "to_lerobot_action", None)
    if callable(converter):
        try:
            converted = converter(joint_names)
        except TypeError:
            converted = converter()
        action = {str(key): float(value) for key, value in converted.items()}
    else:
        action = {
            f"{name}.pos": value
            for name, value in zip(
                joint_names,
                _sample_positions(sample, joint_names),
                strict=True,
            )
        }

    expected = {f"{name}.pos" for name in joint_names}
    if set(action) != expected:
        raise ValueError(
            "Trajectory sample produced an invalid LeRobot action schema; "
            f"expected {sorted(expected)}, got {sorted(action)}"
        )
    return action


class LeRobotArmDriver:
    """Schedule a motion plan on an official LeRobot SO-101 follower.

    Because the MuJoCo model contains neither the mounted wrist camera nor its
    cable, the fallback camera gate permits only one degree of pan/lift/elbow/
    wrist-flex excursion and locks wrist roll and gripper. A recorded
    :class:`WristCameraSafetyBoundary` can replace that blanket rule with a
    localized, FK-backed contact-pose rule. Every connection with
    ``camera_mounted=True`` still requires
    ``camera_clearance_confirmed=True`` because official LeRobot connection
    re-enables torque before the current pose can be read. Neither mode is a
    complete camera/cable collision model.

    A caller must explicitly pass ``confirmed=True`` to :meth:`execute`, or
    install a confirmation hook that returns ``True``. No confirmation means no
    connection and no motion.
    """

    def __init__(
        self,
        robot: Any,
        *,
        clock: Callable[[], float] = time.monotonic,
        sleeper: Callable[[float], None] = _official_precise_sleep,
        confirmation_hook: ConfirmationHook | None = None,
        start_tolerance_deg: float = 0.25,
        start_gripper_tolerance: float = 0.5,
        camera_safe_excursion_deg: Mapping[str, float] | None = None,
        camera_gate_tolerance: float = 0.01,
        camera_mounted: bool = True,
        camera_safety_boundary: WristCameraSafetyBoundary | None = None,
        camera_kinematics: SO101MotionPlanner | None = None,
        use_legacy_camera_joint_gate: bool | None = None,
        final_hold_s: float = 0.25,
        command_match_tolerance: float = 1e-6,
        final_tracking_tolerance: float = 0.75,
        disconnect_on_complete: bool = True,
    ) -> None:
        start_tolerance_deg = _finite_nonnegative_real(
            start_tolerance_deg,
            "start_tolerance_deg",
        )
        start_gripper_tolerance = _finite_nonnegative_real(
            start_gripper_tolerance,
            "start_gripper_tolerance",
        )
        final_hold_s = _finite_nonnegative_real(
            final_hold_s,
            "final_hold_s",
        )
        command_match_tolerance = _finite_nonnegative_real(
            command_match_tolerance,
            "command_match_tolerance",
        )
        camera_gate_tolerance = _finite_nonnegative_real(
            camera_gate_tolerance,
            "camera_gate_tolerance",
        )
        final_tracking_tolerance = _finite_nonnegative_real(
            final_tracking_tolerance,
            "final_tracking_tolerance",
        )

        limits = dict(
            DEFAULT_CAMERA_SAFE_EXCURSION_DEG
            if camera_safe_excursion_deg is None
            else camera_safe_excursion_deg
        )
        unknown_limits = set(limits) - set(ALL_JOINT_NAMES)
        missing_limits = set(ALL_JOINT_NAMES) - set(limits)
        if unknown_limits or missing_limits:
            raise ValueError(
                "camera_safe_excursion_deg must cover all SO-101 actuators; "
                f"missing={sorted(missing_limits)}, "
                f"unknown={sorted(unknown_limits)}"
            )
        limits = {
            name: _finite_nonnegative_real(
                value,
                f"camera_safe_excursion_deg.{name}",
            )
            for name, value in limits.items()
        }
        if not isinstance(camera_mounted, bool):
            raise TypeError("camera_mounted must be a bool")
        if use_legacy_camera_joint_gate is None:
            use_legacy_camera_joint_gate = (
                camera_safety_boundary is None
            )
        if not isinstance(use_legacy_camera_joint_gate, bool):
            raise TypeError("use_legacy_camera_joint_gate must be a bool")
        if camera_safety_boundary is not None:
            if not camera_mounted:
                raise ValueError(
                    "camera_safety_boundary requires camera_mounted=True"
                )
            if camera_kinematics is None:
                raise ValueError(
                    "camera_kinematics is required with "
                    "camera_safety_boundary"
                )
            camera_safety_boundary.validate_kinematics(
                camera_kinematics
            )
            if (
                camera_safety_boundary.robot_id is not None
                and getattr(robot, "id", None)
                != camera_safety_boundary.robot_id
            ):
                raise ValueError(
                    "Camera boundary robot ID mismatch: "
                    f"recorded={camera_safety_boundary.robot_id!r}, "
                    f"current={getattr(robot, 'id', None)!r}"
                )
            if (
                camera_safety_boundary.motor_calibration_sha256
                is not None
            ):
                calibration_fpath = getattr(
                    robot,
                    "calibration_fpath",
                    None,
                )
                if calibration_fpath is None:
                    raise ValueError(
                        "The camera boundary is bound to a motor "
                        "calibration, but the robot exposes no "
                        "calibration_fpath"
                    )
                camera_safety_boundary.validate_motor_calibration(
                    calibration_fpath
                )
        elif camera_kinematics is not None:
            raise ValueError(
                "camera_kinematics requires camera_safety_boundary"
            )
        if (
            camera_mounted
            and not use_legacy_camera_joint_gate
            and camera_safety_boundary is None
        ):
            raise ValueError(
                "Disabling the legacy camera joint gate requires a "
                "camera_safety_boundary"
            )
        if not isinstance(disconnect_on_complete, bool):
            raise TypeError("disconnect_on_complete must be a bool")

        self.robot = robot
        self.clock = clock
        self.sleeper = sleeper
        self.confirmation_hook = confirmation_hook
        self.start_tolerance_deg = start_tolerance_deg
        self.start_gripper_tolerance = start_gripper_tolerance
        self.camera_safe_excursion_deg = limits
        self.camera_gate_tolerance = camera_gate_tolerance
        self.camera_mounted = camera_mounted
        self.camera_safety_boundary = camera_safety_boundary
        self.camera_kinematics = camera_kinematics
        self.use_legacy_camera_joint_gate = (
            use_legacy_camera_joint_gate
        )
        self.final_hold_s = final_hold_s
        self.command_match_tolerance = command_match_tolerance
        self.final_tracking_tolerance = final_tracking_tolerance
        self.disconnect_on_complete = disconnect_on_complete

    @classmethod
    def from_port(
        cls,
        *,
        port: str,
        robot_id: str,
        calibration_dir: str | Path,
        max_relative_target_deg: float | Mapping[str, float] | None = 2.0,
        disable_torque_on_disconnect: bool = True,
        **driver_kwargs: Any,
    ) -> "LeRobotArmDriver":
        """Construct the driver with LeRobot's official follower/config types."""

        if not isinstance(disable_torque_on_disconnect, bool):
            raise TypeError("disable_torque_on_disconnect must be a bool")
        if isinstance(max_relative_target_deg, Mapping):
            missing = set(ALL_JOINT_NAMES) - set(max_relative_target_deg)
            unknown = set(max_relative_target_deg) - set(ALL_JOINT_NAMES)
            if missing or unknown:
                raise ValueError(
                    "LeRobot 0.6 requires max_relative_target mapping keys "
                    "to match every actuator; "
                    f"missing={sorted(missing)}, unknown={sorted(unknown)}"
                )
            normalized_max_relative_target: (
                float | dict[str, float] | None
            ) = {}
            for name in ALL_JOINT_NAMES:
                value = max_relative_target_deg[name]
                if (
                    isinstance(value, bool)
                    or not isinstance(value, Real)
                    or not math.isfinite(float(value))
                    or float(value) < 0.0
                ):
                    raise ValueError(
                        "max_relative_target values must be finite, "
                        "non-negative real numbers"
                    )
                normalized_max_relative_target[name] = float(value)
        elif max_relative_target_deg is None:
            normalized_max_relative_target = None
        else:
            if (
                isinstance(max_relative_target_deg, bool)
                or not isinstance(max_relative_target_deg, Real)
                or not math.isfinite(float(max_relative_target_deg))
                or float(max_relative_target_deg) < 0.0
            ):
                raise ValueError(
                    "max_relative_target_deg must be a finite, non-negative "
                    "real number, a complete actuator mapping, or None"
                )
            # LeRobot 0.6 accepts float but not int in its runtime type check.
            normalized_max_relative_target = float(max_relative_target_deg)

        follower_type, config_type = _import_lerobot_follower()
        config = config_type(
            port=port,
            id=robot_id,
            calibration_dir=Path(calibration_dir),
            use_degrees=True,
            max_relative_target=normalized_max_relative_target,
            disable_torque_on_disconnect=disable_torque_on_disconnect,
        )
        return cls(follower_type(config), **driver_kwargs)

    def __enter__(self) -> "LeRobotArmDriver":
        return self

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        self.disconnect()

    def disconnect(self) -> None:
        if _is_connected(self.robot):
            self.robot.disconnect()

    def connect(
        self,
        *,
        confirmed: bool = False,
        camera_clearance_confirmed: bool = False,
    ) -> None:
        """Connect through LeRobot after explicit physical-safety confirmation.

        Official SO-101 connection configures the servos and re-enables torque
        before a pose can be read, so this method is itself treated as a
        physical actuation request.
        """

        if not confirmed:
            raise PermissionError(
                "LeRobot connection can enable torque; pass confirmed=True "
                "only while physically supervising the arm"
            )
        if self.camera_mounted and not camera_clearance_confirmed:
            raise PermissionError(
                "A wrist camera is marked as mounted; direct connection "
                "requires camera_clearance_confirmed=True"
            )
        if not _is_connected(self.robot):
            self.robot.connect(calibrate=False)

    def read_joint_positions(self) -> dict[str, float]:
        """Read calibrated joint positions using LeRobot's observation API."""

        observation = self.robot.get_observation()
        result: dict[str, float] = {}
        for name in ALL_JOINT_NAMES:
            key = f"{name}.pos"
            if key not in observation:
                raise ValueError(
                    f"Follower observation is missing required field {key!r}"
                )
            value = float(observation[key])
            if not math.isfinite(value):
                raise ValueError(
                    f"Follower observation field {key!r} is not finite"
                )
            result[name] = value
        return result

    def _camera_gate_name(self) -> str:
        if not self.camera_mounted:
            return "disabled"
        gates: list[str] = []
        if self.camera_safety_boundary is not None:
            gates.append("localized_base_joint_relative_contact_boundary")
        if self.use_legacy_camera_joint_gate:
            gates.append("measured_relative_joint_excursion")
        return "+".join(gates)

    def _camera_metadata(self) -> dict[str, object]:
        return {
            "camera_safety_gate": self._camera_gate_name(),
            "camera_safe_excursion_deg": (
                self.camera_safe_excursion_deg
                if self.use_legacy_camera_joint_gate
                else None
            ),
            "camera_gate_tolerance": (
                self.camera_gate_tolerance
                if self.use_legacy_camera_joint_gate
                else None
            ),
            "camera_boundary": (
                None
                if self.camera_safety_boundary is None
                else self.camera_safety_boundary.to_dict()
            ),
            "camera_mounted": self.camera_mounted,
        }

    @staticmethod
    def _camera_pose_hazard_message(
        label: str,
        assessment: CameraPoseAssessment,
    ) -> str:
        return (
            f"{label} enters the recorded wrist-camera/base-joint hazard: "
            f"EE distance from contact="
            f"{assessment.distance_from_contact_m * 1000.0:.2f} mm, "
            f"downward elevation={assessment.downward_elevation_deg:.3f}°, "
            f"contact threshold="
            f"{assessment.contact_downward_elevation_deg:.3f}°, "
            f"additional downward="
            f"{assessment.additional_downward_deg:.3f}°"
        )

    def _assess_localized_camera_pose(
        self,
        pose: Mapping[str, float],
        *,
        label: str,
        runtime: bool,
    ) -> None:
        if self.camera_safety_boundary is None:
            return
        assert self.camera_kinematics is not None
        assessment = self.camera_safety_boundary.assess_joint_pose(
            self.camera_kinematics,
            pose,
        )
        if assessment.hazardous:
            message = self._camera_pose_hazard_message(
                label,
                assessment,
            )
            if runtime:
                raise RuntimeError(message)
            raise ValueError(message)

    def _assess_localized_camera_segment(
        self,
        start: Mapping[str, float],
        end: Mapping[str, float],
        *,
        label: str,
        runtime: bool,
    ) -> None:
        if self.camera_safety_boundary is None:
            return
        assert self.camera_kinematics is not None
        assessment: CameraSegmentAssessment = (
            self.camera_safety_boundary.assess_joint_segment(
                self.camera_kinematics,
                start,
                end,
            )
        )
        if assessment.hazardous:
            assert assessment.first_hazard is not None
            message = (
                self._camera_pose_hazard_message(
                    label,
                    assessment.first_hazard,
                )
                + f"; joint-segment fraction="
                f"{assessment.first_hazard_fraction:.4f}"
            )
            if runtime:
                raise RuntimeError(message)
            raise ValueError(message)

    def _validate_plan(
        self,
        plan: "MotionPlan",
    ) -> tuple[
        tuple[str, ...],
        tuple["TrajectorySample", ...],
        bool,
    ]:
        joint_names = ALL_JOINT_NAMES

        samples = tuple(plan.samples)
        if not samples:
            raise ValueError("MotionPlan contains no trajectory samples")

        previous_time = -math.inf
        first_positions: dict[str, float] | None = None
        previous_positions: dict[str, float] | None = None
        has_motion = False
        for index, sample in enumerate(samples):
            timestamp = float(sample.time_from_start_s)
            if not math.isfinite(timestamp) or timestamp < 0.0:
                raise ValueError(
                    f"Sample {index} has invalid time_from_start_s={timestamp}"
                )
            if timestamp <= previous_time:
                raise ValueError(
                    "Trajectory sample times must be strictly increasing"
                )
            if index == 0 and not math.isclose(
                timestamp, 0.0, abs_tol=1e-9
            ):
                raise ValueError("The first trajectory sample must be at t=0")
            previous_time = timestamp

            positions = _sample_positions(sample, joint_names)
            if any(not math.isfinite(value) for value in positions):
                raise ValueError(
                    f"Sample {index} contains a non-finite joint position"
                )
            pose = dict(zip(joint_names, positions, strict=True))
            if not 0.0 <= pose["gripper"] <= 100.0:
                raise ValueError(
                    f"Sample {index} gripper={pose['gripper']} is outside [0, 100]"
                )
            _sample_action(sample, joint_names)

            if first_positions is None:
                first_positions = pose
            elif any(
                not math.isclose(
                    pose[name],
                    first_positions[name],
                    rel_tol=0.0,
                    abs_tol=1e-9,
                )
                for name in joint_names
            ):
                has_motion = True
            if self.camera_mounted and self.camera_safety_boundary is not None:
                if previous_positions is None:
                    self._assess_localized_camera_pose(
                        pose,
                        label=f"Plan sample {index}",
                        runtime=False,
                    )
                else:
                    self._assess_localized_camera_segment(
                        previous_positions,
                        pose,
                        label=(
                            f"Plan transition {index - 1}->{index}"
                        ),
                        runtime=False,
                    )
            if (
                self.camera_mounted
                and self.use_legacy_camera_joint_gate
            ):
                for name, limit in self.camera_safe_excursion_deg.items():
                    excursion = abs(pose[name] - first_positions[name])
                    if excursion > limit + self.camera_gate_tolerance:
                        unit = " units" if name == "gripper" else "°"
                        raise ValueError(
                            "Plan rejected by conservative wrist-camera safety "
                            f"gate: {name} excursion {excursion:.3f}{unit} "
                            f"exceeds {limit:.3f}{unit} from the plan start"
                        )
            previous_positions = pose

        return joint_names, samples, has_motion

    def _validate_samples_from_measured_pose(
        self,
        joint_names: Sequence[str],
        samples: Sequence["TrajectorySample"],
        measured: Mapping[str, float],
    ) -> bool:
        """Validate camera excursions from reality, not only plan sample zero."""

        if self.camera_mounted:
            self._assess_localized_camera_pose(
                measured,
                label="Measured start pose",
                runtime=False,
            )
            first_planned = dict(
                zip(
                    joint_names,
                    _sample_positions(samples[0], joint_names),
                    strict=True,
                )
            )
            self._assess_localized_camera_segment(
                measured,
                first_planned,
                label="Measured start to plan start",
                runtime=False,
            )

        has_measured_motion = False
        for index, sample in enumerate(samples):
            planned = dict(
                zip(
                    joint_names,
                    _sample_positions(sample, joint_names),
                    strict=True,
                )
            )
            for name in joint_names:
                excursion = abs(planned[name] - measured[name])
                if excursion > self.command_match_tolerance:
                    has_measured_motion = True
                if (
                    self.camera_mounted
                    and self.use_legacy_camera_joint_gate
                    and excursion
                    > (
                        self.camera_safe_excursion_deg[name]
                        + self.camera_gate_tolerance
                    )
                ):
                    unit = " units" if name == "gripper" else "°"
                    raise ValueError(
                        "Plan rejected by conservative wrist-camera safety "
                        f"gate after measuring the arm: sample {index} "
                        f"{name} excursion {excursion:.3f}{unit} exceeds "
                        f"{self.camera_safe_excursion_deg[name]:.3f}{unit}"
                    )
        return has_measured_motion

    def _validate_observation_from_measured_pose(
        self,
        reference: Mapping[str, float],
        observation: Mapping[str, float],
        *,
        label: str,
    ) -> None:
        """Abort when a measured pose leaves the camera-relative envelope."""

        if not self.camera_mounted:
            return
        self._assess_localized_camera_pose(
            observation,
            label=label,
            runtime=True,
        )
        if not self.use_legacy_camera_joint_gate:
            return
        violations: dict[str, dict[str, float]] = {}
        for name in ALL_JOINT_NAMES:
            excursion = abs(observation[name] - reference[name])
            allowed = (
                self.camera_safe_excursion_deg[name]
                + self.camera_gate_tolerance
            )
            if excursion > allowed:
                violations[name] = {
                    "reference": reference[name],
                    "measured": observation[name],
                    "excursion": excursion,
                    "allowed": allowed,
                }
        if violations:
            raise RuntimeError(
                f"{label} left the conservative wrist-camera envelope: "
                f"{violations}"
            )

    def _preflight_official_relative_limit(
        self,
        requested_action: Mapping[str, float],
        measured: Mapping[str, float],
    ) -> None:
        """Reject a command before LeRobot would clip and transmit it."""

        config = getattr(self.robot, "config", None)
        configured = getattr(config, "max_relative_target", None)
        if configured is None:
            return

        if isinstance(configured, Mapping):
            limits = {
                str(name): float(value)
                for name, value in configured.items()
            }
        else:
            limits = {
                name: float(configured) for name in ALL_JOINT_NAMES
            }

        violations: dict[str, dict[str, float]] = {}
        for name in ALL_JOINT_NAMES:
            if name not in limits:
                continue
            target = float(requested_action[f"{name}.pos"])
            delta = abs(target - measured[name])
            if delta > limits[name] + self.command_match_tolerance:
                violations[name] = {
                    "target": target,
                    "measured": measured[name],
                    "delta": delta,
                    "configured_max_relative_target": limits[name],
                }
        if violations:
            raise RuntimeError(
                "Command would exceed LeRobot max_relative_target and be "
                f"clipped; nothing was sent for this sample: {violations}"
            )

    def _require_confirmation(
        self,
        plan: "MotionPlan",
        *,
        confirmed: bool,
        confirmation_hook: ConfirmationHook | None,
    ) -> None:
        if confirmed:
            return
        hook = confirmation_hook or self.confirmation_hook
        if hook is not None and bool(hook(plan)):
            return
        raise PermissionError(
            "Physical motion requires confirmed=True or a confirmation hook "
            "that explicitly returns True"
        )

    def _validate_measured_start(
        self,
        joint_names: Sequence[str],
        first_sample: "TrajectorySample",
        measured: Mapping[str, float],
    ) -> None:
        expected = dict(
            zip(
                joint_names,
                _sample_positions(first_sample, joint_names),
                strict=True,
            )
        )
        mismatches = {
            name: {
                "planned_deg": expected[name],
                "measured_deg": measured[name],
                "error_deg": measured[name] - expected[name],
            }
            for name in joint_names
            if abs(measured[name] - expected[name])
            > (
                self.start_gripper_tolerance
                if name == "gripper"
                else self.start_tolerance_deg
            )
        }
        if mismatches:
            raise ValueError(
                "The measured arm does not match the MotionPlan start within "
                f"{self.start_tolerance_deg:.3f}° arm / "
                f"{self.start_gripper_tolerance:.3f} gripper units: "
                f"{mismatches}"
            )

    def execute(
        self,
        plan: "MotionPlan",
        *,
        confirmed: bool = False,
        camera_clearance_confirmed: bool = False,
        confirmation_hook: ConfirmationHook | None = None,
    ) -> ExecutionReport:
        """Execute ``plan`` and return a report.

        Plan/confirmation failures occur before connection or motion and raise
        immediately. Once connected, a runtime fault returns an incomplete
        report after disconnecting the follower (thereby disabling torque when
        configured). ``KeyboardInterrupt`` and other process-level exceptions
        also disconnect, then propagate.
        """

        try:
            joint_names, samples, plan_has_motion = self._validate_plan(plan)
            self._require_confirmation(
                plan,
                confirmed=confirmed,
                confirmation_hook=confirmation_hook,
            )
            if self.camera_mounted and not camera_clearance_confirmed:
                raise PermissionError(
                    "A wrist camera is marked as mounted. LeRobot connect() "
                    "re-enables torque before the current pose can be read, so "
                    "every physical connection requires "
                    "camera_clearance_confirmed=True after visually checking "
                    "the complete arm, camera mount, and cable envelope."
                )
        except BaseException:
            # A caller may have explicitly connected to measure the planning
            # start. Validation failure must not leave that arm energized.
            self.disconnect()
            raise

        samples_commanded = 0
        final_observation: dict[str, float] | None = None
        started_at = self.clock()
        try:
            self.connect(
                confirmed=True,
                camera_clearance_confirmed=camera_clearance_confirmed,
            )

            measured = self.read_joint_positions()
            final_observation = measured
            self._validate_measured_start(
                joint_names, samples[0], measured
            )
            self._validate_samples_from_measured_pose(
                joint_names,
                samples,
                measured,
            )
            if not plan_has_motion:
                duration = max(0.0, self.clock() - started_at)
                if self.disconnect_on_complete:
                    self.disconnect()
                return ExecutionReport(
                    backend="lerobot",
                    completed=True,
                    planned_sample_count=len(samples),
                    samples_commanded=0,
                    planned_duration_s=float(plan.duration_s),
                    elapsed_s=duration,
                    final_joint_positions_deg={
                        name: measured[name] for name in ARM_JOINT_NAMES
                    },
                    final_gripper_position=measured["gripper"],
                    message=(
                        "Measured pose already satisfies the MotionPlan; "
                        "no target action was sent"
                    ),
                    metadata={
                        **self._camera_metadata(),
                        "camera_clearance_confirmed": (
                            camera_clearance_confirmed
                        ),
                        "connect_may_enable_torque": True,
                    },
                )

            started_at = self.clock()
            latest_observation = measured
            schedule_offset_s = 0.0
            previous_command_time: float | None = None
            previous_sample_time_s = 0.0
            for index, sample in enumerate(samples):
                if previous_command_time is not None:
                    schedule_offset_s = max(
                        schedule_offset_s,
                        previous_command_time
                        - (started_at + previous_sample_time_s),
                    )
                sample_time_s = float(sample.time_from_start_s)
                deadline = (
                    started_at + sample_time_s + schedule_offset_s
                )
                remaining = deadline - self.clock()
                if remaining > 0.0:
                    self.sleeper(remaining)
                requested_action = _sample_action(sample, joint_names)
                if index > 0:
                    latest_observation = self.read_joint_positions()
                    final_observation = latest_observation
                    self._validate_observation_from_measured_pose(
                        measured,
                        latest_observation,
                        label=f"Observation before sample {index}",
                    )
                requested_pose = {
                    name: requested_action[f"{name}.pos"]
                    for name in joint_names
                }
                self._assess_localized_camera_segment(
                    latest_observation,
                    requested_pose,
                    label=f"Measured pose to requested sample {index}",
                    runtime=True,
                )
                self._preflight_official_relative_limit(
                    requested_action,
                    latest_observation,
                )
                sent_action = self.robot.send_action(requested_action)
                samples_commanded += 1
                previous_command_time = self.clock()
                previous_sample_time_s = sample_time_s
                if not isinstance(sent_action, Mapping):
                    raise RuntimeError(
                        "LeRobot send_action() did not return the action "
                        "actually sent"
                    )
                missing = set(requested_action) - set(sent_action)
                changed = {
                    name: {
                        "planned": requested_action[name],
                        "sent": sent_action.get(name),
                    }
                    for name in requested_action
                    if name in sent_action
                    and abs(
                        float(sent_action[name]) - requested_action[name]
                    )
                    > self.command_match_tolerance
                }
                if missing or changed:
                    raise RuntimeError(
                        "LeRobot max_relative_target clipped or altered a "
                        "planned trajectory sample unexpectedly: "
                        f"missing={sorted(missing)}, changed={changed}"
                    )

            if self.final_hold_s > 0.0:
                self.sleeper(self.final_hold_s)
            final_observation = self.read_joint_positions()
            self._validate_observation_from_measured_pose(
                measured,
                final_observation,
                label="Final observation",
            )
            expected_final = dict(
                zip(
                    joint_names,
                    _sample_positions(samples[-1], joint_names),
                    strict=True,
                )
            )
            tracking_errors = {
                name: {
                    "target": expected_final[name],
                    "measured": final_observation[name],
                    "error": (
                        final_observation[name] - expected_final[name]
                    ),
                }
                for name in joint_names
                if abs(final_observation[name] - expected_final[name])
                > self.final_tracking_tolerance
            }
            if tracking_errors:
                raise RuntimeError(
                    "Follower did not reach the final MotionPlan sample within "
                    f"{self.final_tracking_tolerance}: {tracking_errors}"
                )
            duration = max(0.0, self.clock() - started_at)

            if self.disconnect_on_complete:
                self.disconnect()
            return ExecutionReport(
                backend="lerobot",
                completed=True,
                planned_sample_count=len(samples),
                samples_commanded=samples_commanded,
                planned_duration_s=float(plan.duration_s),
                elapsed_s=duration,
                final_joint_positions_deg={
                    name: final_observation[name]
                    for name in ARM_JOINT_NAMES
                },
                final_gripper_position=final_observation["gripper"],
                message="MotionPlan completed on the LeRobot follower",
                metadata={
                    **self._camera_metadata(),
                    "camera_clearance_confirmed": (
                        camera_clearance_confirmed
                    ),
                    "final_tracking_tolerance": (
                        self.final_tracking_tolerance
                    ),
                    "schedule_delay_s": schedule_offset_s,
                },
            )
        except BaseException as exc:
            # Even a caller-owned pre-connected follower is disconnected on a
            # fault: stopping physical motion takes precedence over reuse.
            self.disconnect()
            if not isinstance(exc, Exception):
                raise
            return ExecutionReport(
                backend="lerobot",
                completed=False,
                planned_sample_count=len(samples),
                samples_commanded=samples_commanded,
                planned_duration_s=float(plan.duration_s),
                elapsed_s=max(0.0, self.clock() - started_at),
                final_joint_positions_deg=(
                    None
                    if final_observation is None
                    else {
                        name: final_observation[name]
                        for name in ARM_JOINT_NAMES
                    }
                ),
                final_gripper_position=(
                    None
                    if final_observation is None
                    else final_observation["gripper"]
                ),
                message=f"{type(exc).__name__}: {exc}",
                metadata={
                    **self._camera_metadata(),
                    "camera_clearance_confirmed": (
                        camera_clearance_confirmed
                    ),
                    "final_tracking_tolerance": (
                        self.final_tracking_tolerance
                    ),
                },
            )
