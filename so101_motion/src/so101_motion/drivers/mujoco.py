"""Execute a package MotionPlan with MuJoCo position actuators."""

from __future__ import annotations

import contextlib
import math
import time
from numbers import Real
from pathlib import Path
from typing import TYPE_CHECKING, Any, Callable, Mapping, Sequence

from ..models import ALL_JOINT_NAMES, ARM_JOINT_NAMES, ExecutionReport
from .lerobot import _sample_positions

if TYPE_CHECKING:
    from ..models import MotionPlan, TrajectorySample


def _finite_nonnegative_real(value: object, name: str) -> float:
    if (
        isinstance(value, bool)
        or not isinstance(value, Real)
        or not math.isfinite(float(value))
        or float(value) < 0.0
    ):
        raise ValueError(f"{name} must be a finite, non-negative real number")
    return float(value)


class MuJoCoArmDriver:
    """Run the same joint-space MotionPlan used by the physical driver.

    The default path is headless and dynamic. By default, the simulation state
    is initialized once to the plan's first sample; this is a reset, not
    trajectory execution. Every trajectory sample is then written to MuJoCo's
    position-actuator ``data.ctrl`` values and physics advances through
    ``mj_step``. No later trajectory point teleports ``qpos``.
    """

    def __init__(
        self,
        *,
        scene_path: str | Path | None = None,
        model: Any | None = None,
        data: Any | None = None,
        mujoco_module: Any | None = None,
        actuator_ids: Mapping[str, int] | None = None,
        sleeper: Callable[[float], None] = time.sleep,
    ) -> None:
        if (model is None) != (data is None):
            raise ValueError("model and data must be supplied together")
        if model is None and scene_path is None:
            raise ValueError("scene_path or an injected model/data pair is required")

        self.scene_path = (
            Path(scene_path).expanduser().resolve()
            if scene_path is not None
            else None
        )
        self.model = model
        self.data = data
        self._mujoco = mujoco_module
        self._actuator_ids = (
            {str(name): int(value) for name, value in actuator_ids.items()}
            if actuator_ids is not None
            else None
        )
        self.sleeper = sleeper

    def _ensure_loaded(self) -> None:
        if self._mujoco is None:
            import mujoco

            self._mujoco = mujoco
        if self.model is None:
            if self.scene_path is None or not self.scene_path.is_file():
                raise FileNotFoundError(f"MuJoCo scene not found: {self.scene_path}")
            self.model = self._mujoco.MjModel.from_xml_path(
                str(self.scene_path)
            )
            self.data = self._mujoco.MjData(self.model)

    def _resolve_actuator_ids(
        self,
        joint_names: Sequence[str],
    ) -> dict[str, int]:
        if self._actuator_ids is not None:
            missing = set(joint_names) - set(self._actuator_ids)
            if missing:
                raise ValueError(
                    f"Missing MuJoCo actuator IDs for {sorted(missing)}"
                )
            return {
                name: self._actuator_ids[name] for name in joint_names
            }

        actuator_ids: dict[str, int] = {}
        for name in joint_names:
            actuator_id = int(
                self._mujoco.mj_name2id(
                    self.model,
                    self._mujoco.mjtObj.mjOBJ_ACTUATOR,
                    name,
                )
            )
            if actuator_id < 0:
                raise ValueError(
                    f"MuJoCo model has no position actuator named {name!r}"
                )
            actuator_ids[name] = actuator_id
        return actuator_ids

    def _validate_plan(
        self,
        plan: "MotionPlan",
        actuator_ids: Mapping[str, int],
    ) -> tuple[tuple[str, ...], tuple["TrajectorySample", ...]]:
        joint_names = ALL_JOINT_NAMES

        samples = tuple(plan.samples)
        if not samples:
            raise ValueError("MotionPlan contains no trajectory samples")

        previous_time = -math.inf
        for index, sample in enumerate(samples):
            timestamp = float(sample.time_from_start_s)
            if (
                not math.isfinite(timestamp)
                or timestamp < 0.0
                or timestamp <= previous_time
            ):
                raise ValueError(
                    "Trajectory sample times must be finite, non-negative, "
                    "and strictly increasing"
                )
            if index == 0 and not math.isclose(
                timestamp, 0.0, abs_tol=1e-9
            ):
                raise ValueError("The first trajectory sample must be at t=0")
            previous_time = timestamp

            pose = dict(
                zip(
                    joint_names,
                    _sample_positions(sample, joint_names),
                    strict=True,
                )
            )
            if any(not math.isfinite(value) for value in pose.values()):
                raise ValueError(
                    f"Sample {index} contains a non-finite joint position"
                )
            if not 0.0 <= pose["gripper"] <= 100.0:
                raise ValueError(
                    f"Sample {index} gripper={pose['gripper']} is outside [0, 100]"
                )

            for name in ARM_JOINT_NAMES:
                actuator_id = actuator_ids[name]
                lower, upper = (
                    float(value)
                    for value in self.model.actuator_ctrlrange[actuator_id]
                )
                radians = math.radians(pose[name])
                if radians < lower - 1e-9 or radians > upper + 1e-9:
                    raise ValueError(
                        f"Sample {index} {name}={pose[name]:.3f}° is outside "
                        f"MuJoCo actuator range "
                        f"[{math.degrees(lower):.3f}, "
                        f"{math.degrees(upper):.3f}]°"
                    )
        return joint_names, samples

    def _set_actuator_targets(
        self,
        sample: "TrajectorySample",
        joint_names: Sequence[str],
        actuator_ids: Mapping[str, int],
    ) -> None:
        pose = dict(
            zip(
                joint_names,
                _sample_positions(sample, joint_names),
                strict=True,
            )
        )
        for name in ARM_JOINT_NAMES:
            self.data.ctrl[actuator_ids[name]] = math.radians(pose[name])

        gripper_id = actuator_ids["gripper"]
        lower, upper = (
            float(value)
            for value in self.model.actuator_ctrlrange[gripper_id]
        )
        fraction = pose["gripper"] / 100.0
        self.data.ctrl[gripper_id] = lower + fraction * (upper - lower)

    def _initialize_to_first_sample(
        self,
        sample: "TrajectorySample",
        joint_names: Sequence[str],
        actuator_ids: Mapping[str, int],
    ) -> None:
        """Reset simulation state once; subsequent motion remains dynamic."""

        self._set_actuator_targets(sample, joint_names, actuator_ids)
        for name in joint_names:
            actuator_id = actuator_ids[name]
            joint_id = int(self.model.actuator_trnid[actuator_id][0])
            qpos_address = int(self.model.jnt_qposadr[joint_id])
            self.data.qpos[qpos_address] = self.data.ctrl[actuator_id]

            if hasattr(self.model, "jnt_dofadr") and hasattr(
                self.data, "qvel"
            ):
                dof_address = int(self.model.jnt_dofadr[joint_id])
                self.data.qvel[dof_address] = 0.0
        self._mujoco.mj_forward(self.model, self.data)

    def _read_joint_positions(
        self,
        joint_names: Sequence[str],
        actuator_ids: Mapping[str, int],
        fallback_sample: "TrajectorySample",
    ) -> dict[str, float]:
        try:
            result: dict[str, float] = {}
            for name in joint_names:
                actuator_id = actuator_ids[name]
                joint_id = int(self.model.actuator_trnid[actuator_id][0])
                qpos_address = int(self.model.jnt_qposadr[joint_id])
                qpos = float(self.data.qpos[qpos_address])
                if name == "gripper":
                    lower, upper = (
                        float(value)
                        for value in self.model.actuator_ctrlrange[actuator_id]
                    )
                    result[name] = (
                        100.0 * (qpos - lower) / (upper - lower)
                        if upper > lower
                        else 0.0
                    )
                else:
                    result[name] = math.degrees(qpos)
            return result
        except (AttributeError, IndexError, TypeError):
            # Minimal injected test models may not expose joint address tables.
            return dict(
                zip(
                    joint_names,
                    _sample_positions(fallback_sample, joint_names),
                    strict=True,
                )
            )

    def _viewer_context(self, enabled: bool):
        if not enabled:
            return contextlib.nullcontext(None)
        # Importing the viewer is intentionally delayed because macOS requires
        # scripts that launch it to run with ``mjpython``.
        import mujoco.viewer

        return mujoco.viewer.launch_passive(self.model, self.data)

    def execute(
        self,
        plan: "MotionPlan",
        *,
        realtime: bool = False,
        viewer: bool = False,
        viewer_hold_s: float | None = None,
        final_settle_s: float = 0.25,
        reset_to_plan_start: bool = True,
        start_tolerance: float = 0.5,
        final_tracking_tolerance: float = 0.75,
    ) -> ExecutionReport:
        """Dynamically execute ``plan`` using position controls and ``mj_step``.

        ``reset_to_plan_start=True`` sets ``qpos`` only once, before execution,
        so an independently loaded scene starts from the state for which the
        trajectory was planned. With it disabled, the existing simulation state
        must already match the first sample within ``start_tolerance`` (degrees
        for arm joints and calibrated units for the gripper).

        When ``viewer=True``, the final pose remains visible until the viewer is
        closed. Set ``viewer_hold_s`` to a finite duration, including zero, to
        close automatically instead.
        """

        if viewer_hold_s is not None:
            viewer_hold_s = _finite_nonnegative_real(
                viewer_hold_s,
                "viewer_hold_s",
            )
        final_settle_s = _finite_nonnegative_real(
            final_settle_s,
            "final_settle_s",
        )
        start_tolerance = _finite_nonnegative_real(
            start_tolerance,
            "start_tolerance",
        )
        final_tracking_tolerance = _finite_nonnegative_real(
            final_tracking_tolerance,
            "final_tracking_tolerance",
        )
        self._ensure_loaded()
        joint_names = ALL_JOINT_NAMES
        actuator_ids = self._resolve_actuator_ids(joint_names)
        joint_names, samples = self._validate_plan(plan, actuator_ids)

        timestep = float(self.model.opt.timestep)
        if not math.isfinite(timestep) or timestep <= 0.0:
            raise ValueError("MuJoCo model timestep must be finite and positive")

        if reset_to_plan_start:
            self._initialize_to_first_sample(
                samples[0], joint_names, actuator_ids
            )
        else:
            if not all(
                hasattr(self.model, field)
                for field in ("actuator_trnid", "jnt_qposadr")
            ) or not hasattr(self.data, "qpos"):
                raise ValueError(
                    "Cannot validate the existing simulation start because "
                    "the injected model/data omit qpos address tables"
                )
            measured_start = self._read_joint_positions(
                joint_names, actuator_ids, samples[0]
            )
            planned_start = dict(
                zip(
                    joint_names,
                    _sample_positions(samples[0], joint_names),
                    strict=True,
                )
            )
            mismatches = {
                name: {
                    "planned": planned_start[name],
                    "simulated": measured_start[name],
                }
                for name in joint_names
                if abs(measured_start[name] - planned_start[name])
                > start_tolerance
            }
            if mismatches:
                raise ValueError(
                    "Existing MuJoCo state does not match MotionPlan start "
                    f"within {start_tolerance}: {mismatches}"
                )

        commanded = 0
        start_sim_time = float(self.data.time)
        with self._viewer_context(viewer) as active_viewer:
            for index, sample in enumerate(samples):
                if active_viewer is not None and not active_viewer.is_running():
                    final_positions = self._read_joint_positions(
                        joint_names,
                        actuator_ids,
                        samples[max(0, index - 1)],
                    )
                    return ExecutionReport(
                        backend="mujoco",
                        completed=False,
                        planned_sample_count=len(samples),
                        samples_commanded=commanded,
                        planned_duration_s=float(plan.duration_s),
                        elapsed_s=max(
                            0.0, float(self.data.time) - start_sim_time
                        ),
                        final_joint_positions_deg={
                            name: final_positions[name]
                            for name in ARM_JOINT_NAMES
                        },
                        final_gripper_position=final_positions["gripper"],
                        message="MuJoCo viewer closed before execution completed",
                    )

                self._set_actuator_targets(
                    sample, joint_names, actuator_ids
                )
                commanded += 1

                if index + 1 < len(samples):
                    target_sim_time = (
                        start_sim_time
                        + float(samples[index + 1].time_from_start_s)
                    )
                else:
                    target_sim_time = (
                        start_sim_time
                        + float(plan.duration_s)
                        + final_settle_s
                    )
                while float(self.data.time) + 1e-12 < target_sim_time:
                    tick = time.monotonic()
                    self._mujoco.mj_step(self.model, self.data)
                    if realtime:
                        remaining = timestep - (time.monotonic() - tick)
                        if remaining > 0.0:
                            self.sleeper(remaining)

                if active_viewer is not None:
                    active_viewer.sync()

            if active_viewer is not None:
                hold_started = time.monotonic()
                while active_viewer.is_running():
                    if viewer_hold_s is not None:
                        remaining = (
                            viewer_hold_s
                            - (time.monotonic() - hold_started)
                        )
                        if remaining <= 0.0:
                            break
                        sleep_s = min(1.0 / 60.0, remaining)
                    else:
                        sleep_s = 1.0 / 60.0
                    active_viewer.sync()
                    self.sleeper(sleep_s)

        final_positions = self._read_joint_positions(
            joint_names, actuator_ids, samples[-1]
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
                "simulated": final_positions[name],
                "error": final_positions[name] - expected_final[name],
            }
            for name in joint_names
            if abs(final_positions[name] - expected_final[name])
            > final_tracking_tolerance
        }
        completed = not tracking_errors
        return ExecutionReport(
            backend="mujoco",
            completed=completed,
            planned_sample_count=len(samples),
            samples_commanded=commanded,
            planned_duration_s=float(plan.duration_s),
            elapsed_s=max(0.0, float(self.data.time) - start_sim_time),
            final_joint_positions_deg={
                name: final_positions[name] for name in ARM_JOINT_NAMES
            },
            final_gripper_position=final_positions["gripper"],
            message=(
                "MotionPlan completed in MuJoCo"
                if completed
                else (
                    "MuJoCo did not reach the final MotionPlan sample within "
                    f"{final_tracking_tolerance}: {tracking_errors}"
                )
            ),
            metadata={
                "execution_mode": "dynamic_position_actuators",
                "realtime": realtime,
                "viewer": viewer,
                "viewer_hold_s": viewer_hold_s,
                "reset_to_plan_start": reset_to_plan_start,
                "final_tracking_tolerance": final_tracking_tolerance,
                "tracking_errors": tracking_errors,
            },
        )


# More explicit spelling for callers that prefer the environment in the name.
MuJoCoSimulationDriver = MuJoCoArmDriver
