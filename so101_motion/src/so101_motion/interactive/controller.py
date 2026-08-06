"""Transactional simulation-first Cartesian jog controller."""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Callable, Mapping, Protocol

from ..kinematics import ARM_JOINTS, IKPlanningError
from .frames import (
    camera_plane_error_rad,
    gripper_to_tool_rotation,
    quaternion_xyzw_to_rotation,
    wrap_angle_rad,
)
from .models import (
    CommandDecision,
    ControlIntent,
    DiscreteEvent,
    InteractiveTarget,
    OrientationMode,
    ReasonCode,
    ResolvedPose,
)
from .online_limiter import JawTargetIntegrator, JointChordLimiter
from .semantic_ik import SemanticIKResolver


class SparseDispatcher(Protocol):
    def __call__(self, action: Mapping[str, float]) -> Mapping[str, float]: ...


TargetSafetyValidator = Callable[
    [Mapping[str, float], Mapping[str, float]], None
]


class InteractiveSafetyError(RuntimeError):
    def __init__(self, reason_code: ReasonCode, message: str) -> None:
        super().__init__(message)
        self.reason_code = reason_code


class InteractiveController:
    """Commit a user target only after IK, limiting, safety, and dispatch pass.

    The controller is deliberately backend-neutral.  In this first slice it is
    intended for :class:`PersistentMuJoCoSession`; a future hardware adapter
    must route the same sparse packet through the sole hardware I/O executor.
    """

    def __init__(
        self,
        resolver: SemanticIKResolver,
        joint_limiter: JointChordLimiter,
        jaw_integrator: JawTargetIntegrator,
        *,
        safety_validator: TargetSafetyValidator | None = None,
        change_tolerance: float = 1e-9,
        down_tolerance_rad: float = math.radians(2.0),
        camera_plane_tolerance_rad: float = math.radians(2.0),
        max_rate_resolves: int = 4,
        rate_progress_tolerance: float = 1e-9,
        max_pending_translation_m: float = 0.002,
    ) -> None:
        if tuple(joint_limiter.joint_names) != ARM_JOINTS:
            raise ValueError("joint_limiter must use the standard five SO-101 joints")
        if not math.isfinite(change_tolerance) or change_tolerance < 0.0:
            raise ValueError("change_tolerance must be finite and non-negative")
        if down_tolerance_rad <= 0.0 or camera_plane_tolerance_rad <= 0.0:
            raise ValueError("lock tolerances must be positive")
        if max_rate_resolves < 1:
            raise ValueError("max_rate_resolves must be positive")
        if (
            not math.isfinite(rate_progress_tolerance)
            or not 0.0 < rate_progress_tolerance < 1.0
        ):
            raise ValueError("rate_progress_tolerance must be within (0, 1)")
        if (
            not math.isfinite(max_pending_translation_m)
            or max_pending_translation_m <= 0.0
        ):
            raise ValueError("max_pending_translation_m must be positive and finite")
        self.resolver = resolver
        self.joint_limiter = joint_limiter
        self.jaw_integrator = jaw_integrator
        self.safety_validator = safety_validator
        self.change_tolerance = change_tolerance
        self.down_tolerance_rad = down_tolerance_rad
        self.camera_plane_tolerance_rad = camera_plane_tolerance_rad
        self.max_rate_resolves = max_rate_resolves
        self.rate_progress_tolerance = rate_progress_tolerance
        self.max_pending_translation_m = max_pending_translation_m
        self.accepted_target: InteractiveTarget | None = None
        self.accepted_joints: dict[str, float] | None = None
        self.effective_dispatched_target: dict[str, float] | None = None
        self._pending_translation_W_m = (0.0, 0.0, 0.0)

    @property
    def initialized(self) -> bool:
        return self.accepted_target is not None

    def initialize(self, measured: Mapping[str, float]) -> InteractiveTarget:
        missing = sorted(set((*ARM_JOINTS, "gripper")) - set(measured))
        if missing:
            raise ValueError(f"measured is missing {missing}")
        target = self.resolver.latch_from_measured(
            measured,
            jaw_position=float(measured["gripper"]),
        )
        self.accepted_target = target
        self.accepted_joints = {name: float(measured[name]) for name in ARM_JOINTS}
        self.effective_dispatched_target = {
            name: float(measured[name]) for name in (*ARM_JOINTS, "gripper")
        }
        self.joint_limiter.reset()
        self.jaw_integrator.reset(float(measured["gripper"]))
        self._pending_translation_W_m = (0.0, 0.0, 0.0)
        return target

    @property
    def pending_translation_W_m(self) -> tuple[float, float, float]:
        return self._pending_translation_W_m

    def _require_state(self) -> tuple[InteractiveTarget, dict[str, float], dict[str, float]]:
        if (
            self.accepted_target is None
            or self.accepted_joints is None
            or self.effective_dispatched_target is None
        ):
            raise RuntimeError("controller must be initialized from a measured pose")
        return (
            self.accepted_target,
            self.accepted_joints,
            self.effective_dispatched_target,
        )

    def _decision(
        self,
        *,
        accepted: bool,
        reason: ReasonCode,
        message: str,
        desired: InteractiveTarget | None = None,
        resolved: ResolvedPose | None = None,
        action: Mapping[str, float] | None = None,
    ) -> CommandDecision:
        current, _, _ = self._require_state()
        return CommandDecision(
            accepted=accepted,
            reason_code=reason,
            message=message,
            user_desired_target=current if desired is None else desired,
            accepted_achievable_target=current,
            resolved_pose=resolved,
            sparse_action={} if action is None else action,
        )

    def _latch_measured_mode(
        self,
        measured: Mapping[str, float],
        mode: OrientationMode,
    ) -> InteractiveTarget:
        current, _, _ = self._require_state()
        return self.resolver.latch_from_measured(
            measured,
            jaw_position=self.jaw_integrator.accepted_position,
            orientation_mode=mode,
            previous_azimuth_rad=current.free_azimuth_rad,
        )

    def _handle_mode_events(
        self,
        events: tuple[DiscreteEvent, ...],
        measured: Mapping[str, float],
    ) -> CommandDecision | None:
        current, _, _ = self._require_state()
        if DiscreteEvent.SOFTWARE_ABORT in events:
            return self._decision(
                accepted=False,
                reason=ReasonCode.NO_CHANGE,
                message="software abort requested; motion owner must invalidate its epoch",
            )

        mode_events = [
            event
            for event in events
            if event
            in {
                DiscreteEvent.TOGGLE_POSITION_ONLY,
                DiscreteEvent.TOGGLE_DOWN_LOCK,
                DiscreteEvent.TOGGLE_CAMERA_LOCK,
            }
        ]
        if len(mode_events) > 1:
            return self._decision(
                accepted=False,
                reason=ReasonCode.NO_CHANGE,
                message="multiple orientation-mode toggles in one tick were rejected",
            )
        if mode_events:
            self._pending_translation_W_m = (0.0, 0.0, 0.0)
            # A mode change re-anchors the semantic target at the measured
            # pose. Carrying the prior mode's virtual joint velocity and
            # effective command latch across that re-anchor can classify every
            # first command in the new mode as a perpetual direction reversal.
            self.accepted_joints = {
                name: float(measured[name]) for name in ARM_JOINTS
            }
            self.effective_dispatched_target = {
                name: float(measured[name])
                for name in (*ARM_JOINTS, "gripper")
            }
            self.joint_limiter.reset()
        if not mode_events:
            return None
        event = mode_events[0]

        if event is DiscreteEvent.TOGGLE_POSITION_ONLY:
            if current.orientation_mode is OrientationMode.STRAIGHT_DOWN_LOCKED:
                return self._decision(
                    accepted=False,
                    reason=ReasonCode.DOWN_LOCK_ACTIVE,
                    message="down lock is active; only R can unlock it",
                )
            if current.orientation_mode is OrientationMode.CAMERA_PLANE_LOCKED:
                return self._decision(
                    accepted=False,
                    reason=ReasonCode.CAMERA_PLANE_LOCK_ACTIVE,
                    message="camera-plane lock is active; only T can unlock it",
                )
            next_mode = (
                OrientationMode.ELEVATION_ROLL
                if current.orientation_mode is OrientationMode.POSITION_ONLY
                else OrientationMode.POSITION_ONLY
            )
            self.accepted_target = self._latch_measured_mode(measured, next_mode)
            return self._decision(
                accepted=True,
                reason=ReasonCode.OK,
                message=f"orientation mode changed to {next_mode.value}",
            )

        if event is DiscreteEvent.TOGGLE_DOWN_LOCK:
            if current.orientation_mode is OrientationMode.CAMERA_PLANE_LOCKED:
                return self._decision(
                    accepted=False,
                    reason=ReasonCode.CAMERA_PLANE_LOCK_ACTIVE,
                    message="camera-plane lock is active; only T can unlock it",
                )
            measured_target = self._latch_measured_mode(
                measured, OrientationMode.ELEVATION_ROLL
            )
            if current.orientation_mode is OrientationMode.STRAIGHT_DOWN_LOCKED:
                self.accepted_target = measured_target
                return self._decision(
                    accepted=True,
                    reason=ReasonCode.OK,
                    message="straight-down lock released",
                )
            if abs(measured_target.elevation_rad + math.pi / 2.0) > self.down_tolerance_rad:
                return self._decision(
                    accepted=False,
                    reason=ReasonCode.NO_CHANGE,
                    message="gripper is not within the straight-down lock tolerance",
                )
            rotation = quaternion_xyzw_to_rotation(
                measured_target.orientation_quaternion_xyzw
            )
            tool = gripper_to_tool_rotation(rotation)
            heading = math.atan2(float(tool[1, 0]), float(tool[0, 0]))
            self.accepted_target = replace(
                measured_target,
                orientation_mode=OrientationMode.STRAIGHT_DOWN_LOCKED,
                down_lock_heading_rad=heading,
            )
            return self._decision(
                accepted=True,
                reason=ReasonCode.OK,
                message="straight-down world orientation locked",
            )

        if current.orientation_mode is OrientationMode.STRAIGHT_DOWN_LOCKED:
            return self._decision(
                accepted=False,
                reason=ReasonCode.DOWN_LOCK_ACTIVE,
                message="down lock is active; only R can unlock it",
            )
        if self.resolver.camera_rotation_GK is None:
            return self._decision(
                accepted=False,
                reason=ReasonCode.CAMERA_EXTRINSIC_UNAVAILABLE,
                message="camera-plane lock requires a calibrated camera extrinsic",
            )
        measured_target = self._latch_measured_mode(
            measured, OrientationMode.ELEVATION_ROLL
        )
        if current.orientation_mode is OrientationMode.CAMERA_PLANE_LOCKED:
            self.accepted_target = measured_target
            return self._decision(
                accepted=True,
                reason=ReasonCode.OK,
                message="camera-plane lock released",
            )
        rotation = quaternion_xyzw_to_rotation(
            measured_target.orientation_quaternion_xyzw
        )
        error, branch = camera_plane_error_rad(
            rotation, self.resolver.camera_rotation_GK
        )
        if error > self.camera_plane_tolerance_rad:
            return self._decision(
                accepted=False,
                reason=ReasonCode.NO_CHANGE,
                message="camera plane is not within the lock-entry tolerance",
            )
        self.accepted_target = replace(
            measured_target,
            orientation_mode=OrientationMode.CAMERA_PLANE_LOCKED,
            camera_normal_sign=branch,
        )
        return self._decision(
            accepted=True,
            reason=ReasonCode.OK,
            message="camera plane locked; in-plane yaw remains free",
        )

    def apply_mode_event(
        self,
        event: DiscreteEvent,
        measured: Mapping[str, float],
    ) -> CommandDecision:
        """Apply one non-motion orientation-mode event after preflight.

        Session runtimes use this to latch a lock immediately after its
        alignment trajectory reaches the measured endpoint.  It never plans
        or dispatches actuator motion.
        """

        decision = self._handle_mode_events((event,), measured)
        if decision is None:
            raise ValueError(f"{event.value} is not an orientation-mode event")
        return decision

    def _provisional_target(
        self,
        intent: ControlIntent,
        jaw_position: float,
        dt_s: float,
    ) -> InteractiveTarget:
        current, _, _ = self._require_state()
        translation_active = any(
            abs(float(value)) > 0.0
            for value in intent.translation_velocity_W_m_s
        )
        position = tuple(
            current.position_W_m[index]
            + (self._pending_translation_W_m[index] if translation_active else 0.0)
            + intent.translation_velocity_W_m_s[index] * dt_s
            for index in range(3)
        )
        elevation = current.elevation_rad
        roll = current.tool_roll_rad
        if current.orientation_mode is OrientationMode.ELEVATION_ROLL:
            elevation = max(
                -math.pi / 2.0,
                min(
                    math.pi / 2.0,
                    elevation + intent.elevation_rate_rad_s * dt_s,
                ),
            )
            roll = wrap_angle_rad(roll + intent.tool_roll_rate_rad_s * dt_s)
        return replace(
            current,
            position_W_m=position,
            elevation_rad=elevation,
            tool_roll_rad=roll,
            jaw_position=jaw_position,
        )

    def _retain_pending_translation(
        self,
        current: InteractiveTarget,
        desired: InteractiveTarget,
        intent: ControlIntent,
    ) -> float:
        """Retain a bounded unresolved Cartesian request for a later key tick.

        LeRobot IK can legitimately return no actuator change for a sub-mm
        Cartesian request, or fail to converge for one very small step at a
        difficult pose. Repeating the key used to retry the identical step
        forever because the accepted semantic target never moved. Preserve
        only the translation residual, cap it tightly, and retry it when a
        translation key is next active. Orientation, joint-limit, camera, and
        dispatch failures are never accumulated here.
        """

        if not any(
            abs(float(value)) > 0.0
            for value in intent.translation_velocity_W_m_s
        ):
            return math.sqrt(
                sum(value * value for value in self._pending_translation_W_m)
            )
        residual = tuple(
            desired.position_W_m[index] - current.position_W_m[index]
            for index in range(3)
        )
        norm = math.sqrt(sum(value * value for value in residual))
        if norm > self.max_pending_translation_m:
            scale = self.max_pending_translation_m / norm
            residual = tuple(value * scale for value in residual)
            norm = self.max_pending_translation_m
        self._pending_translation_W_m = residual
        return norm

    def _resolve_with_step_backoff(
        self,
        target: InteractiveTarget,
        current: InteractiveTarget,
        current_joints: Mapping[str, float],
        *,
        allow_backoff: bool,
        preserve_wrist_roll: bool = False,
    ) -> tuple[ResolvedPose, InteractiveTarget, float]:
        """Resolve a jog, shrinking a failed Cartesian or orientation step.

        A slow control tick can turn a velocity command into a several-mm IK
        target. Near some valid SO-101 poses, a 1--2 mm lateral target converges
        while a 4--10 mm target from the same seed does not. Try bounded smaller
        fractions before retaining a genuinely sub-resolution request.
        """

        try:
            return (
                self.resolver.resolve(
                    target,
                    seed_joint_positions_deg=current_joints,
                    locked_joint_positions_deg=(
                        {"wrist_roll": float(current_joints["wrist_roll"])}
                        if preserve_wrist_roll
                        else None
                    ),
                ),
                target,
                1.0,
            )
        except IKPlanningError as original:
            if not allow_backoff:
                raise
            # Maximum-speed input can represent about 20 mm after a slow
            # physical tick.  Near a constrained but still movable pose the
            # official IK may only converge for a sub-millimeter step.  Keep
            # halving to 1/64 instead of incorrectly reporting the entire
            # Cartesian direction as unreachable.  This remains bounded and
            # every accepted candidate still passes the normal limiter and
            # full safety validation below.
            for scale in (
                0.5,
                0.25,
                0.125,
                0.0625,
                0.03125,
                0.015625,
            ):
                candidate = self._shrink_target(current, target, scale)
                try:
                    return (
                        self.resolver.resolve(
                            candidate,
                            seed_joint_positions_deg=current_joints,
                            locked_joint_positions_deg=(
                                {"wrist_roll": float(current_joints["wrist_roll"])}
                                if preserve_wrist_roll
                                else None
                            ),
                        ),
                        candidate,
                        scale,
                    )
                except IKPlanningError:
                    continue
            raise original

    def _shrink_target(
        self,
        current: InteractiveTarget,
        desired: InteractiveTarget,
        progress: float,
    ) -> InteractiveTarget:
        position = tuple(
            current.position_W_m[index]
            + progress * (desired.position_W_m[index] - current.position_W_m[index])
            for index in range(3)
        )
        if desired.orientation_mode is OrientationMode.ELEVATION_ROLL:
            elevation = current.elevation_rad + progress * (
                desired.elevation_rad - current.elevation_rad
            )
            roll = wrap_angle_rad(
                current.tool_roll_rad
                + progress * wrap_angle_rad(desired.tool_roll_rad - current.tool_roll_rad)
            )
        else:
            elevation = desired.elevation_rad
            roll = desired.tool_roll_rad
        jaw = current.jaw_position + progress * (
            desired.jaw_position - current.jaw_position
        )
        return replace(
            desired,
            position_W_m=position,
            elevation_rad=elevation,
            tool_roll_rad=roll,
            jaw_position=jaw,
        )

    def _arm_changed(self, target: InteractiveTarget) -> bool:
        current, _, _ = self._require_state()
        return any(
            abs(target.position_W_m[index] - current.position_W_m[index])
            > self.change_tolerance
            for index in range(3)
        ) or (
            current.orientation_mode is OrientationMode.ELEVATION_ROLL
            and (
                abs(target.elevation_rad - current.elevation_rad) > self.change_tolerance
                or abs(wrap_angle_rad(target.tool_roll_rad - current.tool_roll_rad))
                > self.change_tolerance
            )
        )

    def step(
        self,
        intent: ControlIntent,
        *,
        measured: Mapping[str, float],
        dt_s: float,
        dispatch: SparseDispatcher,
    ) -> CommandDecision:
        current, current_joints, effective = self._require_state()
        if not math.isfinite(dt_s) or dt_s <= 0.0:
            raise ValueError("dt_s must be positive and finite")
        mode_decision = self._handle_mode_events(intent.discrete_events, measured)
        if mode_decision is not None:
            return mode_decision
        unsupported = set(intent.discrete_events) & {
            DiscreteEvent.ALIGN_STRAIGHT_DOWN,
            DiscreteEvent.ALIGN_CAMERA_PLANE,
            DiscreteEvent.REQUEST_HOME,
            DiscreteEvent.REQUEST_FOLD,
        }
        if unsupported:
            return self._decision(
                accepted=False,
                reason=ReasonCode.PRESET_UNAVAILABLE,
                message=(
                    "orientation/preset shortcuts must be preflighted and executed "
                    "by the session transition coordinator"
                ),
            )
        if not intent.input_fresh:
            return self._decision(
                accepted=False,
                reason=ReasonCode.INPUT_HEARTBEAT_LOST,
                message="input heartbeat/focus is stale; no command was sent",
            )

        jaw_proposal = self.jaw_integrator.propose(
            close_velocity_units_s=intent.jaw_velocity_units_s,
            dt_s=dt_s,
        )
        desired = self._provisional_target(
            intent, jaw_proposal.commanded_position, dt_s
        )
        translation_active = any(
            abs(float(value)) > 0.0
            for value in intent.translation_velocity_W_m_s
        )
        pure_translation = (
            translation_active
            and abs(intent.elevation_rate_rad_s) <= self.change_tolerance
            and abs(intent.tool_roll_rate_rad_s) <= self.change_tolerance
            and abs(intent.jaw_velocity_units_s) <= self.change_tolerance
        )
        elevation_active = (
            abs(intent.elevation_rate_rad_s) > self.change_tolerance
        )
        preserve_wrist_roll = (
            (translation_active or elevation_active)
            and abs(intent.tool_roll_rate_rad_s) <= self.change_tolerance
            and current.orientation_mode is not OrientationMode.STRAIGHT_DOWN_LOCKED
        )
        arm_changed = self._arm_changed(desired)
        jaw_changed = (
            abs(jaw_proposal.commanded_position - current.jaw_position)
            > self.change_tolerance
        )
        if not arm_changed and not jaw_changed:
            self.joint_limiter.brake(dt_s=dt_s)
            if pure_translation:
                pending_norm = self._retain_pending_translation(
                    current, desired, intent
                )
                return self._decision(
                    accepted=True,
                    reason=ReasonCode.NO_CHANGE,
                    message=(
                        "sub-millimeter Cartesian intent retained "
                        f"({pending_norm * 1000.0:.3f} mm pending)"
                    ),
                    desired=desired,
                )
            return self._decision(
                accepted=True,
                reason=ReasonCode.NO_CHANGE,
                message="no accepted target change",
                desired=desired,
            )

        resolved: ResolvedPose | None = None
        limiter_proposal = None
        bounded_target = desired
        translation_backoff_scale = 1.0
        if arm_changed:
            try:
                for _ in range(self.max_rate_resolves):
                    resolved, bounded_target, backoff_scale = (
                        self._resolve_with_step_backoff(
                            bounded_target,
                            current,
                            current_joints,
                            allow_backoff=True,
                            preserve_wrist_roll=preserve_wrist_roll,
                        )
                    )
                    translation_backoff_scale *= backoff_scale
                    limiter_proposal = self.joint_limiter.propose(
                        current_joints,
                        resolved.joint_positions_deg,
                        dt_s=dt_s,
                    )
                    if not limiter_proposal.feasible or limiter_proposal.progress <= 0.0:
                        self.joint_limiter.brake(dt_s=dt_s)
                        return self._decision(
                            accepted=True,
                            reason=ReasonCode.NO_CHANGE,
                            message=(
                                "direction reversal is braking the previous joint "
                                "chord; hold the key to continue"
                            ),
                            desired=desired,
                        )
                    if (
                        not limiter_proposal.limited
                        or limiter_proposal.progress
                        >= 1.0 - self.rate_progress_tolerance
                    ):
                        # Numerical IK/re-solve noise can leave a part-per-billion
                        # remainder even though the chord has converged. Treating
                        # that remainder as a new braking cycle makes a held key
                        # stall forever. The tolerance is dimensionless and does
                        # not bypass any position or camera-boundary validation.
                        break
                    bounded_target = self._shrink_target(
                        current, bounded_target, limiter_proposal.progress
                    )
                else:
                    self.joint_limiter.brake(dt_s=dt_s)
                    return self._decision(
                        accepted=True,
                        reason=ReasonCode.NO_CHANGE,
                        message=(
                            "joint limiter is braking at the current setpoint; "
                            "hold the key to continue"
                        ),
                        desired=desired,
                    )
                assert resolved is not None and limiter_proposal is not None
            except IKPlanningError as exc:
                self.joint_limiter.brake(dt_s=dt_s)
                if pure_translation:
                    pending_norm = self._retain_pending_translation(
                        current, desired, intent
                    )
                    return self._decision(
                        accepted=True,
                        reason=ReasonCode.NO_CHANGE,
                        message=(
                            "Cartesian IK step retained for accumulation "
                            f"({pending_norm * 1000.0:.3f} mm pending): {exc}"
                        ),
                        desired=desired,
                    )
                return self._decision(
                    accepted=False,
                    reason=ReasonCode.IK_NO_CONVERGENCE,
                    message=str(exc),
                    desired=desired,
                )

        target_joints = current_joints if resolved is None else dict(resolved.joint_positions_deg)
        if self.safety_validator is not None:
            try:
                self.safety_validator(measured, target_joints)
            except InteractiveSafetyError as exc:
                return self._decision(
                    accepted=False,
                    reason=exc.reason_code,
                    message=str(exc),
                    desired=desired,
                )
            except (ValueError, RuntimeError) as exc:
                return self._decision(
                    accepted=False,
                    reason=ReasonCode.JOINT_LIMIT,
                    message=str(exc),
                    desired=desired,
                )

        sparse_action: dict[str, float] = {}
        if resolved is not None:
            for name in ARM_JOINTS:
                value = float(resolved.joint_positions_deg[name])
                if abs(value - effective[name]) > self.change_tolerance:
                    sparse_action[f"{name}.pos"] = value
        else:
            self.joint_limiter.brake(dt_s=dt_s)
        if jaw_changed:
            sparse_action["gripper.pos"] = jaw_proposal.commanded_position
        if not sparse_action:
            if arm_changed:
                self.joint_limiter.brake(dt_s=dt_s)
            if arm_changed and pure_translation and resolved is not None:
                pending_norm = self._retain_pending_translation(
                    current, desired, intent
                )
                return self._decision(
                    accepted=True,
                    reason=ReasonCode.NO_CHANGE,
                    message=(
                        "Cartesian target resolved below actuator resolution; "
                        f"{pending_norm * 1000.0:.3f} mm retained"
                    ),
                    desired=desired,
                    resolved=resolved,
                )
            return self._decision(
                accepted=True,
                reason=ReasonCode.NO_CHANGE,
                message=(
                    "joint limiter is braking at the current setpoint; "
                    "hold the key to continue"
                    if arm_changed
                    else "resolved target matches the effective command latch"
                ),
                desired=desired,
                resolved=resolved,
            )

        try:
            returned = dict(dispatch(sparse_action))
        except TimeoutError as exc:
            return self._decision(
                accepted=False,
                reason=ReasonCode.IK_DEADLINE,
                message=str(exc),
                desired=desired,
                resolved=resolved,
            )
        except Exception as exc:
            return self._decision(
                accepted=False,
                reason=ReasonCode.DISPATCH_FAILED,
                message=f"{type(exc).__name__}: {exc}",
                desired=desired,
                resolved=resolved,
            )
        missing = sorted(set(sparse_action) - set(returned))
        extra = sorted(set(returned) - set(sparse_action))
        changed = {
            name: {"requested": value, "returned": returned.get(name)}
            for name, value in sparse_action.items()
            if name in returned
            and abs(float(returned[name]) - value) > self.change_tolerance
        }
        if missing or changed or extra:
            for feature_name, value in returned.items():
                joint_name = feature_name[:-4]
                if feature_name.endswith(".pos") and joint_name in effective:
                    effective[joint_name] = float(value)
            return self._decision(
                accepted=False,
                reason=ReasonCode.ACTION_ALTERED,
                message=(
                    "dispatch altered the action: "
                    f"missing={missing}, extra={extra}, changed={changed}"
                ),
                desired=desired,
                resolved=resolved,
                action=returned,
            )

        for feature_name, value in returned.items():
            effective[feature_name[:-4]] = float(value)
        if limiter_proposal is not None:
            self.joint_limiter.commit(limiter_proposal)
            self.accepted_joints = dict(resolved.joint_positions_deg)
            if translation_active:
                self._pending_translation_W_m = (0.0, 0.0, 0.0)
        if jaw_changed:
            self.jaw_integrator.commit(jaw_proposal)

        if resolved is not None:
            latched = self.resolver.latch_from_measured(
                {
                    **resolved.joint_positions_deg,
                    "gripper": jaw_proposal.commanded_position,
                },
                jaw_position=jaw_proposal.commanded_position,
                orientation_mode=current.orientation_mode,
                previous_azimuth_rad=(
                    resolved.chosen_free_angle_rad
                    if resolved.chosen_free_angle_rad is not None
                    else current.free_azimuth_rad
                ),
            )
            if current.orientation_mode is OrientationMode.STRAIGHT_DOWN_LOCKED:
                latched = replace(
                    latched,
                    orientation_mode=current.orientation_mode,
                    orientation_quaternion_xyzw=current.orientation_quaternion_xyzw,
                    down_lock_heading_rad=current.down_lock_heading_rad,
                )
            elif current.orientation_mode is OrientationMode.CAMERA_PLANE_LOCKED:
                latched = replace(
                    latched,
                    orientation_mode=current.orientation_mode,
                    camera_normal_sign=current.camera_normal_sign,
                    preferred_camera_in_plane_yaw_rad=(
                        resolved.chosen_free_angle_rad
                    ),
                )
            self.accepted_target = latched
        else:
            self.accepted_target = replace(
                current, jaw_position=jaw_proposal.commanded_position
            )

        return CommandDecision(
            accepted=True,
            reason_code=ReasonCode.OK,
            message=(
                "validated sparse setpoint dispatched after IK step "
                f"backoff ({translation_backoff_scale:.3f}x)"
                if translation_backoff_scale < 1.0
                else "validated sparse setpoint dispatched"
            ),
            user_desired_target=desired,
            accepted_achievable_target=self.accepted_target,
            resolved_pose=resolved,
            sparse_action=returned,
        )
