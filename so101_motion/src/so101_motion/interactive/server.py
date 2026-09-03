"""Loopback-only FastAPI server shared by simulation and physical runtimes."""

import argparse
import asyncio
import contextlib
import hmac
import json
import logging
import math
import secrets
import threading
import time
from collections import OrderedDict
from urllib.parse import parse_qs, urlparse
from dataclasses import replace
from pathlib import Path
from typing import Awaitable, Callable, Mapping

from ..kinematics import ARM_JOINTS, SO101MotionPlanner
from ..models import ARM_JOINT_NAMES, MotionLimits
from ..safety import WristCameraSafetyBoundary
from .controller import InteractiveController, InteractiveSafetyError
from .input_router import BrowserInputRouter, InputRouterConfig
from .leader_control import arm_pose_skeleton
from .models import DiscreteEvent, ReasonCode
from .motion_lease import MotionLease
from .mujoco_session import PersistentMuJoCoSession
from .online_limiter import JawTargetIntegrator, JointChordLimiter
from .replay import ReplayCoordinator
from .semantic_ik import SemanticIKResolver
from .transitions import (
    ActiveTransition,
    bounded_transition_return,
    home_wrist_roll_reference_deg,
    plan_preset_transition,
    plan_wrist_roll_transition,
    transition_rejection_reason,
)
from .workflow import SessionWorkflow
from .artifacts import PresetArtifact, load_artifact


LOGGER = logging.getLogger(__name__)
MAX_UI_CLIENTS = 8
MAX_WEBSOCKET_MESSAGE_BYTES = 16_384
MAX_AUTH_BODY_BYTES = 4_096


START_POSE = {
    "shoulder_pan": 0.0,
    "shoulder_lift": -50.0,
    "elbow_flex": 65.0,
    "wrist_flex": 0.0,
    "wrist_roll": 0.0,
    "gripper": 3.36,
}

PRESET_MAX_SPEED_DEG_S = 30.0
PRESET_MAX_ACCELERATION_DEG_S2 = 120.0


class SimulationRuntime:
    """Own the fixed-rate controller and one persistent MuJoCo environment."""

    def __init__(
        self,
        *,
        urdf_path: Path,
        scene_path: Path,
        camera_boundary_path: Path | None,
        calibration_path: Path | None,
        control_rate_hz: float = 30.0,
        viewer: bool = False,
        home_preset_path: Path | None = None,
        fold_preset_path: Path | None = None,
    ) -> None:
        self.control_rate_hz = float(control_rate_hz)
        self.planner = SO101MotionPlanner(urdf_path)
        self.resolver = SemanticIKResolver(self.planner)
        self.motion_lease = MotionLease()
        self.session = PersistentMuJoCoSession(
            scene_path,
            control_rate_hz=self.control_rate_hz,
            motion_lease=self.motion_lease,
        )
        self.session.connect(viewer=viewer)
        self.session.reset_to_pose(START_POSE)
        initial_measured = self.session.observe_joint_positions()
        self.router = BrowserInputRouter(
            InputRouterConfig(require_deadman=False, heartbeat_timeout_s=1.0)
        )
        self.camera_boundary = None
        if camera_boundary_path is not None:
            self.camera_boundary = WristCameraSafetyBoundary.load(
                camera_boundary_path
            )
            self.camera_boundary.validate_kinematics(self.planner)
            if calibration_path is not None:
                self.camera_boundary.validate_motor_calibration(calibration_path)

        def validate_segment(
            measured: Mapping[str, float], target: Mapping[str, float]
        ) -> None:
            if self.camera_boundary is None:
                return
            assessment = self.camera_boundary.assess_joint_segment(
                self.planner, measured, target
            )
            if assessment.hazardous:
                raise InteractiveSafetyError(
                    ReasonCode.CAMERA_BOUNDARY,
                    "Wrist-camera boundary rejected the solved joint segment "
                    f"at fraction {assessment.first_hazard_fraction}",
                )

        self._validate_segment = validate_segment

        self.controller = InteractiveController(
            self.resolver,
            JointChordLimiter(
                ARM_JOINT_NAMES,
                max_speed=30.0,
                max_acceleration=120.0,
            ),
            JawTargetIntegrator(
                open_endpoint_units=100.0,
                close_endpoint_units=0.0,
                max_speed_units_s=120.0,
                max_acceleration_units_s2=240.0,
                initial_position=initial_measured["gripper"],
            ),
            safety_validator=validate_segment,
        )
        self.controller.initialize(initial_measured)
        self.workflow = SessionWorkflow(
            limits=MotionLimits(
                control_rate_hz=self.control_rate_hz,
                max_joint_speed_deg_s=10.0,
                max_joint_acceleration_deg_s2=20.0,
            )
        )
        self.replay = ReplayCoordinator(simulation=self.session)
        self._controller_event_sequence = 0
        self.presets = {
            name: load_artifact(path, PresetArtifact)
            for name, path in {
                "home": home_preset_path,
                "fold": fold_preset_path,
            }.items()
            if path is not None
        }
        if "home" not in self.presets:
            home_arm = {
                name: float(START_POSE[name]) for name in ARM_JOINT_NAMES
            }
            self.presets["home"] = PresetArtifact(
                name="home",
                robot_id="simulation",
                joint_positions_deg=home_arm,
                gripper_position=None,
                gripper_policy="preserve",
                entry_anchor_deg={
                    name: float(initial_measured[name]) for name in ARM_JOINT_NAMES
                },
                allowed_entry_region_deg={
                    name: tuple(float(value) for value in self.planner.joint_limits_deg[name])
                    for name in ARM_JOINT_NAMES
                },
                motion_limits=MotionLimits(
                    control_rate_hz=self.control_rate_hz,
                    max_joint_speed_deg_s=10.0,
                    max_joint_acceleration_deg_s2=20.0,
                ),
                verification_notes="Built-in simulation IK-ready home pose.",
            )
        self._wrist_roll_reference_deg = home_wrist_roll_reference_deg(self.presets)
        self._active_transition: ActiveTransition | None = None
        self._pending_lock_event: DiscreteEvent | None = None
        self._state_lock = threading.RLock()
        self._input_lock = threading.Lock()
        self._control_client_id: str | None = None
        self._armed = False
        self._lease_epoch: int | None = None
        self._last_decision: dict[str, object] | None = None
        self._last_tick_ns = time.monotonic_ns()
        self._dispatch_deadline_ns = 0
        self._running = True
        self._render_error: str | None = None
        self._marker_kind = "transit"
        self._marker_exactness = "HARD"

    @property
    def control_client_id(self) -> str | None:
        return self._control_client_id

    def register_client(self, client_id: str) -> str:
        if self._control_client_id is None:
            self._control_client_id = client_id
            with self._input_lock:
                self.router.reset_client()
            return "control"
        return "observer"

    def release_client(self, client_id: str) -> None:
        if self._control_client_id == client_id:
            with self._state_lock:
                with self._input_lock:
                    self.router.reset_client()
                self._active_transition = None
                self._pending_lock_event = None
                self.controller.initialize(self.session.observe_joint_positions())
                self._last_decision = {
                    "accepted": False,
                    "reason_code": "INPUT_INACTIVE",
                    "message": "control browser disconnected; motion stopped and simulation remains armed",
                }
            self._control_client_id = None

    def arm(self, client_id: str) -> None:
        if client_id != self._control_client_id:
            raise PermissionError("only the control browser can arm simulation")
        with self._state_lock:
            with self._input_lock:
                self.router.clear()
            if self._armed:
                return
            lease = self.motion_lease.acquire("live_teleop")
            self._lease_epoch = lease.epoch
            self._armed = True

    def disarm(self, reason: str) -> None:
        with self._state_lock:
            if self._armed:
                self.motion_lease.invalidate_and_release()
            self._armed = False
            self._lease_epoch = None
            self._active_transition = None
            self._pending_lock_event = None
            with self._input_lock:
                self.router.clear()
            self._last_decision = {
                "accepted": False,
                "reason_code": "SOFTWARE_ABORT",
                "message": reason,
            }

    def handle_control_message(self, client_id: str, message: Mapping[str, object]) -> None:
        if client_id != self._control_client_id:
            raise PermissionError("observer clients cannot send control input")
        kind = message.get("type")
        if kind == "arm":
            self.arm(client_id)
            return
        if kind == "disarm":
            self.disarm("operator disarmed simulation")
            return
        if kind == "marker_options":
            marker_kind = str(message.get("semantic_kind", "transit")).strip()
            exactness = str(message.get("exactness", "HARD"))
            if not marker_kind or exactness not in {"HARD", "SOFT"}:
                raise ValueError("invalid critical-point marker options")
            self._marker_kind = marker_kind
            self._marker_exactness = exactness
            return
        sequence = message.get("sequence")
        if not isinstance(sequence, int):
            raise ValueError("control message sequence must be an integer")
        with self._input_lock:
            if kind == "heartbeat":
                self.router.heartbeat(
                    sequence=sequence,
                    focus=bool(message.get("focus")),
                    visible=bool(message.get("visible")),
                )
            elif kind == "key_down":
                self.router.key_down(str(message.get("code", "")), sequence=sequence)
            elif kind == "key_up":
                self.router.key_up(str(message.get("code", "")), sequence=sequence)
            elif kind == "key_state_snapshot":
                codes = message.get("pressed_codes", [])
                if not isinstance(codes, list):
                    raise ValueError("pressed_codes must be a list")
                self.router.key_state_snapshot(codes, sequence=sequence)
            else:
                raise ValueError(f"unknown control message type {kind!r}")

    def _dispatch(self, action: Mapping[str, float]) -> Mapping[str, float]:
        if not self._armed or self._lease_epoch is None:
            raise RuntimeError("simulation is not armed")
        if time.monotonic_ns() > self._dispatch_deadline_ns:
            raise TimeoutError("IK/control deadline elapsed before dispatch")
        return self.session.dispatch_sparse(
            action,
            owner="live_teleop",
            motion_lease_epoch=self._lease_epoch,
        )

    def _tick_sync(self, intent, dt_s: float) -> None:
        with self._state_lock:
            if self._armed and DiscreteEvent.SOFTWARE_ABORT in intent.discrete_events:
                self.disarm("operator requested software abort")
                return
            if self._armed and not intent.input_fresh:
                measured = self.session.observe_joint_positions()
                self._active_transition = None
                self._pending_lock_event = None
                self.controller.initialize(measured)
                self._last_decision = {
                    "accepted": False,
                    "reason_code": "INPUT_INACTIVE",
                    "message": "browser input inactive; motion stopped and simulation remains armed",
                }
                return
            if not self._armed:
                # Offline workflow actions remain useful without a motion lease.
                measured = self.session.observe_joint_positions()
                self._handle_workflow_events(intent.discrete_events, measured)
                return
            measured = self.session.observe_joint_positions()
            self._dispatch_deadline_ns = time.monotonic_ns() + int(0.20e9)
            self._handle_workflow_events(intent.discrete_events, measured)
            if not self._armed:
                return
            if self._active_transition is None:
                self._start_transition_if_requested(intent.discrete_events, measured)
                if self._active_transition is not None:
                    return
            if self._active_transition is not None:
                effective = self.controller.effective_dispatched_target or measured
                action = self._active_transition.next_sparse(measured)
                if action:
                    returned = dict(self._dispatch(action))
                    try:
                        returned = bounded_transition_return(action, returned, measured)
                    except ValueError as exc:
                        self.disarm(f"transition dispatch was unsafe: {exc}")
                        return
                    effective.update({name.removesuffix(".pos"): value for name, value in returned.items()})
                if self._active_transition.complete:
                    name = self._active_transition.name
                    self._active_transition = None
                    arrived = self.session.observe_joint_positions()
                    self.controller.initialize(arrived)
                    lock_event = self._pending_lock_event
                    self._pending_lock_event = None
                    lock_decision = (
                        None
                        if lock_event is None
                        else self.controller.apply_mode_event(lock_event, arrived)
                    )
                    self._last_decision = {
                        "accepted": (
                            True if lock_decision is None else lock_decision.accepted
                        ),
                        "reason_code": (
                            "OK"
                            if lock_decision is None
                            else lock_decision.reason_code.value
                        ),
                        "message": (
                            f"{name} transition completed"
                            if lock_decision is None
                            else f"{name} transition completed; {lock_decision.message}"
                        ),
                    }
                return
            handled = {
                DiscreteEvent.WRIST_ROLL_REFERENCE_MINUS_90,
                DiscreteEvent.WRIST_ROLL_REFERENCE,
                DiscreteEvent.WRIST_ROLL_REFERENCE_PLUS_90,
                DiscreteEvent.REQUEST_HOME,
                DiscreteEvent.REQUEST_HOME_PRESERVE_WRIST,
                DiscreteEvent.REQUEST_FOLD,
            }
            intent = replace(
                intent,
                discrete_events=tuple(event for event in intent.discrete_events if event not in handled),
            )
            decision = self.controller.step(
                intent,
                measured=measured,
                dt_s=dt_s,
                dispatch=self._dispatch,
            )
            self._last_decision = {
                "accepted": decision.accepted,
                "reason_code": decision.reason_code.value,
                "message": decision.message,
                "write_keys": list(decision.sparse_action),
            }
            if decision.reason_code in {
                ReasonCode.ACTION_ALTERED,
                ReasonCode.DISPATCH_FAILED,
                ReasonCode.IK_DEADLINE,
            }:
                self.disarm(decision.message)
            self._controller_event_sequence += 1

    def _start_transition_if_requested(self, events, measured: Mapping[str, float]) -> None:
        requested = [
            event
            for event in events
            if event
            in {
                DiscreteEvent.WRIST_ROLL_REFERENCE_MINUS_90,
                DiscreteEvent.WRIST_ROLL_REFERENCE,
                DiscreteEvent.WRIST_ROLL_REFERENCE_PLUS_90,
                DiscreteEvent.REQUEST_HOME,
                DiscreteEvent.REQUEST_HOME_PRESERVE_WRIST,
                DiscreteEvent.REQUEST_FOLD,
            }
        ]
        if not requested:
            return
        if len(requested) > 1:
            self._last_decision = {
                "accepted": False,
                "reason_code": "NO_CHANGE",
                "message": "only one transition shortcut can start per tick",
            }
            return
        event = requested[0]
        target = self.controller.accepted_target
        if target is None:
            return
        locked_reason = {
            "straight_down_locked": ReasonCode.DOWN_LOCK_ACTIVE,
            "camera_plane_locked": ReasonCode.CAMERA_PLANE_LOCK_ACTIVE,
        }.get(target.orientation_mode.value)
        if locked_reason is not None:
            self._last_decision = {
                "accepted": False,
                "reason_code": locked_reason.value,
                "message": "release the active orientation lock before starting a transition shortcut",
            }
            return
        limits = MotionLimits(
            control_rate_hz=self.control_rate_hz,
            max_joint_speed_deg_s=10.0,
            max_joint_acceleration_deg_s2=20.0,
        )
        self._pending_lock_event = None
        try:
            if event in {
                DiscreteEvent.WRIST_ROLL_REFERENCE_MINUS_90,
                DiscreteEvent.WRIST_ROLL_REFERENCE,
                DiscreteEvent.WRIST_ROLL_REFERENCE_PLUS_90,
            }:
                if target.orientation_mode.value in {
                    "straight_down_locked",
                    "camera_plane_locked",
                }:
                    raise ValueError(
                        "release the orientation lock before changing wrist roll"
                    )
                offset = {
                    DiscreteEvent.WRIST_ROLL_REFERENCE_MINUS_90: -90.0,
                    DiscreteEvent.WRIST_ROLL_REFERENCE: 0.0,
                    DiscreteEvent.WRIST_ROLL_REFERENCE_PLUS_90: 90.0,
                }[event]
                absolute_roll = self._wrist_roll_reference_deg + offset
                plan = plan_wrist_roll_transition(
                    self.planner,
                    measured,
                    absolute_roll,
                    limits,
                    segment_validator=self._validate_segment,
                )
                name = f"wrist-roll {absolute_roll:+.1f} deg"
            else:
                preserve_wrist = (
                    event is DiscreteEvent.REQUEST_HOME_PRESERVE_WRIST
                )
                preset_name = (
                    "home"
                    if event in {
                        DiscreteEvent.REQUEST_HOME,
                        DiscreteEvent.REQUEST_HOME_PRESERVE_WRIST,
                    }
                    else "fold"
                )
                if preset_name not in self.presets:
                    raise ValueError(f"verified {preset_name} preset artifact is not loaded")
                plan = plan_preset_transition(
                    self.planner,
                    measured,
                    self.presets[preset_name],
                    segment_validator=self._validate_segment,
                    preserve_joint_names=("wrist_roll",) if preserve_wrist else (),
                    preserve_gripper=preserve_wrist,
                    limits_override=MotionLimits(
                        control_rate_hz=self.control_rate_hz,
                        max_joint_speed_deg_s=PRESET_MAX_SPEED_DEG_S,
                        max_joint_acceleration_deg_s2=(
                            PRESET_MAX_ACCELERATION_DEG_S2
                        ),
                    ),
                )
                name = "partial-home" if preserve_wrist else preset_name
            self._active_transition = ActiveTransition(plan, name)
            self._last_decision = {
                "accepted": True,
                "reason_code": "OK",
                "message": f"started preflighted {name} transition",
            }
        except Exception as exc:
            self._pending_lock_event = None
            reason_code = transition_rejection_reason(exc)
            self._last_decision = {
                "accepted": False,
                "reason_code": reason_code.value,
                "message": f"{type(exc).__name__}: {exc}",
            }

    def _handle_workflow_events(self, events, measured: Mapping[str, float]) -> None:
        target = self.controller.accepted_target
        effective = self.controller.effective_dispatched_target
        if target is None or effective is None:
            return
        position = tuple(float(value) for value in self.planner.forward(measured)[:3, 3])
        if DiscreteEvent.MARK_CRITICAL_POINT in events:
            self.workflow.mark(
                controller_event_sequence=self._controller_event_sequence,
                measured_joints=measured,
                effective_target=effective,
                measured_tcp_position_m=position,
                accepted_target=target,
                semantic_kind=self._marker_kind,
                exactness=self._marker_exactness,
            )
        if DiscreteEvent.REMOVE_CRITICAL_POINT in events:
            self.workflow.remove_latest()
        if DiscreteEvent.GENERATE_TRAJECTORIES in events:
            try:
                self.workflow.generate()
            except Exception as exc:
                self.workflow.status_message = f"Generation failed: {type(exc).__name__}: {exc}"
        if DiscreteEvent.SELECT_PREVIOUS_CANDIDATE in events:
            self.workflow.select(-1)
        if DiscreteEvent.SELECT_NEXT_CANDIDATE in events:
            self.workflow.select(1)
        if DiscreteEvent.DISCARD_EPISODE in events:
            self.workflow.discard()
        if DiscreteEvent.FINISH_EPISODE in events:
            self.workflow.status_message = (
                f"Episode has {len(self.workflow.critical_points)} critical points; "
                "simulation has no LeRobot camera dataset to save"
            )
        if DiscreteEvent.REPLAY_SIMULATION in events:
            selected = self.workflow.selected_candidate
            bundle = self.workflow.bundle
            if selected is None or bundle is None:
                self.workflow.status_message = "No accepted candidate selected"
                return
            self.disarm("simulation candidate replay requested")
            report = self.replay.replay_simulation(
                bundle, selected.candidate_id, real_time=False
            )
            self.controller.initialize(self.session.observe_joint_positions())
            self.workflow.status_message = report.message

    async def run(
        self,
        publish: Callable[[dict[str, object]], Awaitable[None]],
    ) -> None:
        period_s = 1.0 / self.control_rate_hz
        while self._running:
            tick_started = time.monotonic()
            now_ns = time.monotonic_ns()
            dt_s = max(1e-4, min(0.25, (now_ns - self._last_tick_ns) / 1e9))
            self._last_tick_ns = now_ns
            with self._input_lock:
                intent = self.router.build_intent(now_ns=now_ns)
            await asyncio.to_thread(self._tick_sync, intent, dt_s)
            await publish(await asyncio.to_thread(self.snapshot))
            remaining = period_s - (time.monotonic() - tick_started)
            if remaining > 0.0:
                await asyncio.sleep(remaining)

    def snapshot(self) -> dict[str, object]:
        with self._state_lock:
            measured = self.session.observe_joint_positions()
            target = self.controller.accepted_target
            skeleton = arm_pose_skeleton(self.planner, measured)
            with self._input_lock:
                input_fresh = self.router.input_is_fresh()
                profile = self.router.active_profile.value
                profile_boosted = self.router.speed_boost_active
                active_keys = list(self.router.held_codes)
            return {
                "type": "session_snapshot",
                "backend": "simulation",
                "armed": self._armed,
                "control_source": "keyboard",
                "leader_available": False,
                "leader_pickup_required": False,
                "gripper_clutch_frozen": False,
                "gripper_pickup_required": False,
                "pose_alignment": {
                    "status": "keyboard_attached",
                    "follower": skeleton,
                    "leader": skeleton,
                    "worst_joint": None,
                    "worst_joint_display": None,
                    "worst_error": None,
                    "leader_correction": None,
                    "errors": {},
                    "arm_tolerance_deg": 15.0,
                    "gripper_tolerance_units": 20.0,
                },
                "control_client_connected": self._control_client_id is not None,
                "input_fresh": input_fresh,
                "profile": profile,
                "profile_boosted": profile_boosted,
                "measured_joints": measured,
                "measured_xyz_m": (
                    None
                    if target is None
                    else list(
                        self.planner.forward(measured)[:3, 3].astype(float)
                    )
                ),
                "accepted_xyz_m": None if target is None else list(target.position_W_m),
                "orientation_mode": (
                    None if target is None else target.orientation_mode.value
                ),
                "elevation_deg": (
                    None if target is None else math.degrees(target.elevation_rad)
                ),
                "tool_roll_deg": (
                    None if target is None else math.degrees(target.tool_roll_rad)
                ),
                "wrist_roll_limits_deg": list(
                    self.planner.joint_limits_deg["wrist_roll"]
                ),
                "jaw_position": (
                    None if target is None else target.jaw_position
                ),
                "wrist_roll_reference_deg": self._wrist_roll_reference_deg,
                "wrist_roll_camera_targets_deg": {
                    "minus_90": self._wrist_roll_reference_deg - 90.0,
                    "reference": self._wrist_roll_reference_deg,
                    "plus_90": self._wrist_roll_reference_deg + 90.0,
                },
                "active_keys": active_keys,
                "last_decision": self._last_decision,
                "camera_boundary_loaded": self.camera_boundary is not None,
                "physical_hardware_enabled": False,
                "render_error": self._render_error,
                "servo_health": {
                    "shoulder_pan": {"display_name": "Base rotation", "state": "SIM"},
                    "shoulder_lift": {"display_name": "Shoulder lift", "state": "SIM"},
                    "elbow_flex": {"display_name": "Elbow", "state": "SIM"},
                    "wrist_flex": {"display_name": "Wrist pitch", "state": "SIM"},
                    "wrist_roll": {"display_name": "Wrist roll", "state": "SIM"},
                    "gripper": {"display_name": "Gripper jaw", "state": "SIM"},
                },
                "camera_roles": [],
                "workflow": self.workflow.snapshot(),
                "active_transition": (
                    None if self._active_transition is None else self._active_transition.name
                ),
                "preset_names": sorted(self.presets),
                "preset_notes": {
                    name: preset.verification_notes
                    for name, preset in self.presets.items()
                },
            }

    def render_jpeg(self, role: str | None = None) -> bytes:
        import cv2
        import numpy as np

        try:
            with self._state_lock:
                rgb = self.session.render_rgb(width=640, height=480)
            self._render_error = None
        except Exception as exc:
            self._render_error = f"{type(exc).__name__}: {exc}"
            rgb = np.zeros((480, 640, 3), dtype=np.uint8)
            rgb[:, :] = (13, 17, 21)
            cv2.putText(
                rgb,
                "MuJoCo viewport unavailable",
                (82, 220),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.85,
                (237, 241, 244),
                2,
                cv2.LINE_AA,
            )
            cv2.putText(
                rgb,
                "Launch with .venv/bin/mjpython for macOS rendering",
                (54, 260),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (151, 162, 173),
                1,
                cv2.LINE_AA,
            )
        success, encoded = cv2.imencode(
            ".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 80]
        )
        if not success:
            raise RuntimeError("failed to encode MuJoCo frame")
        return bytes(encoded)

    def close(self) -> None:
        self._running = False
        self.disarm("simulation server stopped")
        self.session.close()


def create_app(
    runtime,
    *,
    port: int,
    allowed_origins: tuple[str, ...] | None = None,
    auth_token: bytes | None = None,
    clock_ns: Callable[[], int] = time.monotonic_ns,
    ui_session_ttl_s: float = 8 * 60 * 60,
    control_challenge_ttl_s: float = 1.0,
):
    try:
        from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
        from fastapi.responses import FileResponse, HTMLResponse, RedirectResponse, Response
    except ImportError as exc:
        raise RuntimeError(
            "Interactive UI dependencies are not installed. Run: "
            ".venv/bin/python -m pip install -e 'so101_motion[simulation,interactive-ui]'"
        ) from exc

    web_dir = Path(__file__).with_name("web")
    clients: dict[str, object] = {}
    client_security: dict[str, dict[str, object]] = {}
    pending_clients = 0
    client_capacity_lock = asyncio.Lock()
    loop_task = None
    control_transfer_lock = asyncio.Lock()

    async def reserve_client_slot() -> bool:
        nonlocal pending_clients
        async with client_capacity_lock:
            if len(clients) + pending_clients >= MAX_UI_CLIENTS:
                return False
            pending_clients += 1
            return True

    async def release_pending_slot() -> None:
        nonlocal pending_clients
        async with client_capacity_lock:
            pending_clients = max(0, pending_clients - 1)
    if auth_token is not None and len(auth_token) < 16:
        raise ValueError("UI authentication token must contain at least 16 bytes")
    if not math.isfinite(ui_session_ttl_s) or not 1.0 <= ui_session_ttl_s <= 24 * 60 * 60:
        raise ValueError("UI session TTL must be finite and within [1, 86400] seconds")
    if not math.isfinite(control_challenge_ttl_s) or not 0.25 <= control_challenge_ttl_s <= 2.0:
        raise ValueError("control challenge TTL must be finite and within [0.25, 2] seconds")
    configured_origins = set(
        allowed_origins
        or (f"http://127.0.0.1:{port}", f"http://localhost:{port}")
    )
    for origin in configured_origins:
        parsed = urlparse(origin)
        if (
            parsed.scheme not in {"http", "https"}
            or not parsed.netloc
            or parsed.path != ""
            or parsed.query
            or parsed.fragment
            or parsed.username is not None
            or parsed.password is not None
        ):
            raise ValueError(f"UI allowed origin must be an exact HTTP(S) origin: {origin!r}")
        if parsed.hostname in {"0.0.0.0", "::", "*"}:
            raise ValueError(f"UI allowed origin cannot use a wildcard host: {origin!r}")
    cookie_name = "so101_ui_session"
    ui_sessions: OrderedDict[str, int] = OrderedDict()
    max_ui_sessions = 16

    def request_authenticated(request) -> bool:
        if auth_token is None:
            return True
        cookie = request.cookies.get(cookie_name, "")
        expiry = ui_sessions.get(cookie)
        if expiry is None or clock_ns() > expiry:
            ui_sessions.pop(cookie, None)
            return False
        return True

    def require_http_auth(request) -> None:
        if not request_authenticated(request):
            raise HTTPException(status_code=401, detail="dashboard authentication required")

    def issue_control_challenge(client_id: str) -> str | None:
        if auth_token is None:
            return None
        security = client_security[client_id]
        session_expiry = security.get("session_expiry")
        if session_expiry is not None and clock_ns() > session_expiry:
            raise PermissionError("dashboard session expired")
        now_ns = clock_ns()
        challenges = security["challenges"]
        for nonce, expiry in tuple(challenges.items()):
            if now_ns > expiry:
                challenges.pop(nonce, None)
        nonce = secrets.token_urlsafe(24)
        challenges[nonce] = now_ns + int(control_challenge_ttl_s * 1e9)
        while len(challenges) > 64:
            challenges.popitem(last=False)
        return nonce

    def challenge_payload(client_id: str) -> dict[str, object]:
        nonce = issue_control_challenge(client_id)
        return {} if nonce is None else {
            "control_challenge": nonce,
            "control_challenge_ttl_ms": int(control_challenge_ttl_s * 1000),
        }

    def validate_control_envelope(client_id: str, message: Mapping[str, object]) -> None:
        if auth_token is None:
            return
        security = client_security[client_id]
        session_expiry = security.get("session_expiry")
        if session_expiry is not None and clock_ns() > session_expiry:
            raise PermissionError("dashboard session expired")
        sequence = message.get("sequence")
        challenge = message.get("control_challenge")
        if (
            isinstance(sequence, bool)
            or not isinstance(sequence, int)
            or not 0 <= sequence < 2**63
        ):
            raise PermissionError("control sequence is missing or invalid")
        if not isinstance(challenge, str) or not 1 <= len(challenge) <= 128:
            raise PermissionError("control challenge is missing")
        expiry = security["challenges"].get(challenge)
        if expiry is None or clock_ns() > expiry:
            raise PermissionError("control challenge expired or was not issued")
        if sequence <= security["last_sequence"]:
            raise PermissionError("control message was replayed or reordered")
        security["last_sequence"] = sequence

    async def publish(snapshot: dict[str, object]) -> None:
        try:
            json.dumps(
                snapshot,
                allow_nan=False,
                separators=(",", ":"),
            )
        except (TypeError, ValueError):
            # A protocol bug is not a browser disconnect. Keep the control
            # lease intact and report the exact failure in the terminal.
            LOGGER.exception("Interactive runtime produced a non-JSON snapshot")
            return
        stale: list[str] = []
        for client_id, socket in tuple(clients.items()):
            try:
                outgoing = dict(snapshot)
                outgoing.update(challenge_payload(client_id))
                payload = json.dumps(outgoing, allow_nan=False, separators=(",", ":"))
                await socket.send_text(payload)
            except Exception as exc:
                LOGGER.info(
                    "Interactive WebSocket client %s is no longer writable: %s",
                    client_id,
                    exc,
                )
                stale.append(client_id)
        for client_id in stale:
            socket = clients.get(client_id)
            if socket is not None:
                with contextlib.suppress(Exception):
                    await socket.close(code=1008)
            async with client_capacity_lock:
                clients.pop(client_id, None)
                client_security.pop(client_id, None)
            runtime.release_client(client_id)

    @contextlib.asynccontextmanager
    async def lifespan(_app):
        nonlocal loop_task
        loop_task = asyncio.create_task(runtime.run(publish))
        try:
            yield
        finally:
            runtime.close()
            if loop_task is not None:
                loop_task.cancel()
                try:
                    await loop_task
                except asyncio.CancelledError:
                    pass

    app = FastAPI(
        title="SO-101 interactive simulation",
        lifespan=lifespan,
    )

    @app.get("/")
    async def index(request: Request):
        if not request_authenticated(request):
            return HTMLResponse(
                """<!doctype html><meta charset=utf-8><title>SO-101 login</title>
                <form method=post action=/auth style='max-width:28rem;margin:10vh auto;font:18px sans-serif'>
                <h1>SO-101 dashboard</h1><label>Access token <input name=token type=password required autofocus></label>
                <button type=submit>Authenticate</button></form>""",
                status_code=401,
                headers={"Cache-Control": "no-store"},
            )
        return FileResponse(
            web_dir / "index.html",
            headers={"Cache-Control": "no-store, max-age=0"},
        )

    @app.post("/auth")
    async def authenticate(request: Request):
        if auth_token is None:
            return RedirectResponse("/", status_code=303)
        content_length = request.headers.get("content-length")
        if content_length is not None:
            try:
                if int(content_length) > MAX_AUTH_BODY_BYTES:
                    raise HTTPException(status_code=413, detail="authentication request is too large")
            except ValueError as exc:
                raise HTTPException(status_code=400, detail="invalid Content-Length") from exc
        body = bytearray()
        try:
            async with asyncio.timeout(2.0):
                async for chunk in request.stream():
                    if len(body) + len(chunk) > MAX_AUTH_BODY_BYTES:
                        raise HTTPException(status_code=413, detail="authentication request is too large")
                    body.extend(chunk)
        except TimeoutError as exc:
            raise HTTPException(status_code=408, detail="authentication request timed out") from exc
        if len(body) > MAX_AUTH_BODY_BYTES:
            raise HTTPException(status_code=413, detail="authentication request is too large")
        try:
            values = parse_qs(body.decode("utf-8", errors="strict"))
        except UnicodeDecodeError as exc:
            raise HTTPException(status_code=400, detail="invalid authentication encoding") from exc
        supplied = values.get("token", [""])[0].encode("utf-8")
        if not hmac.compare_digest(supplied, auth_token):
            raise HTTPException(status_code=403, detail="invalid dashboard token")
        session_cookie = secrets.token_urlsafe(32)
        ui_sessions[session_cookie] = clock_ns() + int(ui_session_ttl_s * 1e9)
        while len(ui_sessions) > max_ui_sessions:
            ui_sessions.popitem(last=False)
        response = RedirectResponse("/", status_code=303)
        response.set_cookie(
            cookie_name,
            session_cookie,
            httponly=True,
            samesite="strict",
            secure=False,
            max_age=int(ui_session_ttl_s),
        )
        return response

    @app.get("/app.js")
    async def javascript(request: Request):
        require_http_auth(request)
        return FileResponse(
            web_dir / "app.js",
            media_type="text/javascript",
            headers={"Cache-Control": "no-store, max-age=0"},
        )

    @app.get("/styles.css")
    async def styles(request: Request):
        require_http_auth(request)
        return FileResponse(
            web_dir / "styles.css",
            media_type="text/css",
            headers={"Cache-Control": "no-store, max-age=0"},
        )

    @app.get("/sim-frame.jpg")
    async def sim_frame(request: Request):
        require_http_auth(request)
        try:
            payload = await asyncio.to_thread(runtime.render_jpeg)
        except (KeyError, ValueError):
            return Response(
                status_code=204,
                headers={"Cache-Control": "no-store, max-age=0"},
            )
        return Response(
            content=payload,
            media_type="image/jpeg",
            headers={"Cache-Control": "no-store, max-age=0"},
        )

    @app.get("/camera-frame/{role}.jpg")
    async def camera_frame(request: Request, role: str, source: str | None = None):
        require_http_auth(request)
        if role not in {"global", "wrist"}:
            raise HTTPException(status_code=404, detail="unknown camera role")
        try:
            if source is None:
                payload = await asyncio.to_thread(runtime.render_jpeg, role)
            else:
                payload = await asyncio.to_thread(
                    runtime.render_jpeg,
                    role,
                    expected_source=source,
                )
        except KeyError as exc:
            raise HTTPException(
                status_code=404, detail=f"camera role {role!r} is unavailable"
            ) from exc
        return Response(
            content=payload,
            media_type="image/jpeg",
            headers={
                "Cache-Control": "no-store, max-age=0",
                "X-SO101-Camera-Role": role,
                "X-SO101-Camera-Source": source or "unverified-client",
            },
        )

    @app.websocket("/ws")
    async def websocket_endpoint(websocket: WebSocket):
        nonlocal pending_clients
        origin = websocket.headers.get("origin", "")
        if origin not in configured_origins:
            LOGGER.warning(
                "Rejected non-loopback WebSocket origin: origin=%r",
                origin,
            )
            await websocket.close(code=1008)
            return
        if not await reserve_client_slot():
            LOGGER.warning("Rejected WebSocket because the bounded client limit was reached")
            await websocket.close(code=1013)
            return
        slot_reserved = True
        websocket_session_expiry = None
        if auth_token is not None:
            cookie = websocket.cookies.get(cookie_name, "")
            expiry = ui_sessions.get(cookie)
            if expiry is None or clock_ns() > expiry:
                ui_sessions.pop(cookie, None)
                LOGGER.warning("Rejected unauthenticated control WebSocket")
                await release_pending_slot()
                slot_reserved = False
                await websocket.close(code=1008)
                return
            websocket_session_expiry = expiry
        try:
            await websocket.accept()
        except BaseException:
            if slot_reserved:
                await release_pending_slot()
            raise
        client_id = secrets.token_hex(8)
        try:
            client_security[client_id] = {
                "challenges": OrderedDict(),
                "last_sequence": -1,
                "session_expiry": websocket_session_expiry,
            }
            role = runtime.register_client(client_id)
            async with client_capacity_lock:
                pending_clients -= 1
                slot_reserved = False
                clients[client_id] = websocket
        except BaseException:
            client_security.pop(client_id, None)
            if slot_reserved:
                await release_pending_slot()
            with contextlib.suppress(Exception):
                await websocket.close(code=1011)
            raise
        LOGGER.info("control_client_connected client=%s role=%s", client_id, role)
        try:
            await websocket.send_json(
                {"type": "client_role", "role": role, **challenge_payload(client_id)}
            )
        except BaseException:
            async with client_capacity_lock:
                clients.pop(client_id, None)
                client_security.pop(client_id, None)
            runtime.release_client(client_id)
            with contextlib.suppress(Exception):
                await websocket.close(code=1011)
            raise
        try:
            while True:
                try:
                    raw_message = await websocket.receive_text()
                    if len(raw_message.encode("utf-8")) > MAX_WEBSOCKET_MESSAGE_BYTES:
                        runtime.release_client(client_id)
                        client_security[client_id]["challenges"].clear()
                        await websocket.send_json(
                            {
                                "type": "client_role",
                                "role": "observer",
                                **challenge_payload(client_id),
                            }
                        )
                        await websocket.send_json(
                            {
                                "type": "protocol_error",
                                "message": "control message exceeds size bound",
                            }
                        )
                        continue
                    message = json.loads(raw_message)
                    if not isinstance(message, dict):
                        raise ValueError("control message must be an object")
                    try:
                        validate_control_envelope(client_id, message)
                    except PermissionError as exc:
                        runtime.release_client(client_id)
                        client_security[client_id]["challenges"].clear()
                        await websocket.send_json(
                            {
                                "type": "client_role",
                                "role": "observer",
                                **challenge_payload(client_id),
                            }
                        )
                        await websocket.send_json(
                            {"type": "protocol_error", "message": str(exc)}
                        )
                        continue
                    if message.get("type") == "take_control":
                        async with control_transfer_lock:
                            previous_id = runtime.control_client_id
                            if previous_id != client_id:
                                if previous_id is not None:
                                    runtime.release_client(previous_id)
                                    previous_socket = clients.get(previous_id)
                                    if previous_socket is not None:
                                        await previous_socket.send_json(
                                            {"type": "client_role", "role": "observer"}
                                        )
                                assigned_role = runtime.register_client(client_id)
                                LOGGER.info(
                                    "control_lease_transferred previous=%s new=%s role=%s",
                                    previous_id,
                                    client_id,
                                    assigned_role,
                                )
                                await websocket.send_json(
                                    {
                                        "type": "client_role",
                                        "role": assigned_role,
                                        **challenge_payload(client_id),
                                    }
                                )
                        continue
                    if runtime.control_client_id != client_id:
                        raise PermissionError(
                            "This tab is observer-only. Use Take control first."
                        )
                    runtime.handle_control_message(client_id, message)
                except (ValueError, PermissionError) as exc:
                    if auth_token is not None:
                        runtime.release_client(client_id)
                        client_security[client_id]["challenges"].clear()
                        await websocket.send_json(
                            {
                                "type": "client_role",
                                "role": "observer",
                                **challenge_payload(client_id),
                            }
                        )
                    await websocket.send_json(
                        {"type": "protocol_error", "message": str(exc)}
                    )
                except WebSocketDisconnect:
                    raise
                except Exception as exc:
                    LOGGER.exception("Control request failed for client %s", client_id)
                    await websocket.send_json(
                        {
                            "type": "control_error",
                            "message": f"{type(exc).__name__}: {exc}",
                        }
                    )
        except WebSocketDisconnect:
            pass
        finally:
            async with client_capacity_lock:
                clients.pop(client_id, None)
                client_security.pop(client_id, None)
            runtime.release_client(client_id)
            LOGGER.info("control_client_disconnected client=%s", client_id)

    return app


def _parser() -> argparse.ArgumentParser:
    workspace = Path.cwd()
    parser = argparse.ArgumentParser(
        description="Run the simulation-only SO-101 interactive web UI"
    )
    parser.add_argument(
        "--urdf",
        type=Path,
        default=workspace / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf",
    )
    parser.add_argument(
        "--scene",
        type=Path,
        default=workspace / "SO-ARM100/Simulation/SO101/scene.xml",
    )
    parser.add_argument(
        "--camera-boundary",
        type=Path,
        default=workspace
        / "calibration/wrist_camera/waveshare_follower_base_contact.json",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=workspace / "calibration/so_follower/waveshare_follower.json",
    )
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--home-preset", type=Path)
    parser.add_argument("--fold-preset", type=Path)
    return parser


def main() -> int:
    args = _parser().parse_args()
    if not 1 <= args.port <= 65535:
        raise ValueError("--port must be within 1..65535")
    try:
        import fastapi  # noqa: F401
        import uvicorn
    except ImportError as exc:
        raise RuntimeError(
            "Interactive UI dependencies are not installed. Run: "
            ".venv/bin/python -m pip install -e "
            "'so101_motion[simulation,interactive-ui]'"
        ) from exc
    runtime = SimulationRuntime(
        urdf_path=args.urdf.resolve(),
        scene_path=args.scene.resolve(),
        camera_boundary_path=(
            args.camera_boundary.resolve() if args.camera_boundary else None
        ),
        calibration_path=args.calibration.resolve() if args.calibration else None,
        viewer=args.viewer,
        home_preset_path=(args.home_preset.resolve() if args.home_preset else None),
        fold_preset_path=(args.fold_preset.resolve() if args.fold_preset else None),
    )
    try:
        app = create_app(runtime, port=args.port)
    except Exception:
        runtime.close()
        raise
    url = f"http://127.0.0.1:{args.port}/"
    print(f"SO-101 simulation UI: {url}")
    print("Physical hardware is disabled in this command.")
    uvicorn.run(
        app,
        host="127.0.0.1",
        port=args.port,
        log_level="info",
        access_log=False,
        ws_max_size=MAX_WEBSOCKET_MESSAGE_BYTES,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
