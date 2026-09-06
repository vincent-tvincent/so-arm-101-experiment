"""Persistent physical interactive runtime backed only by official LeRobot I/O."""

from __future__ import annotations

import asyncio
import contextlib
import logging
import math
import sys
import threading
import time
import weakref
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Awaitable, Callable, Mapping

from ..kinematics import SO101MotionPlanner
from ..models import ALL_JOINT_NAMES, ARM_JOINT_NAMES, MotionLimits
from ..safety import WristCameraSafetyBoundary
from .artifacts import (
    CameraExtrinsicArtifact,
    CameraMotionEnvelope,
    PresetArtifact,
    TelemetryProfile,
    load_artifact,
    sha256_file,
)
from .controller import InteractiveController, InteractiveSafetyError
from .boundary_recovery import WristBoundaryRecovery
from .hardware_io import HardwareIOExecutor
from .input_router import BrowserInputRouter, InputRouterConfig
from .leader_control import (
    ControlSource,
    LeaderArmReader,
    arm_pose_skeleton,
    leader_alignment_errors,
    leader_is_aligned,
)
from .models import CommandDecision, DiscreteEvent, ReasonCode
from .online_limiter import JawTargetIntegrator, JointChordLimiter
from .semantic_ik import SemanticIKResolver
from .telemetry import DISPLAY_NAMES, ServoHealthClassifier, ServoHealthState, ServoSignals
from .transitions import (
    ActiveTransition,
    bounded_transition_return,
    home_wrist_roll_reference_deg,
    plan_preset_transition,
    plan_joint_pose_transition,
    plan_wrist_roll_transition,
    transition_rejection_reason,
)
from .workflow import SessionWorkflow
from .recording import LeRobotEpisodeRecorder
from .mujoco_session import PersistentMuJoCoSession
from .replay import ReplayCoordinator


LOGGER = logging.getLogger(__name__)


DRIVABLE_HOME_POSE_DEG: Mapping[str, float] = {
    "shoulder_pan": 0.0,
    "shoulder_lift": -50.0,
    "elbow_flex": 65.0,
    "wrist_flex": 0.0,
    "wrist_roll": 0.0,
}

# Read-only capture made with every Torque_Enable register at zero on
# 2026-08-05.  Fold is a fixed session-independent storage target; starting the
# server from Home must not silently redefine it.  The jaw remains preserved.
OPERATOR_FOLD_POSE_DEG: Mapping[str, float] = {
    "shoulder_pan": -0.7032967032967034,
    "shoulder_lift": -104.79120879120879,
    "elbow_flex": 95.25274725274726,
    "wrist_flex": 74.85714285714286,
    "wrist_roll": -0.9230769230769231,
}
FOLD_SHOULDER_LIFT_DEG = OPERATOR_FOLD_POSE_DEG["shoulder_lift"]

PRESET_MAX_SPEED_DEG_S = 30.0
PRESET_MAX_ACCELERATION_DEG_S2 = 120.0

# Fixed wrist-camera view changes move only wrist_roll. They should feel like
# view selection, not a slow whole-arm preset, while retaining a bounded
# minimum-jerk profile and all normal joint/camera-boundary preflight checks.
WRIST_VIEW_MAX_SPEED_DEG_S = 90.0
WRIST_VIEW_MAX_ACCELERATION_DEG_S2 = 300.0

# The STS3215 bus occasionally needs its configured retries. These bounds are
# still short enough to reject genuinely stale writes, but no longer mistake a
# single retried group read for a controller failure.
OBSERVATION_IO_DEADLINE_S = 0.8
OBSERVATION_RESULT_TIMEOUT_S = 1.0
DISPATCH_IO_DEADLINE_S = 0.6
DISPATCH_RESULT_TIMEOUT_S = 0.8


def _session_fold_target(
    _startup_arm_pose: Mapping[str, float] | None = None,
) -> dict[str, float]:
    return {
        joint: float(OPERATOR_FOLD_POSE_DEG[joint])
        for joint in ARM_JOINT_NAMES
    }


def _session_preset(
    name: str,
    target: Mapping[str, float],
    entry_anchor: Mapping[str, float],
    *,
    robot_id: str,
    control_rate_hz: float,
    notes: str,
) -> PresetArtifact:
    """Build an in-memory preset when no reviewed artifact was supplied.

    The home pose is the same centered IK-ready pose used by the existing
    physical waypoint demos. The fold pose is the fixed operator-captured
    torque-off storage pose, never the arbitrary pose at server startup.
    """

    entry_region = {
        "shoulder_pan": (-120.0, 120.0),
        "shoulder_lift": (-120.0, 105.0),
        "elbow_flex": (-105.0, 105.0),
        "wrist_flex": (-110.0, 110.0),
        "wrist_roll": (-180.0, 180.0),
    }
    return PresetArtifact(
        name=name,
        robot_id=robot_id,
        joint_positions_deg={joint: float(target[joint]) for joint in ARM_JOINT_NAMES},
        gripper_position=None,
        gripper_policy="preserve",
        entry_anchor_deg={
            joint: float(entry_anchor[joint]) for joint in ARM_JOINT_NAMES
        },
        allowed_entry_region_deg=entry_region,
        motion_limits=MotionLimits(
            control_rate_hz=control_rate_hz,
            max_joint_speed_deg_s=PRESET_MAX_SPEED_DEG_S,
            max_joint_acceleration_deg_s2=PRESET_MAX_ACCELERATION_DEG_S2,
        ),
        verification_notes=notes,
    )


@dataclass(frozen=True, slots=True)
class CameraDeviceConfig:
    """One discovered camera and the capture mode LeRobot should request."""

    index: int | Path
    display_name: str
    width: int | None = None
    height: int | None = None
    fps: int | None = None
    fourcc: str | None = None

    def __post_init__(self) -> None:
        if isinstance(self.index, int) and self.index < 0:
            raise ValueError("camera index cannot be negative")
        if isinstance(self.index, Path) and not str(self.index):
            raise ValueError("camera path cannot be empty")
        if not self.display_name.strip():
            raise ValueError("camera display_name cannot be empty")
        if (self.width is None) != (self.height is None):
            raise ValueError("camera width and height must both be set or both be native")
        for name in ("width", "height", "fps"):
            value = getattr(self, name)
            if value is not None and value <= 0:
                raise ValueError(f"camera {name} must be positive")
        if self.fourcc is not None and len(self.fourcc) != 4:
            raise ValueError("camera fourcc must contain four characters")


def default_camera_fourcc() -> str | None:
    """Return the pixel-format request that is safe for the host backend.

    AVFoundation can report MJPG assignment failure while silently changing a
    UVC camera's negotiated capture mode.  The mounted SO-101 wrist camera then
    opens but returns ``status=False`` for every frame.  Let AVFoundation pick
    its supported native format; retain MJPG on backends where it is a normal
    bandwidth-saving request.
    """

    return None if sys.platform == "darwin" else "MJPG"


def _best_effort_opencv_camera_type():
    """Return LeRobot's OpenCV camera with tolerant FPS negotiation.

    LeRobot's normal width/height validation remains exact, but a requested
    FPS is a scheduling target: UVC/AVFoundation may expose a lower supported
    capture rate. Keep the negotiated rate instead of rejecting the camera.
    """

    import cv2
    from lerobot.cameras.opencv import OpenCVCamera
    from lerobot.utils.errors import DeviceNotConnectedError

    class BestEffortOpenCVCamera(OpenCVCamera):
        def _validate_fps(self) -> None:
            if self.videocapture is None:
                raise DeviceNotConnectedError(
                    f"{self} videocapture is not initialized"
                )
            if self.fps is None:
                raise ValueError(f"{self} FPS is not set")
            requested_fps = float(self.fps)
            success = self.videocapture.set(cv2.CAP_PROP_FPS, requested_fps)
            actual_fps = float(self.videocapture.get(cv2.CAP_PROP_FPS))
            if not math.isfinite(actual_fps) or actual_fps <= 0.0:
                actual_fps = requested_fps
            self.fps = actual_fps
            if not success or not math.isclose(
                requested_fps, actual_fps, rel_tol=1e-3
            ):
                LOGGER.warning(
                    "camera_fps_negotiated camera=%s requested_fps=%.3f "
                    "actual_fps=%.3f set_success=%s",
                    getattr(self, "index_or_path", "unknown"),
                    requested_fps,
                    actual_fps,
                    success,
                )

    return BestEffortOpenCVCamera


def _recovering_opencv_camera_type():
    """Use LeRobot's camera API but reopen AVFoundation after sustained failure."""

    import cv2
    from lerobot.utils.errors import DeviceNotConnectedError

    class RecoveringOpenCVCamera(_best_effort_opencv_camera_type()):
        manages_own_recovery = True

        def connect(self, warmup: bool = True) -> None:
            # A missing video frame must not prevent the follower bus from
            # connecting. The background loop continues recovery while the
            # dashboard exposes the role-local camera error.
            super().connect(warmup=False)

        def _read_loop(self) -> None:
            stop_event = self.stop_event
            if stop_event is None:
                raise RuntimeError(
                    f"{self}: stop_event is not initialized before starting read loop"
                )
            failures = 0
            recovery_delay_s = 0.5
            while not stop_event.is_set():
                try:
                    raw_frame = self._read_from_hardware()
                    processed = self._postprocess_image(raw_frame)
                    captured_at = time.perf_counter()
                    with self.frame_lock:
                        self.latest_frame = processed
                        self.latest_timestamp = captured_at
                    self.new_frame_event.set()
                    failures = 0
                    recovery_delay_s = 0.5
                except DeviceNotConnectedError:
                    break
                except Exception as exc:
                    failures += 1
                    if failures in {1, 5, 10}:
                        LOGGER.warning(
                            "%s wrist capture failure %d/10: %s",
                            self,
                            failures,
                            exc,
                        )
                    if failures < 10:
                        stop_event.wait(0.02)
                        continue
                    capture = self.videocapture
                    if capture is not None:
                        capture.release()
                    self.videocapture = None
                    stop_event.wait(recovery_delay_s)
                    if stop_event.is_set():
                        break
                    try:
                        replacement = cv2.VideoCapture(
                            self.index_or_path, self.backend
                        )
                        if not replacement.isOpened():
                            replacement.release()
                            raise RuntimeError("AVFoundation reopen did not open")
                        self.videocapture = replacement
                        self._configure_capture_settings()
                        LOGGER.warning(
                            "Reopened %s after capture failure; torque unchanged; "
                            "next repeated-failure backoff %.1f s",
                            self,
                            min(8.0, recovery_delay_s * 2.0),
                        )
                    except Exception as reopen_exc:
                        LOGGER.warning("Could not reopen %s: %s", self, reopen_exc)
                    failures = 0
                    recovery_delay_s = min(8.0, recovery_delay_s * 2.0)

    return RecoveringOpenCVCamera


def _install_minimum_single_motor_retries(bus, minimum_retries: int) -> None:
    """Apply LeRobot's public retry options to motor-bus I/O."""

    if (
        isinstance(minimum_retries, bool)
        or not isinstance(minimum_retries, int)
        or minimum_retries < 0
    ):
        raise ValueError("minimum_retries must be a non-negative integer")
    original_read = bus.read
    original_write = bus.write
    original_sync_read = bus.sync_read

    def read(data_name, motor, *, normalize=True, num_retry=0):
        return original_read(
            data_name,
            motor,
            normalize=normalize,
            num_retry=max(int(num_retry), minimum_retries),
        )

    def write(data_name, motor, value, *, normalize=True, num_retry=0):
        return original_write(
            data_name,
            motor,
            value,
            normalize=normalize,
            num_retry=max(int(num_retry), minimum_retries),
        )

    def sync_read(data_name, motors=None, *, normalize=True, num_retry=0):
        return original_sync_read(
            data_name,
            motors,
            normalize=normalize,
            num_retry=max(int(num_retry), minimum_retries),
        )

    bus.read = read
    bus.write = write
    bus.sync_read = sync_read
    bus.so101_minimum_single_motor_retries = minimum_retries


def _motor_connected_follower_type(follower_type):
    class CameraIndependentFollower(follower_type):
        @property
        def is_connected(self) -> bool:
            # The official send_action decorator otherwise treats a lost USB
            # camera as a lost motor bus. Keep its clipping/dispatch logic,
            # but let the runtime supervise camera readiness independently.
            return bool(self.bus.is_connected)

    return CameraIndependentFollower


def make_official_follower_factory(
    *,
    port: str,
    robot_id: str,
    calibration_dir: Path,
    camera_indices: Mapping[str, int] | None = None,
    camera_fps: int = 30,
    camera_devices: Mapping[str, CameraDeviceConfig] | None = None,
    motor_io_retries: int = 3,
    max_relative_target: float | Mapping[str, float] | None = None,
):
    """Return a lazy factory; no serial or camera device is opened here."""

    if camera_indices and camera_devices:
        raise ValueError("pass camera_indices or camera_devices, not both")
    configured_devices: dict[str, CameraDeviceConfig] = {}
    if camera_devices:
        configured_devices.update(camera_devices)
    elif camera_indices:
        for role, index in camera_indices.items():
            width, height = (1280, 720) if role == "global" else (640, 480)
            configured_devices[role] = CameraDeviceConfig(
                index=int(index),
                display_name=role,
                width=width,
                height=height,
                fps=int(camera_fps),
                fourcc=default_camera_fourcc(),
            )

    cameras = {}
    if configured_devices:
        # LeRobot 0.6 exports the backend enum from ``lerobot.cameras`` and
        # the backend-specific config from ``lerobot.cameras.opencv``.
        from lerobot.cameras import Cv2Backends
        from lerobot.cameras.opencv import OpenCVCameraConfig

        for role, device in configured_devices.items():
            cameras[role] = OpenCVCameraConfig(
                index_or_path=device.index,
                fps=device.fps,
                width=device.width,
                height=device.height,
                fourcc=device.fourcc,
                backend=(
                    Cv2Backends.AVFOUNDATION
                    if sys.platform == "darwin"
                    else Cv2Backends.ANY
                ),
            )

    try:
        from lerobot.robots.so101_follower import SO101Follower, SO101FollowerConfig

        follower_type, config_type = SO101Follower, SO101FollowerConfig
    except ImportError:
        from lerobot.robots.so_follower import SOFollower, SOFollowerRobotConfig

        follower_type, config_type = SOFollower, SOFollowerRobotConfig

    def factory():
        config = config_type(
            port=port,
            id=robot_id,
            calibration_dir=calibration_dir,
            max_relative_target=max_relative_target,
            disable_torque_on_disconnect=True,
            use_degrees=True,
            cameras=cameras,
        )
        robot = _motor_connected_follower_type(follower_type)(config)
        best_effort_camera_type = _best_effort_opencv_camera_type()
        for role, camera_config in cameras.items():
            camera_type = (
                _recovering_opencv_camera_type()
                if role == "wrist"
                else best_effort_camera_type
            )
            robot.cameras[role] = camera_type(camera_config)
        _install_minimum_single_motor_retries(robot.bus, motor_io_retries)
        return robot

    return factory


def make_official_camera_factory(
    device: CameraDeviceConfig, *, recovering: bool = False
):
    """Build one official LeRobot OpenCV camera lazily for a role-local swap."""

    from lerobot.cameras import Cv2Backends
    from lerobot.cameras.opencv import OpenCVCameraConfig

    config = OpenCVCameraConfig(
        index_or_path=device.index,
        fps=device.fps,
        width=device.width,
        height=device.height,
        fourcc=device.fourcc,
        backend=(Cv2Backends.AVFOUNDATION if sys.platform == "darwin" else Cv2Backends.ANY),
    )
    camera_type = (
        _recovering_opencv_camera_type()
        if recovering
        else _best_effort_opencv_camera_type()
    )
    return lambda: camera_type(config)


class PhysicalRuntime:
    """Fixed-rate transactional controller for a real follower.

    The browser-confirmed bootstrap constructs this object only after the user
    accepts the connection dialog. It immediately requests torque-off after the
    official connection finishes and never exposes the follower or bus.
    """

    def __init__(
        self,
        *,
        urdf_path: Path,
        robot_factory,
        leader_factory=None,
        leader_source=None,
        connection_confirmed: bool,
        camera_boundary_path: Path | None = None,
        camera_extrinsic_path: Path | None = None,
        telemetry_profile_path: Path | None = None,
        camera_motion_envelope_path: Path | None = None,
        home_preset_path: Path | None = None,
        fold_preset_path: Path | None = None,
        dataset_repo_id: str | None = None,
        dataset_root: Path | None = None,
        dataset_fps: int = 15,
        task: str = "interactive SO-101 demonstration",
        expected_robot_id: str | None = None,
        required_camera_roles: tuple[str, ...] = (),
        camera_catalog: tuple[Mapping[str, object], ...] = (),
        camera_selection: Mapping[str, str] | None = None,
        camera_resolution_options: tuple[Mapping[str, object], ...] = (),
        camera_resolution_selection: Mapping[str, str] | None = None,
        motor_calibration_path: Path | None = None,
        simulation_scene_path: Path | None = None,
        control_rate_hz: float = 60.0,
        camera_target_fps: float = 30.0,
        leader_poll_rate_hz: float = 260.0,
        connection_progress: Callable[[str], None] | None = None,
        leader_pickup_tolerance_deg: float = 15.0,
        leader_gripper_pickup_tolerance_units: float = 20.0,
    ) -> None:
        if connection_confirmed is not True:
            raise PermissionError("physical runtime requires browser confirmation")
        if not math.isfinite(float(control_rate_hz)) or control_rate_hz <= 0:
            raise ValueError("control_rate_hz must be positive and finite")
        if not math.isfinite(float(camera_target_fps)) or camera_target_fps <= 0:
            raise ValueError("camera_target_fps must be positive and finite")
        if (
            not math.isfinite(float(leader_poll_rate_hz))
            or float(leader_poll_rate_hz) < 240.0
        ):
            raise ValueError("leader_poll_rate_hz must be finite and at least 240 Hz")
        if isinstance(dataset_fps, bool) or dataset_fps <= 0:
            raise ValueError("dataset_fps must be a positive integer")
        report_progress = connection_progress or (lambda _message: None)
        self.control_rate_hz = float(control_rate_hz)
        self.camera_target_fps = float(camera_target_fps)
        self._camera_publish_actual_fps = 0.0
        self.leader_poll_rate_hz = float(leader_poll_rate_hz)
        self._leader_pickup_tolerance_deg = float(leader_pickup_tolerance_deg)
        self._leader_gripper_pickup_tolerance_units = float(
            leader_gripper_pickup_tolerance_units
        )
        if self._leader_pickup_tolerance_deg <= 0.0:
            raise ValueError("leader_pickup_tolerance_deg must be positive")
        if self._leader_gripper_pickup_tolerance_units <= 0.0:
            raise ValueError("leader_gripper_pickup_tolerance_units must be positive")
        if leader_factory is not None and leader_source is not None:
            raise ValueError("pass leader_factory or leader_source, not both")
        self.camera_catalog = tuple(dict(item) for item in camera_catalog)
        self.camera_selection = dict(camera_selection or {})
        self.camera_resolution_options = tuple(
            dict(item) for item in camera_resolution_options
        )
        self.camera_resolution_selection = dict(
            camera_resolution_selection or {}
        )
        catalog_by_key = {
            str(item["key"]): dict(item) for item in self.camera_catalog
        }
        resolution_by_key = {
            str(item["key"]): dict(item)
            for item in self.camera_resolution_options
        }
        self.camera_assignments = {
            role: dict(catalog_by_key[key])
            for role, key in self.camera_selection.items()
            if key in catalog_by_key
        }
        for role, assignment in self.camera_assignments.items():
            resolution_key = self.camera_resolution_selection.get(role)
            resolution = resolution_by_key.get(str(resolution_key))
            if resolution is not None:
                assignment["resolution"] = resolution_key
                assignment["width"] = resolution.get("width")
                assignment["height"] = resolution.get("height")
        report_progress("Loading the SO-101 kinematic model...")
        self.planner = SO101MotionPlanner(urdf_path)
        self.camera_extrinsic = (
            None
            if camera_extrinsic_path is None
            else load_artifact(camera_extrinsic_path, CameraExtrinsicArtifact)
        )
        self.resolver = SemanticIKResolver(
            self.planner,
            camera_rotation_GK=(
                None if self.camera_extrinsic is None else self.camera_extrinsic.rotation_GK
            ),
        )
        self.executor = HardwareIOExecutor(robot_factory)
        self._executor_finalizer = weakref.finalize(self, self.executor.close)
        try:
            report_progress("Opening the selected cameras and follower...")
            self.executor.connect(connection_confirmed=True, calibrate=False)
        except BaseException:
            self.executor.close()
            self._executor_finalizer.detach()
            raise
        report_progress("Follower connected; forcing torque off...")
        self.executor.submit_torque_action(False, priority=-10).result(timeout=2.0)
        report_progress("Reading the initial joint pose and both camera frames...")
        initial = self.executor.submit_observation(priority=0).result(timeout=5.0)
        self._leader_reader = leader_source
        if self._leader_reader is None and leader_factory is not None:
            self._leader_reader = LeaderArmReader(
                leader_factory, poll_rate_hz=self.leader_poll_rate_hz
            )
        self._leader_finalizer = (
            None
            if self._leader_reader is None
            else weakref.finalize(self, self._leader_reader.close)
        )
        self._leader_error: str | None = None
        if self._leader_reader is not None:
            try:
                report_progress(
                    "Starting the authenticated remote leader receiver..."
                    if getattr(self._leader_reader, "is_remote", False)
                    else "Opening the SO-101 leader arm with official LeRobot I/O..."
                )
                self._leader_reader.connect()
            except Exception as exc:
                self._leader_error = f"{type(exc).__name__}: {exc}"
                self._leader_reader.close()
        missing_camera_roles = set(required_camera_roles).difference(initial.cameras)
        if missing_camera_roles:
            missing = ", ".join(sorted(missing_camera_roles))
            report_progress(
                "Follower connected with unavailable camera role(s): "
                f"{missing}. Arm control remains available while camera recovery continues."
            )
        self._latest_observation = initial
        self._display_cameras = dict(initial.cameras)
        self.router = BrowserInputRouter(
            InputRouterConfig(require_deadman=False, heartbeat_timeout_s=1.0)
        )
        self.camera_boundary = None
        if camera_boundary_path is not None:
            self.camera_boundary = WristCameraSafetyBoundary.load(camera_boundary_path)
            self.camera_boundary.validate_kinematics(self.planner)
            if motor_calibration_path is not None:
                self.camera_boundary.validate_motor_calibration(motor_calibration_path)
        self.camera_motion_envelope = (
            None
            if camera_motion_envelope_path is None
            else load_artifact(camera_motion_envelope_path, CameraMotionEnvelope)
        )

        def validate_segment(measured: Mapping[str, float], target: Mapping[str, float]) -> None:
            if self.camera_boundary is None:
                return
            assessment = self.camera_boundary.assess_joint_segment(self.planner, measured, target)
            if assessment.hazardous:
                raise InteractiveSafetyError(
                    ReasonCode.CAMERA_BOUNDARY,
                    "wrist-camera boundary rejected the solved joint segment",
                )

        self.controller = InteractiveController(
            self.resolver,
            JointChordLimiter(ARM_JOINT_NAMES, max_speed=30.0, max_acceleration=120.0),
            JawTargetIntegrator(
                open_endpoint_units=100.0,
                close_endpoint_units=0.0,
                max_speed_units_s=120.0,
                max_acceleration_units_s2=240.0,
                initial_position=initial.joint_positions["gripper"],
            ),
            safety_validator=validate_segment,
        )
        self.controller.initialize(initial.joint_positions)
        self._control_source = ControlSource.KEYBOARD
        self._leader_pose: dict[str, float] | None = None
        self._leader_pose_fresh = False
        self._leader_source_generation = int(
            getattr(self._leader_reader, "generation", 0)
        )
        self._leader_source_fault_latched = False
        self._leader_resume_requires_reselect = False
        self._pending_leader_pose_transition: dict[str, float] | None = None
        self._leader_alignment_errors: dict[str, float] = {}
        self._leader_pickup_required = False
        self._gripper_clutch_frozen = False
        self._gripper_pickup_required = False
        self._protective_hold_joints: tuple[str, ...] = ()
        self._leader_joint_limiter = JointChordLimiter(
            ARM_JOINT_NAMES,
            max_speed=120.0,
            max_acceleration=480.0,
        )
        self._leader_gripper_limiter = JointChordLimiter(
            ("gripper",),
            max_speed=120.0,
            max_acceleration=240.0,
        )
        artifact_hashes = {
            name: artifact.artifact_sha256
            for name, artifact in {
                "camera_extrinsic": self.camera_extrinsic,
                "camera_motion_envelope": self.camera_motion_envelope,
            }.items()
            if artifact is not None
        }
        if self.camera_boundary is not None and camera_boundary_path is not None:
            artifact_hashes["camera_boundary"] = sha256_file(camera_boundary_path)
        self.workflow = SessionWorkflow(
            task=task,
            limits=MotionLimits(
                control_rate_hz=self.control_rate_hz,
                max_joint_speed_deg_s=10.0,
                max_joint_acceleration_deg_s2=20.0,
            ),
            artifact_hashes=artifact_hashes,
        )
        self._controller_event_sequence = 0
        self.presets = {
            name: load_artifact(path, PresetArtifact)
            for name, path in {"home": home_preset_path, "fold": fold_preset_path}.items()
            if path is not None
        }
        telemetry_profile = (
            None
            if telemetry_profile_path is None
            else load_artifact(telemetry_profile_path, TelemetryProfile)
        )
        description = self.executor.describe()
        if expected_robot_id is not None and description.robot_id != expected_robot_id:
            raise ValueError(
                f"connected robot ID {description.robot_id!r} does not match {expected_robot_id!r}"
            )
        startup_arm_pose = {
            joint: float(initial.joint_positions[joint]) for joint in ARM_JOINT_NAMES
        }
        if "home" not in self.presets:
            self.presets["home"] = _session_preset(
                "home",
                DRIVABLE_HOME_POSE_DEG,
                startup_arm_pose,
                robot_id=description.robot_id,
                control_rate_hz=self.control_rate_hz,
                notes=(
                    "Built-in centered IK-ready pose used by the physical waypoint demos; "
                    "every transition is still preflighted against the wrist-camera boundary."
                ),
            )
        if "fold" not in self.presets:
            self.presets["fold"] = _session_preset(
                "fold",
                _session_fold_target(),
                DRIVABLE_HOME_POSE_DEG,
                robot_id=description.robot_id,
                control_rate_hz=self.control_rate_hz,
                notes=(
                    "Fixed operator-selected storage pose captured read-only "
                    "with every servo torque register zero on 2026-08-05."
                ),
            )
        # Camera-view shortcuts are centered on the stable Home definition,
        # never on the arbitrary physical pose observed when the server starts.
        self._wrist_roll_reference_deg = home_wrist_roll_reference_deg(self.presets)
        urdf_digest = sha256_file(urdf_path)
        calibration_digest = (
            None if motor_calibration_path is None else sha256_file(motor_calibration_path)
        )
        bound_artifacts = [
            item
            for item in (
                self.camera_extrinsic,
                self.camera_motion_envelope,
                telemetry_profile,
                *self.presets.values(),
            )
            if item is not None
        ]
        for artifact in bound_artifacts:
            if getattr(artifact, "robot_id", description.robot_id) != description.robot_id:
                raise ValueError(f"artifact robot ID mismatch for {type(artifact).__name__}")
            expected_calibration = getattr(artifact, "motor_calibration_sha256", "")
            if expected_calibration and calibration_digest != expected_calibration:
                raise ValueError(f"motor calibration hash mismatch for {type(artifact).__name__}")
            expected_urdf = getattr(artifact, "urdf_sha256", "")
            if expected_urdf and urdf_digest != expected_urdf:
                raise ValueError(f"URDF hash mismatch for {type(artifact).__name__}")
            expected_boundary = getattr(artifact, "camera_boundary_sha256", "")
            if expected_boundary and artifact_hashes.get("camera_boundary") != expected_boundary:
                raise ValueError(f"camera boundary hash mismatch for {type(artifact).__name__}")
        if self.camera_motion_envelope is not None:
            if self.camera_extrinsic is None:
                raise ValueError("camera motion envelope requires the matching camera extrinsic")
            if (
                self.camera_motion_envelope.camera_extrinsic_sha256
                != self.camera_extrinsic.artifact_sha256
            ):
                raise ValueError("camera motion envelope/extrinsic hash mismatch")
        self._active_transition: ActiveTransition | None = None
        self._pending_lock_event: DiscreteEvent | None = None
        self._last_transition_input_log_ns = 0
        self._last_control_diagnostic_ns = 0
        self._last_control_diagnostic_signature: tuple[object, ...] | None = None
        self._authorized_transition: tuple[DiscreteEvent, int] | None = None
        self._last_dispatch = None
        self._simulation = None
        if simulation_scene_path is not None:
            report_progress("Loading the optional MuJoCo replay backend...")
            self._simulation = PersistentMuJoCoSession(
                simulation_scene_path,
                control_rate_hz=self.control_rate_hz,
            )
            self._simulation.connect(viewer=False)
        self.replay = ReplayCoordinator(simulation=self._simulation, hardware=self.executor)
        self._simulation_passed_candidates: set[str] = set()
        self._replay_thread: threading.Thread | None = None
        self._replay_active = False
        self._replay_torque_enabled = False
        self._camera_hold_latched = False
        self._boundary_hold_latched = False
        self._boundary_recovery_needed = False
        self._boundary_recovery: WristBoundaryRecovery | None = None
        self._boundary_recovery_requested = False
        self._resume_motion_requested = False
        self._pending_recovery_hold = False
        self._required_camera_roles = tuple(required_camera_roles or self.camera_selection or initial.cameras)
        self._software_abort_requested = threading.Event()
        self._dataset = None
        self.recorder: LeRobotEpisodeRecorder | None = None
        self._dataset_period_ns = int(1e9 / dataset_fps)
        self._last_dataset_frame_ns = 0
        if dataset_repo_id is not None:
            if dataset_root is None:
                raise ValueError("dataset_root is required with dataset_repo_id")
            from lerobot.datasets.lerobot_dataset import LeRobotDataset
            from lerobot.utils.constants import ACTION, OBS_STR
            from lerobot.utils.feature_utils import combine_feature_dicts, hw_to_dataset_features

            description = self.executor.describe()
            features = combine_feature_dicts(
                hw_to_dataset_features(dict(description.action_features), ACTION, use_video=False),
                hw_to_dataset_features(dict(description.observation_features), OBS_STR, use_video=False),
            )
            self._dataset = LeRobotDataset.create(
                dataset_repo_id,
                int(dataset_fps),
                root=dataset_root.resolve(),
                robot_type=description.robot_name,
                features=features,
                use_videos=False,
                image_writer_processes=0,
                image_writer_threads=max(1, len(initial.cameras) * 2),
            )
            self.recorder = LeRobotEpisodeRecorder(
                self._dataset,
                sidecar_directory=dataset_root.resolve() / "interactive_sidecars",
            )
            self.recorder.start(task, self._configuration_snapshot())
        self.health_classifier = ServoHealthClassifier(telemetry_profile)
        self._health: dict[str, dict[str, object]] = {
            name: {"display_name": DISPLAY_NAMES[name], "state": "UNKNOWN", "message": "No sample"}
            for name in ALL_JOINT_NAMES
        }
        self._telemetry: dict[str, dict[str, float | int]] = {}
        self._telemetry_times: dict[str, int] = {}
        self._telemetry_read_failures = 0
        self._previous_positions = dict(initial.joint_positions)
        self._previous_observation_ns = initial.read_complete_monotonic_ns
        self._last_telemetry_ns = 0
        self._telemetry_future = None
        self._telemetry_registers = iter(
            ("Present_Load", "Present_Current", "Present_Temperature", "Present_Voltage", "Status", "Moving", "Torque_Enable")
        )
        self._state_lock = threading.RLock()
        self._input_lock = threading.Lock()
        self._control_client_id: str | None = None
        self._armed = False
        self._lease_epoch: int | None = None
        self._last_decision: dict[str, object] | None = None
        self._last_tick_ns = time.monotonic_ns()
        self._control_thread: threading.Thread | None = None
        self._robot_control_actual_fps = 0.0
        self._last_camera_observation_ns = initial.read_complete_monotonic_ns
        self._camera_reconfigure_active = False
        self._camera_observation_period_ns = max(
            1, int(1e9 / self.camera_target_fps)
        )
        self._dispatch_deadline_ns = 0
        self._running = True
        self._render_error: str | None = None
        self._marker_kind = "transit"
        self._marker_exactness = "HARD"
        report_progress("Physical runtime ready; torque remains off.")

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
                if self._latest_observation is not None:
                    if getattr(self, "_boundary_recovery", None) is not None:
                        self._enter_motion_hold(
                            self._latest_observation, camera=False,
                            message="Recovery stopped when control ownership changed; holding.",
                        )
                    self.controller.initialize(self._latest_observation.joint_positions)
                self._boundary_recovery_requested = False
                self._resume_motion_requested = False
                self._last_decision = {
                    "accepted": False,
                    "reason_code": "INPUT_INACTIVE",
                    "message": "control browser disconnected; motion stopped and torque remains enabled",
                }
            self._control_client_id = None

    def arm(self, client_id: str, confirmed: bool) -> None:
        if client_id != self._control_client_id:
            raise PermissionError("only the control browser can arm hardware")
        if confirmed is not True:
            raise PermissionError("physical arming requires an explicit button confirmation")
        with self._input_lock:
            if not self.router.input_is_fresh():
                raise PermissionError(
                    "focus this dashboard tab and wait for Input fresh before arming"
                )
        with self._state_lock:
            if self._armed:
                return
            try:
                observation = self.executor.submit_observation(priority=0).result(timeout=2.0)
                if self._camera_faults(observation):
                    raise RuntimeError("Restore the configured cameras before enabling torque")
                self._latest_observation = observation
                self._last_dispatch = None
                self.controller.initialize(observation.joint_positions)
                self.executor.submit_torque_action(True, priority=-10).result(timeout=2.0)
                self._lease_epoch = self.executor.acquire_motion("live_teleop")
                self._armed = True
                if self._control_source is ControlSource.LEADER:
                    self._leader_pickup_required = True
                    self._gripper_pickup_required = not self._gripper_clutch_frozen
                    self._reset_leader_gripper_limiter()
            except Exception as exc:
                self.disarm(f"arm request failed: {type(exc).__name__}: {exc}")
                raise

    def disarm(self, reason: str) -> None:
        with self._state_lock:
            self.executor.invalidate_motion_epoch_and_purge()
            try:
                self.executor.submit_torque_action(False, priority=-10).result(timeout=2.0)
            except Exception as exc:
                reason = f"{reason}; torque-off request failed: {type(exc).__name__}: {exc}"
            self._armed = False
            self._replay_torque_enabled = False
            self._boundary_recovery = None
            self._boundary_recovery_requested = False
            self._resume_motion_requested = False
            self._camera_hold_latched = False
            self._boundary_hold_latched = False
            self._pending_recovery_hold = False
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
        if kind in {"recover_camera_boundary", "resume_motion"}:
            if message.get("confirmed") is not True:
                raise PermissionError("recovery/resume requires explicit confirmation")
            with self._state_lock:
                if (not self._armed or getattr(self, "_replay_active", False)
                        or getattr(self, "_active_transition", None) is not None
                        or getattr(self, "_boundary_recovery", None) is not None):
                    raise RuntimeError("recovery/resume requires armed, idle live control")
                with self._input_lock:
                    if not self.router.input_is_fresh():
                        raise RuntimeError("fresh control input is required")
                    self.router.clear()
                if kind == "recover_camera_boundary":
                    self._boundary_recovery_requested = True
                else:
                    self._resume_motion_requested = True
            return
        if kind == "arm":
            self._software_abort_requested.clear()
            self.arm(client_id, message.get("confirmed") is True)
            return
        if kind == "disarm":
            self._software_abort_requested.set()
            self.disarm("operator disarmed physical hardware")
            return
        if kind == "reconfigure_camera":
            self.reconfigure_camera(
                client_id,
                role=str(message.get("role", "")),
                source_key=str(message.get("camera_key", "")),
                resolution_key=str(message.get("camera_resolution", "")),
            )
            return
        if kind in {"toggle_control_source", "toggle_gripper_clutch"}:
            if not self._armed:
                raise RuntimeError("enable follower torque before changing the live control source")
            event = (
                DiscreteEvent.TOGGLE_CONTROL_SOURCE
                if kind == "toggle_control_source"
                else DiscreteEvent.TOGGLE_GRIPPER_CLUTCH
            )
            with self._input_lock:
                if not self.router.input_is_fresh():
                    raise RuntimeError("focus this dashboard tab and wait for Input fresh")
                self.router.queue_event(event)
            return
        if kind == "authorize_transition":
            event = DiscreteEvent(str(message.get("event", "")))
            one_click_confirmed_events = {
                DiscreteEvent.WRIST_ROLL_REFERENCE_MINUS_90,
                DiscreteEvent.WRIST_ROLL_REFERENCE,
                DiscreteEvent.WRIST_ROLL_REFERENCE_PLUS_90,
            }
            expected = {
                DiscreteEvent.REQUEST_HOME: "MOVE HOME",
                DiscreteEvent.REQUEST_HOME_PRESERVE_WRIST: "MOVE PARTIAL HOME",
                DiscreteEvent.REQUEST_FOLD: "MOVE FOLD",
            }.get(event)
            one_click_confirmed = (
                event in one_click_confirmed_events
                and message.get("confirmed") is True
            )
            typed_confirmed = (
                expected is not None
                and str(message.get("confirmation", "")) == expected
            )
            if not (one_click_confirmed or typed_confirmed):
                raise PermissionError("transition confirmation did not match")
            if not self._armed:
                raise RuntimeError("enable torque before requesting a physical transition")
            with self._input_lock:
                if not self.router.input_is_fresh():
                    raise RuntimeError("focus this dashboard tab and wait for Input fresh")
            self._authorized_transition = (
                event,
                time.monotonic_ns() + int(5e9),
            )
            return
        if kind == "request_transition":
            event = DiscreteEvent(str(message.get("event", "")))
            if event not in {
                DiscreteEvent.REQUEST_HOME,
                DiscreteEvent.REQUEST_HOME_PRESERVE_WRIST,
                DiscreteEvent.REQUEST_FOLD,
                DiscreteEvent.REQUEST_LEADER_POSE,
            }:
                raise PermissionError(
                    "button transition supports home, fold, or the sampled leader pose"
                )
            if message.get("confirmed") is not True:
                raise PermissionError("button transition requires explicit confirmation")
            if not self._armed:
                raise RuntimeError("enable torque before requesting a physical transition")
            if (
                event is DiscreteEvent.REQUEST_LEADER_POSE
                and (
                    self._control_source is not ControlSource.LEADER
                    or self._leader_pose is None
                    or not getattr(self, "_leader_pose_fresh", False)
                    or getattr(self, "_leader_resume_requires_reselect", False)
                )
            ):
                raise RuntimeError(
                    "select leader control and wait for a currently fresh, reselected leader pose first"
                )
            leader_transition_pose = None
            if event is DiscreteEvent.REQUEST_LEADER_POSE:
                with self._state_lock:
                    if self._latest_observation is None:
                        raise RuntimeError("no measured follower pose is available")
                    leader_transition_pose = self._fresh_leader_pose_for_transition(
                        self._latest_observation.joint_positions
                    )
            with self._input_lock:
                if not self.router.input_is_fresh():
                    raise RuntimeError("focus this dashboard tab and wait for Input fresh")
                self._authorized_transition = (
                    event,
                    time.monotonic_ns() + int(5e9),
                )
                if event is DiscreteEvent.REQUEST_LEADER_POSE:
                    self._pending_leader_pose_transition = dict(leader_transition_pose)
                self.router.queue_event(event)
            return
        if kind == "marker_options":
            marker_kind = str(message.get("semantic_kind", "transit")).strip()
            exactness = str(message.get("exactness", "HARD"))
            if not marker_kind or exactness not in {"HARD", "SOFT"}:
                raise ValueError("invalid critical-point marker options")
            self._marker_kind = marker_kind
            self._marker_exactness = exactness
            return
        if kind == "replay_physical":
            if (self._camera_faults(self._latest_observation)
                    or getattr(self, "_camera_hold_latched", False)
                    or getattr(self, "_boundary_hold_latched", False)
                    or getattr(self, "_boundary_recovery", None) is not None):
                raise RuntimeError("Clear camera/clearance holds and Resume motion before replay")
            candidate_id = str(message.get("candidate_id", ""))
            confirmation = str(message.get("confirmation", ""))
            if self._replay_thread is not None and self._replay_thread.is_alive():
                raise RuntimeError("a physical replay is already running")
            self._replay_thread = threading.Thread(
                target=self._physical_replay_worker,
                args=(candidate_id, confirmation),
                name="so101-physical-replay",
                daemon=True,
            )
            self._replay_thread.start()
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
                code = str(message.get("code", ""))
                if code == "Escape":
                    self._software_abort_requested.set()
                self.router.key_down(code, sequence=sequence)
            elif kind == "key_up":
                self.router.key_up(str(message.get("code", "")), sequence=sequence)
            elif kind == "key_state_snapshot":
                codes = message.get("pressed_codes", [])
                if not isinstance(codes, list):
                    raise ValueError("pressed_codes must be a list")
                self.router.key_state_snapshot(codes, sequence=sequence)
            else:
                raise ValueError(f"unknown control message type {kind!r}")

    def reconfigure_camera(
        self,
        client_id: str,
        *,
        role: str,
        source_key: str,
        resolution_key: str,
    ) -> None:
        """Replace exactly one camera while keeping the follower and peer feed open."""

        if client_id != self._control_client_id:
            raise PermissionError("only the control browser can reconfigure cameras")
        if role not in {"global", "wrist"}:
            raise ValueError("camera role must be global or wrist")
        peer_role = "wrist" if role == "global" else "global"
        if source_key == self.camera_selection.get(peer_role):
            raise ValueError("global and wrist roles must use different camera sources")
        catalog = {str(item["key"]): dict(item) for item in self.camera_catalog}
        resolutions = {
            str(item["key"]): dict(item) for item in self.camera_resolution_options
        }
        if source_key not in catalog:
            raise ValueError(f"unknown camera source {source_key!r}")
        if resolution_key not in resolutions:
            raise ValueError(f"unknown camera resolution {resolution_key!r}")
        source = catalog[source_key]
        resolution = resolutions[resolution_key]
        # Camera selection is not a torque command. Hold the current pose and
        # purge queued motion writes, but never collapse the arm by disabling
        # torque merely because a video source is being changed.
        with self._state_lock:
            self._active_transition = None
            self._pending_lock_event = None
            if self._latest_observation is not None:
                measured = dict(self._latest_observation.joint_positions)
                self._latch_leader_source_hold(measured)
                if self._control_source is ControlSource.LEADER:
                    self._leader_pickup_required = True
                    self._gripper_pickup_required = not self._gripper_clutch_frozen
            with self._input_lock:
                self.router.clear()
            self._camera_reconfigure_active = True
        torque_state = "enabled" if self._armed else "disabled"
        self._last_decision = {
            "accepted": True,
            "reason_code": "CAMERA_RECONFIGURING",
            "message": (
                f"Opening the selected {role} camera; motion is held, torque remains "
                f"{torque_state}, and the {peer_role} camera remains connected."
            ),
        }
        try:
            raw_index = source["index"]
            device_index = (
                int(raw_index)
                if isinstance(raw_index, int) or str(raw_index).isdecimal()
                else Path(str(raw_index))
            )
            device = CameraDeviceConfig(
                index=device_index,
                display_name=str(source.get("name", source_key)),
                width=(
                    None
                    if resolution.get("width") is None
                    else int(resolution["width"])
                ),
                height=(
                    None
                    if resolution.get("height") is None
                    else int(resolution["height"])
                ),
                fps=(
                    25
                    if role == "wrist" and resolution_key == "1920x1080"
                    else 30
                ),
                fourcc=default_camera_fourcc(),
            )
            self.executor.submit_camera_reconfiguration(
                role,
                make_official_camera_factory(device, recovering=role == "wrist"),
                priority=0,
            ).result(timeout=8.0)
        except Exception as exc:
            with self._state_lock:
                self._camera_reconfigure_active = False
                self._last_decision = {
                    "accepted": False,
                    "reason_code": "CAMERA_RECONFIGURE_FAILED",
                    "message": (
                        f"{role.title()} camera change failed and the previous camera "
                        f"was retained when possible. Torque remained {torque_state}: "
                        f"{type(exc).__name__}: {exc}"
                    ),
                }
            raise
        with self._state_lock:
            self._camera_reconfigure_active = False
        with self._state_lock:
            self.camera_selection[role] = source_key
            self.camera_resolution_selection[role] = resolution_key
            assignment = dict(source)
            assignment.update(
                {
                    "resolution": resolution_key,
                    "width": resolution.get("width"),
                    "height": resolution.get("height"),
                }
            )
            self.camera_assignments[role] = assignment
        observation = self.executor.submit_observation(priority=0).result(timeout=2.0)
        if role not in observation.cameras:
            error = observation.camera_errors.get(role, "camera returned no frame")
            with self._state_lock:
                self._latest_observation = observation
                self._display_cameras.pop(role, None)
                self._last_decision = {
                    "accepted": False,
                    "reason_code": "CAMERA_UNAVAILABLE",
                    "message": f"{role.title()} camera opened but did not produce a frame: {error}",
                }
            return
        with self._state_lock:
            self._latest_observation = observation
            self._display_cameras.update(observation.cameras)
            self._last_decision = {
                "accepted": True,
                "reason_code": "CAMERA_RECONFIGURED",
                "message": f"{role.title()} camera updated; follower and {peer_role} camera stayed connected.",
            }

    def _toggle_control_source(self, measured: Mapping[str, float]) -> None:
        """Switch source without moving, homing, or changing follower torque."""

        self._active_transition = None
        self._pending_lock_event = None
        self._latch_leader_source_hold(measured)
        if self._control_source is ControlSource.LEADER:
            self._control_source = ControlSource.KEYBOARD
            self._leader_pose_fresh = False
            self._leader_pickup_required = False
            self._gripper_pickup_required = False
            target = self.controller.accepted_target
            LOGGER.info(
                "control_source_handoff source=leader destination=keyboard "
                "measured_joints=%s latched_xyz_m=%s orientation_mode=%s "
                "elevation_deg=%.3f wrist_roll_deg=%.3f torque_unchanged=true",
                {
                    name: round(float(measured[name]), 3)
                    for name in (*ARM_JOINT_NAMES, "gripper")
                },
                tuple(round(float(value), 6) for value in target.position_W_m),
                target.orientation_mode.value,
                math.degrees(target.elevation_rad),
                float(measured["wrist_roll"]),
            )
            self._last_decision = {
                "accepted": True,
                "reason_code": "CONTROL_SOURCE_KEYBOARD",
                "message": "Keyboard control active at the current follower pose; torque was unchanged.",
            }
            return
        if self._leader_reader is None or not self._leader_reader.connected:
            self._last_decision = {
                "accepted": False,
                "reason_code": ReasonCode.LEADER_UNAVAILABLE.value,
                "message": (
                    "Leader control is unavailable"
                    + (
                        f": {self._leader_error}"
                        if self._leader_error
                        else "; configure --leader-port or --remote-leader-bind-ip"
                    )
                ),
            }
            return
        self._control_source = ControlSource.LEADER
        self._leader_pose_fresh = False
        self._leader_resume_requires_reselect = False
        self._leader_pickup_required = True
        self._gripper_pickup_required = not self._gripper_clutch_frozen
        self._last_decision = {
            "accepted": True,
            "reason_code": ReasonCode.LEADER_PICKUP_REQUIRED.value,
            "message": "Leader selected; match the leader to the follower pose before control is handed over.",
        }

    def _toggle_gripper_clutch(self, measured: Mapping[str, float]) -> None:
        if self._control_source is not ControlSource.LEADER:
            self._last_decision = {
                "accepted": False,
                "reason_code": "GRIPPER_CLUTCH_KEYBOARD_MODE",
                "message": "The O gripper clutch applies only while leader control is selected.",
            }
            return
        # Freeze the follower at the measured pose before changing whether
        # future leader jaw targets are consumed. The previous jaw goal must
        # not remain active after the UI says the gripper is frozen.
        self._latch_leader_source_hold(measured)
        self._gripper_clutch_frozen = not self._gripper_clutch_frozen
        self._reset_leader_gripper_limiter()
        if self._gripper_clutch_frozen:
            self._gripper_pickup_required = False
            message = "Gripper frozen at its current follower position; arm joints still follow the leader."
        else:
            self._gripper_pickup_required = True
            message = "Gripper follow requested; match the leader jaw to the follower jaw to resume without a jump."
        self.controller.initialize(measured)
        self._last_decision = {
            "accepted": True,
            "reason_code": "GRIPPER_FROZEN" if self._gripper_clutch_frozen else ReasonCode.LEADER_PICKUP_REQUIRED.value,
            "message": message,
        }

    def _process_source_events(self, events, measured: Mapping[str, float]) -> bool:
        processed = False
        for event in events:
            if event is DiscreteEvent.TOGGLE_CONTROL_SOURCE:
                self._toggle_control_source(measured)
                processed = True
            elif event is DiscreteEvent.TOGGLE_GRIPPER_CLUTCH:
                self._toggle_gripper_clutch(measured)
                processed = True
        return processed

    def _pose_alignment_snapshot(
        self, measured: Mapping[str, float]
    ) -> dict[str, object]:
        try:
            follower_skeleton = arm_pose_skeleton(self.planner, measured)
            keyboard_mode = self._control_source is ControlSource.KEYBOARD
            leader_skeleton = (
                follower_skeleton
                if keyboard_mode
                else (
                    None
                    if self._leader_pose is None
                    else arm_pose_skeleton(self.planner, self._leader_pose)
                )
            )
            errors = dict(self._leader_alignment_errors)
            if self._leader_pickup_required:
                gated_errors = {
                    name: errors[name]
                    for name in ARM_JOINT_NAMES
                    if name in errors
                }
            elif self._gripper_pickup_required and "gripper" in errors:
                gated_errors = {"gripper": errors["gripper"]}
            elif self._gripper_clutch_frozen:
                gated_errors = {
                    name: errors[name]
                    for name in ARM_JOINT_NAMES
                    if name in errors
                }
            else:
                gated_errors = errors
            worst_joint = (
                None
                if not gated_errors
                else max(gated_errors, key=lambda name: abs(gated_errors[name]))
            )
            tolerance = (
                None
                if worst_joint is None
                else (
                    self._leader_gripper_pickup_tolerance_units
                    if worst_joint == "gripper"
                    else self._leader_pickup_tolerance_deg
                )
            )
            if keyboard_mode:
                status = "keyboard_attached"
            elif self._leader_pose is None:
                status = "awaiting_leader_sample"
            elif self._leader_pickup_required:
                status = "pickup_required"
            elif self._gripper_pickup_required:
                status = "gripper_pickup_required"
            else:
                status = "following"
            return {
                "status": status,
                "follower": follower_skeleton,
                "leader": leader_skeleton,
                "worst_joint": worst_joint,
                "worst_joint_display": (
                    None if worst_joint is None else DISPLAY_NAMES[worst_joint]
                ),
                "worst_error": (
                    None if worst_joint is None else float(errors[worst_joint])
                ),
                "leader_correction": (
                    None if worst_joint is None else -float(errors[worst_joint])
                ),
                "worst_tolerance": tolerance,
                "errors": errors,
                "arm_tolerance_deg": self._leader_pickup_tolerance_deg,
                "gripper_tolerance_units": (
                    self._leader_gripper_pickup_tolerance_units
                ),
            }
        except Exception as exc:
            return {
                "status": "render_unavailable",
                "message": f"{type(exc).__name__}: {exc}",
                "follower": None,
                "leader": None,
                "errors": {},
            }

    def _enter_protective_hold(
        self,
        observation,
        faults: list[Mapping[str, object]],
    ) -> None:
        """Replace an unreachable goal with the measured pose and keep torque on."""

        measured = dict(observation.joint_positions)
        names = tuple(str(item["display_name"]) for item in faults)
        if names != self._protective_hold_joints:
            try:
                self._latch_leader_source_hold(measured)
            except RuntimeError:
                self._protective_hold_joints = ()
                return
            self._protective_hold_joints = names
        if self._control_source is ControlSource.LEADER:
            self._leader_pickup_required = True
            if any("gripper" in str(item["display_name"]).casefold() for item in faults):
                self._gripper_clutch_frozen = True
                self._gripper_pickup_required = False
        self._last_decision = {
            "accepted": False,
            "reason_code": ReasonCode.PROTECTIVE_HOLD.value,
            "message": (
                f"Protective hold at the last movable pose: {', '.join(names)}. "
                "Torque remains enabled. Clear the obstruction; leader control resumes only after pickup alignment."
            ),
        }

    def _camera_faults(self, observation) -> dict[str, str]:
        errors = dict(getattr(observation, "camera_errors", {}))
        for role in getattr(self, "_required_camera_roles", ()):
            if role not in getattr(observation, "cameras", {}):
                errors.setdefault(role, "No frame from the configured camera")
        return errors

    def _enter_motion_hold(self, observation, *, camera: bool, message: str) -> None:
        """Cancel all pending motion and establish a motor-only measured hold."""
        if camera:
            self._camera_hold_latched = True
        else:
            self._boundary_hold_latched = True
        self._active_transition = None
        self._pending_lock_event = None
        self._authorized_transition = None
        self._pending_leader_pose_transition = None
        self._boundary_recovery = None
        self._boundary_recovery_requested = False
        self._resume_motion_requested = False
        with self._input_lock:
            self.router.clear()
        if getattr(self, "_replay_torque_enabled", False):
            # Replay already enabled torque; this does not arm or write torque.
            self._armed = True
        self._leader_pickup_required = True
        self._gripper_pickup_required = not getattr(self, "_gripper_clutch_frozen", False)
        self._leader_resume_requires_reselect = bool(
            getattr(getattr(self, "_leader_reader", None), "is_remote", False)
        )
        self._latch_leader_source_hold(observation.joint_positions)
        self._last_decision = {
            "accepted": False,
            "reason_code": ReasonCode.CAMERA_HOLD.value if camera else ReasonCode.CAMERA_BOUNDARY.value,
            "message": message,
        }

    def _process_motion_holds(self, observation, intent) -> bool:
        """Camera faults and boundary recovery take priority over every motion source."""
        if not (self._armed or getattr(self, "_replay_torque_enabled", False)):
            return False
        if getattr(self, "_pending_recovery_hold", False):
            self._pending_recovery_hold = False
            self._enter_motion_hold(
                observation, camera=False,
                message="Recovery stopped after an I/O timeout; holding the fresh measured pose.",
            )
            return True
        errors = self._camera_faults(observation)
        if errors:
            message = (
                f"Camera unavailable ({', '.join(sorted(errors))}); holding measured pose "
                "with torque enabled. Restore the cameras, then Resume motion."
            )
            if not getattr(self, "_camera_hold_latched", False):
                self._enter_motion_hold(observation, camera=True, message=message)
            else:
                self._last_decision = {
                    "accepted": False, "reason_code": ReasonCode.CAMERA_HOLD.value,
                    "message": message,
                }
                self._resume_motion_requested = False
                self._boundary_recovery_requested = False
            return True

        boundary = getattr(self, "camera_boundary", None)
        hazardous = bool(boundary and boundary.assess_joint_pose(
            self.planner, observation.joint_positions
        ).hazardous)
        self._boundary_recovery_needed = hazardous
        stale_recovery_health = any(
            self._health.get(name, {}).get("state", ServoHealthState.UNKNOWN.value)
            in {ServoHealthState.UNKNOWN.value, ServoHealthState.STALE.value}
            for name in ALL_JOINT_NAMES
        )
        recovery = getattr(self, "_boundary_recovery", None)
        requested = getattr(self, "_boundary_recovery_requested", False)
        self._boundary_recovery_requested = False
        if hazardous and recovery is None and not getattr(self, "_boundary_hold_latched", False):
            self._enter_motion_hold(
                observation, camera=False,
                message="Measured pose entered the camera boundary; holding. Use Recover camera clearance.",
            )
        if requested:
            if (not intent.input_fresh or stale_recovery_health or getattr(self, "_replay_active", False)
                    or self._active_transition is not None):
                self._last_decision = {
                    "accepted": False, "reason_code": ReasonCode.CAMERA_BOUNDARY.value,
                    "message": "Recovery requires fresh motor health and fresh, idle live control.",
                }
                return True
            if not hazardous:
                self._last_decision = {
                    "accepted": False, "reason_code": ReasonCode.CAMERA_BOUNDARY.value,
                    "message": "The measured pose is clear; use Resume motion if held.",
                }
                return True
            try:
                recovery = WristBoundaryRecovery(
                    self.planner, boundary, observation.joint_positions,
                    control_rate_hz=self.control_rate_hz,
                    started_ns=time.monotonic_ns(),
                    motion_envelope=getattr(self, "camera_motion_envelope", None),
                )
                self._enter_motion_hold(
                    observation, camera=False,
                    message="Starting a bounded wrist-only camera-clearance recovery.",
                )
                self._camera_hold_latched = False  # Fresh cameras were checked above.
                self._boundary_recovery = recovery
            except ValueError as exc:
                self._last_decision = {
                    "accepted": False, "reason_code": ReasonCode.CAMERA_BOUNDARY.value,
                    "message": str(exc),
                }
                return True
        if recovery is not None:
            try:
                if not intent.input_fresh:
                    raise ValueError("Recovery stopped because control input became inactive")
                if stale_recovery_health:
                    raise ValueError("Recovery stopped because motor health became stale")
                action = recovery.next_action(observation.joint_positions, now_ns=time.monotonic_ns())
                if action:
                    self._dispatch_deadline_ns = time.monotonic_ns() + int(DISPATCH_IO_DEADLINE_S * 1e9)
                    returned = self._dispatch(action)
                    recovery.validate_return(action, returned)
                if recovery.complete:
                    self._enter_motion_hold(
                        observation, camera=False,
                        message="Camera clearance recovered; holding. Select Resume motion to continue.",
                    )
                    self._boundary_recovery_needed = False
                else:
                    self._last_decision = {
                        "accepted": True, "reason_code": ReasonCode.CAMERA_RECOVERY.value,
                        "message": f"Slow wrist-only recovery toward {recovery.target_roll:.2f} degrees.",
                    }
            except (ValueError, TimeoutError) as exc:
                self._enter_motion_hold(observation, camera=False, message=str(exc))
            return True

        held = getattr(self, "_camera_hold_latched", False) or getattr(self, "_boundary_hold_latched", False)
        if getattr(self, "_resume_motion_requested", False):
            self._resume_motion_requested = False
            if hazardous or not intent.input_fresh or getattr(self, "_replay_active", False):
                self._last_decision = {
                    "accepted": False, "reason_code": ReasonCode.CAMERA_BOUNDARY.value,
                    "message": "Resume requires clear camera geometry, fresh cameras, and fresh live input.",
                }
                return True
            if held:
                self._latch_leader_source_hold(observation.joint_positions)
                with self._input_lock:
                    self.router.clear()
                self._camera_hold_latched = False
                self._boundary_hold_latched = False
                self._last_decision = {
                    "accepted": True, "reason_code": ReasonCode.OK.value,
                    "message": "Motion resumed from the measured pose; previous commands were discarded.",
                }
                return True  # Never execute the pre-resume intent on this tick.
        if held:
            if getattr(self, "_camera_hold_latched", False):
                self._last_decision = {
                    "accepted": False, "reason_code": ReasonCode.CAMERA_HOLD.value,
                    "message": "Cameras recovered; holding with torque enabled until Resume motion.",
                }
            return True
        return False

    def _leader_tick(self, observation, dt_s: float, intent) -> None:
        assert self._leader_reader is not None
        measured = dict(observation.joint_positions)
        try:
            leader = self._leader_reader.read_pose()
        except Exception as exc:
            self._leader_error = f"{type(exc).__name__}: {exc}"
            self._leader_pose = None
            self._leader_pose_fresh = False
            self._pending_leader_pose_transition = None
            self._leader_pickup_required = True
            self._gripper_pickup_required = not self._gripper_clutch_frozen
            self._leader_resume_requires_reselect = bool(
                getattr(self._leader_reader, "is_remote", False)
            )
            if not getattr(self, "_leader_source_fault_latched", False):
                try:
                    self._latch_leader_source_hold(measured)
                except RuntimeError:
                    return
                self._leader_source_fault_latched = True
            self._last_decision = {
                "accepted": False,
                "reason_code": ReasonCode.LEADER_UNAVAILABLE.value,
                "message": f"Leader read failed; follower is holding with torque enabled: {self._leader_error}",
            }
            return
        generation = int(getattr(self._leader_reader, "generation", 0))
        if generation != getattr(self, "_leader_source_generation", generation):
            self._leader_source_generation = generation
            self._leader_pickup_required = True
            self._gripper_pickup_required = not self._gripper_clutch_frozen
            self._leader_resume_requires_reselect = bool(
                getattr(self._leader_reader, "is_remote", False)
            )
            # A valid packet from a new publisher generation must invalidate
            # the prior session just as aggressively as stale/invalid input.
            try:
                self._latch_leader_source_hold(measured)
            except RuntimeError:
                return
            self._leader_source_fault_latched = True
            self._last_decision = {
                "accepted": False,
                "reason_code": ReasonCode.LEADER_PICKUP_REQUIRED.value,
                "message": (
                    "A new remote leader session/epoch was received. Match the "
                    "leader arm and jaw to the follower before control resumes."
                ),
            }
            self._leader_pose = leader
            self._leader_pose_fresh = False
            self._leader_alignment_errors = leader_alignment_errors(
                leader, measured, include_gripper=True
            )
            # Never dispatch on the packet that establishes a new remote
            # session/epoch. A subsequent fresh sample must pass pickup gates.
            return
        self._leader_source_fault_latched = False
        self._leader_error = None
        self._leader_pose = leader
        if getattr(self, "_leader_resume_requires_reselect", False):
            self._leader_pose_fresh = False
            self._last_decision = {
                "accepted": False,
                "reason_code": ReasonCode.LEADER_PICKUP_REQUIRED.value,
                "message": (
                    "Remote leader input recovered but remains latched off. "
                    "Press P to select keyboard, then P again to reselect the "
                    "leader and complete arm/jaw pickup."
                ),
            }
            return
        self._leader_pose_fresh = True
        errors = leader_alignment_errors(leader, measured, include_gripper=True)
        self._leader_alignment_errors = errors
        if self._leader_pickup_required:
            arm_errors = {name: errors[name] for name in ARM_JOINT_NAMES}
            if not leader_is_aligned(
                arm_errors,
                arm_tolerance_deg=self._leader_pickup_tolerance_deg,
                gripper_tolerance_units=self._leader_gripper_pickup_tolerance_units,
            ):
                worst = max(arm_errors, key=lambda name: abs(arm_errors[name]))
                self._last_decision = {
                    "accepted": False,
                    "reason_code": ReasonCode.LEADER_PICKUP_REQUIRED.value,
                    "message": (
                        f"Match leader {worst} to follower: error {errors[worst]:+.1f} "
                        f"{'units' if worst == 'gripper' else 'deg'}; follower remains frozen."
                    ),
                }
                return
            self._leader_pickup_required = False
            self._leader_joint_limiter.reset()
        if self._gripper_pickup_required and not self._gripper_clutch_frozen:
            gripper_error = leader["gripper"] - measured["gripper"]
            if abs(gripper_error) <= self._leader_gripper_pickup_tolerance_units:
                self._gripper_pickup_required = False
                self._reset_leader_gripper_limiter()

        limits = getattr(self.planner, "joint_limits_deg", {})
        outside = [
            f"{name}={leader[name]:.1f} outside [{limits[name][0]:.1f}, {limits[name][1]:.1f}]"
            for name in ARM_JOINT_NAMES
            if name in limits and not limits[name][0] <= leader[name] <= limits[name][1]
        ]
        if outside:
            self._leader_pickup_required = True
            self._last_decision = {
                "accepted": False,
                "reason_code": ReasonCode.JOINT_LIMIT.value,
                "message": "Leader target rejected: " + "; ".join(outside),
            }
            return
        if not 0.0 <= leader["gripper"] <= 100.0:
            self._gripper_clutch_frozen = True
            self._gripper_pickup_required = False
            self._last_decision = {
                "accepted": False,
                "reason_code": ReasonCode.JOINT_LIMIT.value,
                "message": (
                    f"Leader gripper target {leader['gripper']:.1f} is outside [0, 100]; "
                    "arm following is paused and the gripper clutch was frozen."
                ),
            }
            return
        proposal = self._leader_joint_limiter.propose(
            {name: measured[name] for name in ARM_JOINT_NAMES},
            {name: leader[name] for name in ARM_JOINT_NAMES},
            dt_s=dt_s,
        )
        if not proposal.feasible:
            self._leader_joint_limiter.brake(dt_s=dt_s)
            self._last_decision = {
                "accepted": False,
                "reason_code": ReasonCode.RATE_LIMIT.value,
                "message": proposal.message,
            }
            return
        target = dict(proposal.joint_positions)
        if self.camera_boundary is not None:
            assessment = self.camera_boundary.assess_joint_segment(
                self.planner, measured, target
            )
            if assessment.hazardous:
                self._leader_pickup_required = True
                self._last_decision = {
                    "accepted": False,
                    "reason_code": ReasonCode.CAMERA_BOUNDARY.value,
                    "message": "Leader target was stopped by the wrist-camera safety boundary.",
                }
                return
        action = {f"{name}.pos": value for name, value in target.items()}
        gripper_proposal = None
        if not self._gripper_clutch_frozen and not self._gripper_pickup_required:
            gripper_proposal = self._leader_gripper_limiter.propose(
                {"gripper": measured["gripper"]},
                {"gripper": leader["gripper"]},
                dt_s=dt_s,
            )
            if gripper_proposal.feasible:
                action["gripper.pos"] = gripper_proposal.joint_positions["gripper"]
            else:
                self._leader_gripper_limiter.brake(dt_s=dt_s)
        returned = dict(self._dispatch(action))
        self._leader_joint_limiter.commit(proposal)
        if gripper_proposal is not None and gripper_proposal.feasible:
            self._leader_gripper_limiter.commit(gripper_proposal)
        self.controller.initialize(
            {**measured, **{name.removesuffix(".pos"): value for name, value in returned.items()}}
        )
        target_state = self.controller.accepted_target
        assert target_state is not None
        decision = CommandDecision(
            accepted=True,
            reason_code=ReasonCode.OK,
            message="following official LeRobot SO-101 leader action",
            user_desired_target=target_state,
            accepted_achievable_target=target_state,
            sparse_action=returned,
        )
        self._last_decision = {
            "accepted": True,
            "reason_code": ReasonCode.OK.value,
            "message": decision.message,
            "write_keys": list(returned),
        }
        self._record_tick(intent, decision, observation)
        self._controller_event_sequence += 1

    def _latch_leader_source_hold(self, measured: Mapping[str, float]) -> None:
        """Purge prior-source work and hold measured pose without changing torque."""

        self.executor.invalidate_motion_epoch_and_purge()
        self.controller.initialize(measured)
        self._leader_joint_limiter.reset()
        self._reset_leader_gripper_limiter()
        if not self._armed:
            return
        hold_action = {
            f"{name}.pos": float(measured[name]) for name in ALL_JOINT_NAMES
        }
        failures = []
        for attempt in range(2):
            if attempt:
                self.executor.invalidate_motion_epoch_and_purge()
            self._lease_epoch = self.executor.acquire_motion("live_teleop")
            self._dispatch_deadline_ns = time.monotonic_ns() + int(
                DISPATCH_IO_DEADLINE_S * 1e9
            )
            try:
                returned = dict(self._dispatch(hold_action))
                mismatched = {
                    name: (hold_action[name], returned.get(name))
                    for name in hold_action
                    if name not in returned
                    or not math.isclose(
                        float(returned[name]), hold_action[name], abs_tol=1e-3
                    )
                }
                if mismatched:
                    raise RuntimeError(
                        f"follower altered/rejected measured hold targets: {mismatched}"
                    )
                return
            except Exception as hold_exc:
                failures.append(hold_exc)
                LOGGER.warning(
                    "remote_leader_hold_dispatch_failed attempt=%d error=%r",
                    attempt + 1,
                    hold_exc,
                )
        detail = "; ".join(f"{type(exc).__name__}: {exc}" for exc in failures)
        self.disarm(f"measured follower hold could not be established: {detail}")
        raise RuntimeError("measured follower hold could not be established")

    def _reset_leader_gripper_limiter(self) -> None:
        limiter = getattr(self, "_leader_gripper_limiter", None)
        if limiter is not None:
            limiter.reset()

    def _fresh_leader_pose_for_transition(
        self, measured: Mapping[str, float]
    ) -> dict[str, float]:
        """Revalidate leader state at transition authorization/execution time."""

        if self._leader_reader is None or self._control_source is not ControlSource.LEADER:
            raise RuntimeError("leader control is not active")
        if getattr(self, "_leader_resume_requires_reselect", False):
            raise RuntimeError("remote leader must be reselected before leader-derived motion")
        if not getattr(self, "_leader_pose_fresh", False):
            raise RuntimeError("no currently fresh leader sample is authorized")
        try:
            pose = self._leader_reader.read_pose()
        except Exception as exc:
            self._leader_pose = None
            self._leader_pose_fresh = False
            self._pending_leader_pose_transition = None
            self._leader_pickup_required = True
            self._gripper_pickup_required = not self._gripper_clutch_frozen
            self._leader_resume_requires_reselect = bool(
                getattr(self._leader_reader, "is_remote", False)
            )
            if not getattr(self, "_leader_source_fault_latched", False):
                self._latch_leader_source_hold(measured)
                self._leader_source_fault_latched = True
            raise RuntimeError(f"leader sample is not fresh: {exc}") from exc
        generation = int(getattr(self._leader_reader, "generation", 0))
        if generation != getattr(self, "_leader_source_generation", generation):
            self._leader_source_generation = generation
            self._leader_pose = None
            self._leader_pose_fresh = False
            self._pending_leader_pose_transition = None
            self._leader_pickup_required = True
            self._gripper_pickup_required = not self._gripper_clutch_frozen
            self._leader_resume_requires_reselect = bool(
                getattr(self._leader_reader, "is_remote", False)
            )
            self._latch_leader_source_hold(measured)
            self._leader_source_fault_latched = True
            raise RuntimeError("leader session/epoch changed before transition execution")
        self._leader_pose = dict(pose)
        self._leader_pose_fresh = True
        return dict(pose)

    def _dispatch(self, action: Mapping[str, float]) -> Mapping[str, float]:
        if not self._armed or self._lease_epoch is None:
            raise RuntimeError("physical hardware is not armed")
        if time.monotonic_ns() > self._dispatch_deadline_ns:
            raise TimeoutError("IK/control deadline elapsed before physical dispatch")
        result = self.executor.submit_sparse_dispatch(
            action,
            owner="live_teleop",
            motion_lease_epoch=self._lease_epoch,
            priority=5,
            deadline_monotonic_ns=(
                time.monotonic_ns() + int(DISPATCH_IO_DEADLINE_S * 1e9)
            ),
        ).result(timeout=DISPATCH_RESULT_TIMEOUT_S)
        self._last_dispatch = result
        return result.effective_return

    def _configuration_snapshot(self) -> dict[str, object]:
        return {
            "backend": "physical",
            "control_source": self._control_source.value,
            "control_rate_hz": self.control_rate_hz,
            "camera_target_fps": self.camera_target_fps,
            "leader_poll_rate_hz": self.leader_poll_rate_hz,
            "camera_boundary_loaded": self.camera_boundary is not None,
            "camera_extrinsic_loaded": self.camera_extrinsic is not None,
            "camera_motion_envelope_loaded": self.camera_motion_envelope is not None,
            "preset_names": sorted(self.presets),
        }

    def _update_health(self, observation) -> None:
        now_ns = observation.read_complete_monotonic_ns
        dt_s = max(1e-6, (now_ns - self._previous_observation_ns) / 1e9)
        effective = self.controller.effective_dispatched_target or observation.joint_positions
        for name in ALL_JOINT_NAMES:
            position = observation.joint_positions[name]
            signals = ServoSignals(
                joint_name=name,
                sample_monotonic_ns=min(self._telemetry_times.values(), default=now_ns),
                position=position,
                commanded=float(effective[name]),
                velocity=(position - self._previous_positions[name]) / dt_s,
                load_raw=self._telemetry.get("Present_Load", {}).get(name),
                current_raw=self._telemetry.get("Present_Current", {}).get(name),
                temperature_c=self._telemetry.get("Present_Temperature", {}).get(name),
                voltage_raw=self._telemetry.get("Present_Voltage", {}).get(name),
                status_raw=self._telemetry.get("Status", {}).get(name),
                moving_raw=self._telemetry.get("Moving", {}).get(name),
                torque_enabled=self._telemetry.get("Torque_Enable", {}).get(name),
                read_ok=self._telemetry_read_failures < 3,
            )
            health = self.health_classifier.classify(signals, now_monotonic_ns=now_ns)
            self._health[name] = {
                "display_name": health.display_name,
                "state": health.state.value,
                "message": health.message,
                "position": position,
                "tracking_error": signals.tracking_error,
                "load_raw": signals.load_raw,
                "current_raw": signals.current_raw,
                "temperature_c": signals.temperature_c,
                "voltage_raw": signals.voltage_raw,
                "status_raw": signals.status_raw,
                "moving_raw": signals.moving_raw,
                "torque_enabled": signals.torque_enabled,
                "sample_age_s": health.sample_age_s,
            }
        self._previous_positions = dict(observation.joint_positions)
        self._previous_observation_ns = now_ns

    def _poll_telemetry(self, now_ns: int) -> None:
        pending = self._telemetry_future
        if pending is not None:
            if not pending.done():
                return
            self._telemetry_future = None
            try:
                sample = pending.result()
                self._telemetry[sample.register] = dict(sample.values)
                self._telemetry_times[sample.register] = sample.sample_monotonic_ns
                self._telemetry_read_failures = 0
            except Exception:
                self._telemetry_read_failures += 1
        if now_ns - self._last_telemetry_ns < int(0.04e9):
            return
        try:
            register = next(self._telemetry_registers)
        except StopIteration:
            self._telemetry_registers = iter(
                ("Present_Load", "Present_Current", "Present_Temperature", "Present_Voltage", "Status", "Moving", "Torque_Enable")
            )
            register = next(self._telemetry_registers)
        try:
            self._telemetry_future = self.executor.submit_named_telemetry(
                register,
                priority=40,
                deadline_monotonic_ns=now_ns + int(0.15e9),
            )
        except Exception:
            self._telemetry_read_failures += 1
        self._last_telemetry_ns = now_ns

    def _tick_sync(self, intent, dt_s: float) -> None:
        with self._state_lock:
            now_ns = time.monotonic_ns()
            include_cameras = (
                now_ns - self._last_camera_observation_ns
                >= self._camera_observation_period_ns
            )
            observation = self.executor.submit_observation(
                priority=10,
                deadline_monotonic_ns=(
                    time.monotonic_ns() + int(OBSERVATION_IO_DEADLINE_S * 1e9)
                ),
                include_cameras=include_cameras,
            ).result(timeout=OBSERVATION_RESULT_TIMEOUT_S)
            if include_cameras:
                self._last_camera_observation_ns = observation.read_complete_monotonic_ns
            self._latest_observation = observation
            # Preserve the most recent valid role frame across an isolated
            # timeout. The snapshot still reports the current camera error;
            # the panel no longer flashes to disconnected on one missed frame.
            self._display_cameras.update(observation.cameras)
            self._poll_telemetry(observation.read_complete_monotonic_ns)
            self._update_health(observation)
            if self._armed and DiscreteEvent.SOFTWARE_ABORT in intent.discrete_events:
                self.disarm("operator requested software abort")
                return
            if self._disarm_for_immediate_health_fault():
                return
            soft_faults = [value for value in self._health.values() if value["state"] in {
                ServoHealthState.STALLED.value, ServoHealthState.OVERLOADED.value,
            }]
            if soft_faults and getattr(self, "_replay_active", False):
                self.disarm("Replay stopped after servo stall/overload")
                return
            if soft_faults and (getattr(self, "_boundary_recovery", None) is not None
                                or getattr(self, "_boundary_recovery_requested", False)):
                self._boundary_recovery = None
                self._boundary_recovery_requested = False
                self._enter_protective_hold(observation, soft_faults)
                return
            if self._process_motion_holds(observation, intent):
                return
            if getattr(self, "_replay_active", False):
                return
            if getattr(self, "_camera_reconfigure_active", False):
                self.controller.initialize(observation.joint_positions)
                return
            if self._armed and not intent.input_fresh:
                self._active_transition = None
                self._pending_lock_event = None
                self.controller.initialize(observation.joint_positions)
                self._last_decision = {
                    "accepted": False,
                    "reason_code": "INPUT_INACTIVE",
                    "message": "browser input inactive; motion stopped and torque remains enabled",
                }
                return
            if not self._armed:
                self._handle_workflow_events(intent.discrete_events, observation.joint_positions)
                return
            if self._process_source_events(
                intent.discrete_events, observation.joint_positions
            ):
                return
            self._dispatch_deadline_ns = (
                time.monotonic_ns() + int(DISPATCH_IO_DEADLINE_S * 1e9)
            )
            hard_faults = [
                value
                for value in self._health.values()
                if value["state"]
                in {
                    ServoHealthState.STALLED.value,
                    ServoHealthState.OVERLOADED.value,
                    ServoHealthState.SERVO_FAULT.value,
                    ServoHealthState.OFFLINE.value,
                    ServoHealthState.THERMAL_OR_VOLTAGE_FAULT.value,
                }
            ]
            hard_fault = hard_faults[0] if hard_faults else None
            if self._replay_active and hard_fault is not None:
                self.executor.invalidate_motion_epoch_and_purge()
                self.executor.submit_torque_action(False, priority=-20)
                self.workflow.status_message = (
                    f"Replay aborted: {hard_fault['display_name']} {hard_fault['state']}"
                )
                return
            if hard_fault is not None:
                immediate = next(
                    (
                        value for value in hard_faults
                        if value["state"] in {
                            ServoHealthState.SERVO_FAULT.value,
                            ServoHealthState.OFFLINE.value,
                            ServoHealthState.THERMAL_OR_VOLTAGE_FAULT.value,
                        }
                    ),
                    None,
                )
                if immediate is not None:
                    self.disarm(f"{immediate['display_name']}: {immediate['state']}")
                    return
                self._enter_protective_hold(observation, hard_faults)
                return
            self._protective_hold_joints = ()
            self._handle_workflow_events(intent.discrete_events, observation.joint_positions)
            if not self._armed:
                return
            if self._active_transition is None:
                self._start_transition_if_requested(intent, observation.joint_positions)
                if self._active_transition is not None:
                    return
            if self._active_transition is not None:
                if not self._remote_leader_transition_is_fresh(observation):
                    return
                motion_requested = any(
                    abs(float(value)) > 0.0
                    for value in (
                        *intent.translation_velocity_W_m_s,
                        intent.elevation_rate_rad_s,
                        intent.tool_roll_rate_rad_s,
                        intent.jaw_velocity_units_s,
                    )
                )
                log_now_ns = time.monotonic_ns()
                if (
                    motion_requested
                    and log_now_ns - self._last_transition_input_log_ns >= int(1e9)
                ):
                    LOGGER.warning(
                        "interactive_jog_suppressed active_transition=%s "
                        "sample=%d/%d held_keys=%s",
                        self._active_transition.name,
                        self._active_transition.sample_index,
                        len(self._active_transition.plan.samples) - 1,
                        list(intent.held_codes),
                    )
                    self._last_transition_input_log_ns = log_now_ns
                effective = self.controller.effective_dispatched_target or dict(observation.joint_positions)
                action = self._active_transition.next_sparse(observation.joint_positions)
                returned = {}
                if action:
                    returned = dict(self._dispatch(action))
                    try:
                        returned = bounded_transition_return(
                            action, returned, observation.joint_positions
                        )
                    except ValueError as exc:
                        self.disarm(f"transition dispatch was unsafe: {exc}")
                        return
                    effective.update({name.removesuffix(".pos"): value for name, value in returned.items()})
                transition_target = self.controller.accepted_target
                assert transition_target is not None
                transition_decision = CommandDecision(
                    accepted=True,
                    reason_code=ReasonCode.OK,
                    message=f"executing {self._active_transition.name} transition",
                    user_desired_target=transition_target,
                    accepted_achievable_target=transition_target,
                    sparse_action=returned,
                )
                self._record_tick(intent, transition_decision, observation)
                self._controller_event_sequence += 1
                if self._active_transition.complete:
                    name = self._active_transition.name
                    self._active_transition = None
                    arrived = self.executor.submit_observation(priority=0).result(timeout=2.0)
                    self._latest_observation = arrived
                    self.controller.initialize(arrived.joint_positions)
                    lock_event = self._pending_lock_event
                    self._pending_lock_event = None
                    lock_decision = (
                        None
                        if lock_event is None
                        else self.controller.apply_mode_event(
                            lock_event, arrived.joint_positions
                        )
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
            if self._control_source is ControlSource.LEADER:
                self._leader_tick(observation, dt_s, intent)
                return
            handled = {
                DiscreteEvent.TOGGLE_CONTROL_SOURCE,
                DiscreteEvent.TOGGLE_GRIPPER_CLUTCH,
                DiscreteEvent.WRIST_ROLL_REFERENCE_MINUS_90,
                DiscreteEvent.WRIST_ROLL_REFERENCE,
                DiscreteEvent.WRIST_ROLL_REFERENCE_PLUS_90,
                DiscreteEvent.REQUEST_HOME,
                DiscreteEvent.REQUEST_HOME_PRESERVE_WRIST,
                DiscreteEvent.REQUEST_FOLD,
                DiscreteEvent.REQUEST_LEADER_POSE,
            }
            intent = replace(
                intent,
                discrete_events=tuple(event for event in intent.discrete_events if event not in handled),
            )
            decision = self.controller.step(
                intent,
                measured=observation.joint_positions,
                dt_s=dt_s,
                dispatch=self._dispatch,
            )
            self._last_decision = {
                "accepted": decision.accepted,
                "reason_code": decision.reason_code.value,
                "message": (
                    f"{decision.message} Click Move to home to enter the centered "
                    "IK-drivable range."
                    if decision.reason_code is ReasonCode.IK_NO_CONVERGENCE
                    else decision.message
                ),
                "write_keys": list(decision.sparse_action),
            }
            diagnostic_reason = decision.reason_code in {
                ReasonCode.RATE_LIMIT,
                ReasonCode.IK_NO_CONVERGENCE,
                ReasonCode.JOINT_LIMIT,
                ReasonCode.CAMERA_BOUNDARY,
            }
            limiter_braking = "limiter is braking" in decision.message or decision.message.startswith(
                "direction reversal is braking"
            )
            retained_translation = "retained" in decision.message
            if intent.has_continuous_motion and (
                diagnostic_reason or limiter_braking or retained_translation
            ):
                now_log_ns = time.monotonic_ns()
                signature = (
                    decision.reason_code.value,
                    decision.message,
                    intent.held_codes,
                )
                if (
                    signature != self._last_control_diagnostic_signature
                    or now_log_ns - self._last_control_diagnostic_ns >= int(1e9)
                ):
                    log = LOGGER.warning if diagnostic_reason else LOGGER.info
                    log(
                        "interactive_motion_diagnostic accepted=%s reason=%s "
                        "held_keys=%s velocity_W_m_s=%s elevation_rate_deg_s=%.3f "
                        "roll_rate_deg_s=%.3f pending_translation_mm=%s message=%r "
                        "accepted_xyz_m=%s desired_xyz_m=%s measured_joints=%s "
                        "limiter_velocity_deg_s=%s",
                        decision.accepted,
                        decision.reason_code.value,
                        list(intent.held_codes),
                        tuple(round(value, 6) for value in intent.translation_velocity_W_m_s),
                        math.degrees(intent.elevation_rate_rad_s),
                        math.degrees(intent.tool_roll_rate_rad_s),
                        tuple(
                            round(value * 1000.0, 4)
                            for value in self.controller.pending_translation_W_m
                        ),
                        decision.message,
                        tuple(
                            round(value, 6)
                            for value in decision.accepted_achievable_target.position_W_m
                        ),
                        tuple(
                            round(value, 6)
                            for value in decision.user_desired_target.position_W_m
                        ),
                        {
                            name: round(float(observation.joint_positions[name]), 3)
                            for name in (*ARM_JOINT_NAMES, "gripper")
                        },
                        {
                            name: round(float(value), 3)
                            for name, value in self.controller.joint_limiter.committed_velocity.items()
                        },
                    )
                    self._last_control_diagnostic_signature = signature
                    self._last_control_diagnostic_ns = now_log_ns
            self._record_tick(intent, decision, observation)
            if decision.reason_code in {
                ReasonCode.ACTION_ALTERED,
                ReasonCode.DISPATCH_FAILED,
                ReasonCode.IK_DEADLINE,
            }:
                self.disarm(decision.message)
            self._controller_event_sequence += 1

    def _disarm_for_immediate_health_fault(self) -> bool:
        if not (self._armed or getattr(self, "_replay_torque_enabled", False)):
            return False
        immediate_states = {
            ServoHealthState.SERVO_FAULT.value,
            ServoHealthState.OFFLINE.value,
            ServoHealthState.THERMAL_OR_VOLTAGE_FAULT.value,
        }
        immediate = next(
            (
                value
                for value in self._health.values()
                if value["state"] in immediate_states
            ),
            None,
        )
        if immediate is None:
            return False
        self.disarm(f"{immediate['display_name']}: {immediate['state']}")
        return True

    def _remote_leader_transition_is_fresh(self, observation) -> bool:
        transition = self._active_transition
        if not (
            transition is not None
            and transition.name == "leader-pose"
            and self._leader_reader is not None
            and getattr(self._leader_reader, "is_remote", False)
        ):
            return True
        try:
            self._fresh_leader_pose_for_transition(observation.joint_positions)
            return True
        except Exception as exc:
            self._active_transition = None
            self._pending_leader_pose_transition = None
            if self._armed:
                self._last_decision = {
                    "accepted": False,
                    "reason_code": ReasonCode.LEADER_UNAVAILABLE.value,
                    "message": (
                        "Remote leader became invalid during the sampled-pose "
                        f"transition: {exc}. Measured hold established."
                    ),
                }
            return False

    def _record_tick(self, intent, decision: CommandDecision, observation) -> None:
        if self.recorder is None:
            return
        dispatch = self._last_dispatch
        self.recorder.append_controller_event(
            self._controller_event_sequence,
            intent,
            decision,
            observation_sequence=observation.sequence,
            write_sequence=None if dispatch is None else dispatch.write_sequence,
            servo_health=self._health,
        )
        if (
            observation.read_complete_monotonic_ns - self._last_dataset_frame_ns
            < self._dataset_period_ns
        ):
            return
        if observation.camera_errors:
            failed = ", ".join(sorted(observation.camera_errors))
            self.workflow.status_message = (
                f"Dataset frame skipped while {failed} camera feed is unavailable"
            )
            return
        effective = self.controller.effective_dispatched_target
        assert effective is not None
        self.recorder.append_dataset_frame(
            observation,
            effective,
            controller_event_sequence=self._controller_event_sequence,
            decision=decision,
            measured_tcp_position_m=tuple(
                float(value) for value in self.planner.forward(observation.joint_positions)[:3, 3]
            ),
            write_sequence=None if dispatch is None else dispatch.write_sequence,
            write_keys=tuple(decision.sparse_action),
            send_action_return=None if dispatch is None else dispatch.effective_return,
        )
        self._last_dataset_frame_ns = observation.read_complete_monotonic_ns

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
            if self.recorder is not None:
                self.recorder.request_critical_point(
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
        if DiscreteEvent.REPLAY_SIMULATION in events:
            selected = self.workflow.selected_candidate
            bundle = self.workflow.bundle
            if self._simulation is None:
                self.workflow.status_message = "No MuJoCo scene is loaded for simulation replay"
            elif selected is None or bundle is None:
                self.workflow.status_message = "No accepted candidate selected"
            else:
                if self._armed:
                    self.disarm("simulation candidate replay requested")
                report = self.replay.replay_simulation(
                    bundle, selected.candidate_id, real_time=False
                )
                if report.success:
                    self._simulation_passed_candidates.add(selected.candidate_id)
                self.workflow.status_message = report.message
        if DiscreteEvent.DISCARD_EPISODE in events:
            if self._armed:
                self.disarm("discarding the current episode")
            self.workflow.discard()
            if self.recorder is not None:
                self.recorder.abort("operator discarded episode")
                self.recorder.start(self.workflow.task, self._configuration_snapshot())
        if DiscreteEvent.FINISH_EPISODE in events and self.recorder is not None:
            if self._armed:
                self.disarm("saving the current episode")
            try:
                reference = self.recorder.finish()
                self.workflow.status_message = (
                    f"Saved episode {reference.episode_index} with {reference.frame_count} frames"
                )
                self.recorder.start(self.workflow.task, self._configuration_snapshot())
            except RuntimeError as exc:
                self.workflow.status_message = str(exc)

    def _candidate_physical_safe(self, candidate_id: str) -> bool:
        bundle = self.workflow.bundle
        if bundle is None:
            return False
        candidate = next(
            (item for item in bundle.candidates if item.candidate_id == candidate_id),
            None,
        )
        if candidate is None or candidate.plan is None or self.camera_boundary is None:
            return False
        previous = {
            **dict(candidate.plan.samples[0].joint_positions_deg),
            "gripper": candidate.plan.samples[0].gripper_position,
        }
        for sample in candidate.plan.samples[1:]:
            current = {
                **dict(sample.joint_positions_deg),
                "gripper": sample.gripper_position,
            }
            assessment = self.camera_boundary.assess_joint_segment(
                self.planner, previous, current
            )
            if assessment.hazardous:
                return False
            previous = current
        return True

    def _physical_replay_worker(self, candidate_id: str, confirmation: str) -> None:
        bundle = self.workflow.bundle
        if bundle is None:
            self.workflow.status_message = "No generated bundle is available"
            return
        if (self._camera_faults(self._latest_observation)
                or getattr(self, "_camera_hold_latched", False)
                or getattr(self, "_boundary_hold_latched", False)):
            self.workflow.status_message = "Clear camera/clearance holds and Resume motion before replay"
            return
        self._replay_active = True
        try:
            with self._state_lock:
                self.disarm("switching from live teleop to candidate replay")
                self._software_abort_requested.clear()
                self.executor.submit_torque_action(True, priority=-20).result(timeout=2.0)
                self._replay_torque_enabled = True
            report = self.replay.replay_hardware(
                bundle,
                candidate_id,
                typed_confirmation=confirmation,
                simulation_passed=candidate_id in self._simulation_passed_candidates,
                physical_safe=self._candidate_physical_safe(candidate_id),
                required_artifact_hashes=dict(self.workflow.artifact_hashes),
                abort_check=lambda: (
                    self._software_abort_requested.is_set()
                    or not self.router.input_is_fresh()
                    or getattr(self, "_camera_hold_latched", False)
                    or getattr(self, "_boundary_hold_latched", False)
                    or bool(self._camera_faults(self._latest_observation))
                ),
            )
            self.workflow.status_message = report.message
        except Exception as exc:
            self.workflow.status_message = f"Physical replay rejected: {type(exc).__name__}: {exc}"
        finally:
            with self._state_lock:
                self._replay_active = False
                retain_hold = (
                    getattr(self, "_replay_torque_enabled", False)
                    and not self._software_abort_requested.is_set()
                    and (getattr(self, "_camera_hold_latched", False)
                         or getattr(self, "_boundary_hold_latched", False)
                         or bool(self._camera_faults(self._latest_observation)))
                )
                if retain_hold:
                    # Replay invalidates its lease in finally. Re-establish a
                    # measured hold under the live owner, without a torque-off.
                    try:
                        observation = self.executor.submit_observation(
                            priority=0, include_cameras=False,
                        ).result(timeout=2.0)
                        self._enter_motion_hold(
                            observation, camera=True,
                            message="Replay stopped after camera/clearance loss; holding with torque enabled.",
                        )
                    except Exception as exc:
                        self.disarm(f"Replay motor hold failed: {exc}")
                        self.workflow.status_message = f"Replay motor hold failed: {exc}"
                    self._replay_torque_enabled = False
                else:
                    self.disarm("Physical replay finished or stopped")

    def _start_transition_if_requested(self, intent, measured: Mapping[str, float]) -> None:
        requested = [
            event
            for event in intent.discrete_events
            if event
            in {
                DiscreteEvent.WRIST_ROLL_REFERENCE_MINUS_90,
                DiscreteEvent.WRIST_ROLL_REFERENCE,
                DiscreteEvent.WRIST_ROLL_REFERENCE_PLUS_90,
                DiscreteEvent.REQUEST_HOME,
                DiscreteEvent.REQUEST_HOME_PRESERVE_WRIST,
                DiscreteEvent.REQUEST_FOLD,
                DiscreteEvent.REQUEST_LEADER_POSE,
            }
        ]
        if not requested:
            return
        if len(requested) > 1:
            self._authorized_transition = None
            self._last_decision = {
                "accepted": False,
                "reason_code": ReasonCode.NO_CHANGE.value,
                "message": "only one transition shortcut can start per tick",
            }
            return
        event = requested[0]
        target = self.controller.accepted_target
        if target is None:
            return
        authorized = self._authorized_transition
        self._authorized_transition = None
        if (
            authorized is None
            or authorized[0] is not event
            or time.monotonic_ns() > authorized[1]
        ):
            self._last_decision = {
                "accepted": False,
                "reason_code": "DEADMAN_RELEASED",
                "message": "physical transition authorization expired or no longer matches the requested transition",
            }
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
                wrist_view_limits = MotionLimits(
                    control_rate_hz=self.control_rate_hz,
                    max_joint_speed_deg_s=WRIST_VIEW_MAX_SPEED_DEG_S,
                    max_joint_acceleration_deg_s2=WRIST_VIEW_MAX_ACCELERATION_DEG_S2,
                )
                plan = plan_wrist_roll_transition(
                    self.planner,
                    measured,
                    absolute_roll,
                    wrist_view_limits,
                    segment_validator=self._validate_physical_segment,
                )
                name = f"wrist-roll {absolute_roll:+.1f} deg"
            elif event is DiscreteEvent.REQUEST_LEADER_POSE:
                sampled_leader = self._pending_leader_pose_transition
                self._pending_leader_pose_transition = None
                if sampled_leader is None:
                    raise ValueError("no sampled leader pose is available")
                self._fresh_leader_pose_for_transition(measured)
                plan = plan_joint_pose_transition(
                    self.planner,
                    measured,
                    sampled_leader,
                    MotionLimits(
                        control_rate_hz=self.control_rate_hz,
                        max_joint_speed_deg_s=PRESET_MAX_SPEED_DEG_S,
                        max_joint_acceleration_deg_s2=PRESET_MAX_ACCELERATION_DEG_S2,
                    ),
                    name="leader-pose",
                    segment_validator=self._validate_physical_segment,
                )
                name = "leader-pose"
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
                    segment_validator=self._validate_physical_segment,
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
            if self._control_source is ControlSource.LEADER:
                # The preset/view transition intentionally moved the follower
                # away from the leader. Require a fresh manual pickup after it
                # completes instead of snapping back to the old leader pose.
                self._leader_pickup_required = True
                self._gripper_pickup_required = not self._gripper_clutch_frozen
            LOGGER.info(
                "transition_started name=%s samples=%d measured=%s final_target=%s",
                name,
                len(plan.samples),
                {
                    joint: round(float(measured[joint]), 3)
                    for joint in (*ARM_JOINT_NAMES, "gripper")
                },
                {
                    feature.removesuffix(".pos"): round(float(value), 3)
                    for feature, value in plan.samples[-1].to_lerobot_action().items()
                },
            )
            self._last_decision = {
                "accepted": True,
                "reason_code": "OK",
                "message": f"started preflighted {name} transition",
            }
        except Exception as exc:
            self._pending_lock_event = None
            if (
                not self._armed
                and self._last_decision is not None
                and self._last_decision.get("reason_code") == "SOFTWARE_ABORT"
            ):
                return
            reason_code = transition_rejection_reason(exc)
            self._last_decision = {
                "accepted": False,
                "reason_code": reason_code.value,
                "message": f"{type(exc).__name__}: {exc}",
            }

    def _validate_physical_segment(
        self, start: Mapping[str, float], end: Mapping[str, float]
    ) -> None:
        if self.camera_boundary is not None:
            assessment = self.camera_boundary.assess_joint_segment(self.planner, start, end)
            if assessment.hazardous:
                raise ValueError("wrist-camera contact boundary rejected transition")

    def _control_loop_sync(self) -> None:
        """Run both keyboard and leader motion outside browser/camera workers."""

        period_s = 1.0 / self.control_rate_hz
        rate_window_started = time.monotonic()
        rate_window_cycles = 0
        while self._running:
            started = time.monotonic()
            now_ns = time.monotonic_ns()
            dt_s = max(1e-4, min(0.25, (now_ns - self._last_tick_ns) / 1e9))
            self._last_tick_ns = now_ns
            with self._input_lock:
                intent = self.router.build_intent(now_ns=now_ns)
            try:
                self._tick_sync(intent, dt_s)
            except TimeoutError as exc:
                self._pause_after_io_timeout(exc)
            except Exception as exc:
                self.disarm(
                    f"physical control fault: {type(exc).__name__}: {exc}"
                )
            rate_window_cycles += 1
            rate_elapsed = time.monotonic() - rate_window_started
            if rate_elapsed >= 5.0:
                self._robot_control_actual_fps = rate_window_cycles / rate_elapsed
                leader_stats = (
                    None
                    if self._leader_reader is None
                    else self._leader_reader.polling_stats()
                )
                measured_leader_hz = (
                    None
                    if leader_stats is None
                    else float(leader_stats["actual_hz"])
                )
                log_rate = (
                    LOGGER.warning
                    if (
                        measured_leader_hz is not None
                        and not getattr(self._leader_reader, "is_remote", False)
                        and measured_leader_hz < 240.0
                    )
                    else LOGGER.info
                )
                log_rate(
                    "control_rates follower_hz=%.1f target_follower_hz=%.1f "
                    "leader_hz=%s target_leader_hz=%.1f%s",
                    self._robot_control_actual_fps,
                    self.control_rate_hz,
                    "n/a"
                    if measured_leader_hz is None
                    else f"{measured_leader_hz:.1f}",
                    self.leader_poll_rate_hz,
                    " leader serial I/O is below 240 Hz"
                    if (
                        measured_leader_hz is not None
                        and not getattr(self._leader_reader, "is_remote", False)
                        and measured_leader_hz < 240.0
                    )
                    else "",
                )
                rate_window_started = time.monotonic()
                rate_window_cycles = 0
            remaining = period_s - (time.monotonic() - started)
            if remaining > 0:
                time.sleep(remaining)

    async def run(self, publish: Callable[[dict[str, object]], Awaitable[None]]) -> None:
        # Give physical motion its own scheduler. Keyboard intents and leader
        # samples enter the same motion-critical tick and serialized follower
        # dispatcher; browser snapshots, JPEG work, and WebSocket fanout never
        # run on this thread or in its executor pool.
        if self._control_thread is not None and self._control_thread.is_alive():
            raise RuntimeError("physical control loop is already running")
        self._control_thread = threading.Thread(
            target=self._control_loop_sync,
            name="so101-motion-control",
            daemon=True,
        )
        self._control_thread.start()

        period_s = 1.0 / self.camera_target_fps
        rate_window_started = time.monotonic()
        rate_window_frames = 0
        while self._running:
            started = time.monotonic()
            try:
                await publish(await asyncio.to_thread(self.snapshot))
            except Exception as exc:
                LOGGER.warning("browser_snapshot_publish_failed error=%r", exc)
            rate_window_frames += 1
            rate_elapsed = time.monotonic() - rate_window_started
            if rate_elapsed >= 5.0:
                self._camera_publish_actual_fps = rate_window_frames / rate_elapsed
                LOGGER.info(
                    "camera_rate camera_fps=%.1f target_camera_fps=%.1f",
                    self._camera_publish_actual_fps,
                    self.camera_target_fps,
                )
                rate_window_started = time.monotonic()
                rate_window_frames = 0
            remaining = period_s - (time.monotonic() - started)
            if remaining > 0.0:
                await asyncio.sleep(remaining)

    def _pause_after_io_timeout(self, exc: TimeoutError) -> None:
        """Drop stale motion work and retry I/O without turning torque off."""

        with self._state_lock:
            if getattr(self, "_boundary_recovery", None) is not None:
                self._boundary_recovery = None
                self._boundary_recovery_requested = False
                self._resume_motion_requested = False
                self._boundary_hold_latched = True
                self._pending_recovery_hold = True
                with self._input_lock:
                    self.router.clear()
            self._active_transition = None
            if self._armed:
                self.executor.invalidate_motion_epoch_and_purge()
                self._lease_epoch = self.executor.acquire_motion("live_teleop")
            if self._latest_observation is not None:
                self.controller.initialize(self._latest_observation.joint_positions)
            detail = str(exc).strip() or "hardware I/O response exceeded its timeout"
            self._last_decision = {
                "accepted": False,
                "reason_code": "IO_TIMEOUT",
                "message": (
                    f"{detail}; motion paused and the next observation will retry. "
                    "Torque remains enabled."
                ),
            }

    def snapshot(self) -> dict[str, object]:
        with self._state_lock:
            observation = self._latest_observation
            target = self.controller.accepted_target
            with self._input_lock:
                input_fresh = self.router.input_is_fresh()
                profile = self.router.active_profile.value
                profile_boosted = self.router.speed_boost_active
                active_keys = list(self.router.held_codes)
            # ObservationEnvelope deliberately freezes this mapping with
            # MappingProxyType. The browser protocol must receive ordinary
            # JSON containers, otherwise the first physical snapshot fails
            # serialization and the setup page never completes its handoff.
            measured = dict(observation.joint_positions)
            pose_alignment = self._pose_alignment_snapshot(measured)
            return {
                "type": "session_snapshot",
                "backend": "physical",
                "armed": self._armed,
                "control_source": getattr(self, "_control_source", ControlSource.KEYBOARD).value,
                "leader_available": (
                    getattr(self, "_leader_reader", None) is not None
                    and self._leader_reader.connected
                ),
                "leader_error": getattr(self, "_leader_error", None),
                "leader_polling": (
                    None
                    if getattr(self, "_leader_reader", None) is None
                    else self._leader_reader.polling_stats()
                ),
                "rate_targets": {
                    "robot_control_fps": getattr(self, "control_rate_hz", 60.0),
                    "camera_fps": getattr(self, "camera_target_fps", 30.0),
                    "leader_poll_hz": getattr(self, "leader_poll_rate_hz", 260.0),
                },
                "camera_publish_actual_fps": getattr(
                    self, "_camera_publish_actual_fps", 0.0
                ),
                "robot_control_actual_fps": getattr(
                    self, "_robot_control_actual_fps", 0.0
                ),
                "leader_pickup_required": getattr(self, "_leader_pickup_required", False),
                "leader_resume_requires_reselect": getattr(
                    self, "_leader_resume_requires_reselect", False
                ),
                "leader_pose": (
                    None
                    if getattr(self, "_leader_pose", None) is None
                    else dict(self._leader_pose)
                ),
                "leader_pose_fresh": getattr(self, "_leader_pose_fresh", False),
                "leader_alignment_errors": dict(
                    getattr(self, "_leader_alignment_errors", {})
                ),
                "leader_pickup_tolerance_deg": getattr(
                    self, "_leader_pickup_tolerance_deg", 15.0
                ),
                "leader_gripper_pickup_tolerance_units": getattr(
                    self, "_leader_gripper_pickup_tolerance_units", 20.0
                ),
                "gripper_clutch_frozen": getattr(self, "_gripper_clutch_frozen", False),
                "gripper_pickup_required": getattr(self, "_gripper_pickup_required", False),
                "protective_hold_joints": list(
                    getattr(self, "_protective_hold_joints", ())
                ),
                "pose_alignment": pose_alignment,
                "control_client_connected": self._control_client_id is not None,
                "input_fresh": input_fresh,
                "profile": profile,
                "profile_boosted": profile_boosted,
                "measured_joints": measured,
                "measured_xyz_m": list(self.planner.forward(measured)[:3, 3].astype(float)),
                "accepted_xyz_m": None if target is None else list(target.position_W_m),
                "orientation_mode": None if target is None else target.orientation_mode.value,
                "elevation_deg": None if target is None else math.degrees(target.elevation_rad),
                "tool_roll_deg": None if target is None else math.degrees(target.tool_roll_rad),
                "wrist_roll_limits_deg": list(
                    getattr(self.planner, "joint_limits_deg", {}).get(
                        "wrist_roll", (-180.0, 180.0)
                    )
                ),
                "jaw_position": None if target is None else target.jaw_position,
                "wrist_roll_reference_deg": self._wrist_roll_reference_deg,
                "wrist_roll_camera_targets_deg": {
                    "minus_90": self._wrist_roll_reference_deg - 90.0,
                    "reference": self._wrist_roll_reference_deg,
                    "plus_90": self._wrist_roll_reference_deg + 90.0,
                },
                "active_keys": active_keys,
                "last_decision": self._last_decision,
                "camera_boundary_loaded": self.camera_boundary is not None,
                "camera_extrinsic_loaded": self.camera_extrinsic is not None,
                "physical_hardware_enabled": True,
                "camera_roles": list(self._display_cameras),
                "camera_errors": dict(observation.camera_errors),
                "motion_hold": {
                    "active": bool(getattr(self, "_camera_hold_latched", False)
                                   or getattr(self, "_boundary_hold_latched", False)),
                    "resume_allowed": bool(self._armed and not self._camera_faults(observation)
                                           and not getattr(self, "_boundary_recovery_needed", False)
                                           and getattr(self, "_boundary_recovery", None) is None),
                },
                "camera_boundary_recovery": {
                    "needed": getattr(self, "_boundary_recovery_needed", False),
                    "active": getattr(self, "_boundary_recovery", None) is not None,
                    "target_wrist_roll_deg": (
                        self._boundary_recovery.target_roll
                        if getattr(self, "_boundary_recovery", None) is not None else None
                    ),
                },
                "camera_catalog": [dict(item) for item in self.camera_catalog],
                "camera_selection": dict(self.camera_selection),
                "camera_resolution_options": [
                    dict(item) for item in self.camera_resolution_options
                ],
                "camera_resolution_selection": dict(
                    self.camera_resolution_selection
                ),
                "camera_assignments": {
                    role: dict(item)
                    for role, item in self.camera_assignments.items()
                },
                "servo_health": self._health,
                "render_error": self._render_error,
                "workflow": self.workflow.snapshot(),
                "dataset_recording": self.recorder is not None,
                "simulation_replay_available": self._simulation is not None,
                "simulation_passed_candidates": sorted(self._simulation_passed_candidates),
                "physical_replay_active": self._replay_active,
                "active_transition": (
                    None if self._active_transition is None else self._active_transition.name
                ),
                "preset_names": sorted(getattr(self, "presets", {})),
                "preset_notes": {
                    name: preset.verification_notes
                    for name, preset in getattr(self, "presets", {}).items()
                },
            }

    def render_jpeg(
        self,
        role: str | None = None,
        *,
        expected_source: str | None = None,
    ) -> bytes:
        import cv2

        with self._state_lock:
            cameras = self._display_cameras
            if not cameras:
                raise RuntimeError("the official follower observation has no camera frames")
            if role is None:
                raise ValueError("a physical camera role is required")
            if role not in cameras:
                raise KeyError(f"camera role {role!r} is not available")
            active_source = self.camera_selection.get(role)
            if expected_source is not None and expected_source != active_source:
                raise KeyError(
                    f"camera role {role!r} is assigned to {active_source!r}, "
                    f"not {expected_source!r}"
                )
            rgb = cameras[role].image
        success, encoded = cv2.imencode(
            ".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 82]
        )
        if not success:
            raise RuntimeError("failed to encode camera frame")
        return bytes(encoded)

    def close(self) -> None:
        self._running = False
        self._software_abort_requested.set()
        control_thread = getattr(self, "_control_thread", None)
        if (
            control_thread is not None
            and control_thread.is_alive()
            and control_thread is not threading.current_thread()
        ):
            control_thread.join(timeout=2.0)
        self.disarm("physical server stopped")
        if self._replay_thread is not None and self._replay_thread.is_alive():
            self._replay_thread.join(timeout=3.0)
        self.executor.close()
        self._executor_finalizer.detach()
        if self._leader_reader is not None:
            self._leader_reader.close()
        if self._leader_finalizer is not None:
            self._leader_finalizer.detach()
        if self.recorder is not None:
            self.recorder.abort("physical server stopped")
        if self._dataset is not None:
            self._dataset.finalize()
        if self._simulation is not None:
            self._simulation.close()
