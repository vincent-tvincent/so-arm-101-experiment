"""Persistent physical interactive runtime backed only by official LeRobot I/O."""

from __future__ import annotations

import asyncio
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
from .hardware_io import HardwareIOExecutor
from .input_router import BrowserInputRouter, InputRouterConfig
from .models import CommandDecision, DiscreteEvent, ReasonCode
from .online_limiter import JawTargetIntegrator, JointChordLimiter
from .semantic_ik import SemanticIKResolver
from .telemetry import DISPLAY_NAMES, ServoHealthClassifier, ServoHealthState, ServoSignals
from .transitions import (
    ActiveTransition,
    bounded_transition_return,
    home_wrist_roll_reference_deg,
    plan_preset_transition,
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

    index: int
    display_name: str
    width: int | None = None
    height: int | None = None
    fps: int | None = None
    fourcc: str | None = None

    def __post_init__(self) -> None:
        if self.index < 0:
            raise ValueError("camera index cannot be negative")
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


def _recovering_opencv_camera_type():
    """Use LeRobot's camera API but reopen AVFoundation after sustained failure."""

    import cv2
    from lerobot.cameras.opencv import OpenCVCamera
    from lerobot.utils.errors import DeviceNotConnectedError

    class RecoveringOpenCVCamera(OpenCVCamera):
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
                    stop_event.wait(0.25)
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
                            "Reopened %s after capture failure; torque unchanged",
                            self,
                        )
                    except Exception as reopen_exc:
                        LOGGER.warning("Could not reopen %s: %s", self, reopen_exc)
                    failures = 0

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
        robot = follower_type(config)
        if "wrist" in cameras:
            robot.cameras["wrist"] = _recovering_opencv_camera_type()(
                cameras["wrist"]
            )
        _install_minimum_single_motor_retries(robot.bus, motor_io_retries)
        return robot

    return factory


def make_official_camera_factory(
    device: CameraDeviceConfig, *, recovering: bool = False
):
    """Build one official LeRobot OpenCV camera lazily for a role-local swap."""

    from lerobot.cameras import Cv2Backends
    from lerobot.cameras.opencv import OpenCVCamera, OpenCVCameraConfig

    config = OpenCVCameraConfig(
        index_or_path=device.index,
        fps=device.fps,
        width=device.width,
        height=device.height,
        fourcc=device.fourcc,
        backend=(Cv2Backends.AVFOUNDATION if sys.platform == "darwin" else Cv2Backends.ANY),
    )
    camera_type = _recovering_opencv_camera_type() if recovering else OpenCVCamera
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
        control_rate_hz: float = 20.0,
        connection_progress: Callable[[str], None] | None = None,
    ) -> None:
        if connection_confirmed is not True:
            raise PermissionError("physical runtime requires browser confirmation")
        if not math.isfinite(float(control_rate_hz)) or control_rate_hz <= 0:
            raise ValueError("control_rate_hz must be positive and finite")
        if isinstance(dataset_fps, bool) or dataset_fps <= 0:
            raise ValueError("dataset_fps must be a positive integer")
        report_progress = connection_progress or (lambda _message: None)
        self.control_rate_hz = float(control_rate_hz)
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
                    self.controller.initialize(self._latest_observation.joint_positions)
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
                self._latest_observation = observation
                self._last_dispatch = None
                self.controller.initialize(observation.joint_positions)
                self.executor.submit_torque_action(True, priority=-10).result(timeout=2.0)
                self._lease_epoch = self.executor.acquire_motion("live_teleop")
                self._armed = True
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
            }:
                raise PermissionError("button transition only supports home or fold")
            if message.get("confirmed") is not True:
                raise PermissionError("button transition requires explicit confirmation")
            if not self._armed:
                raise RuntimeError("enable torque before requesting home or fold")
            with self._input_lock:
                if not self.router.input_is_fresh():
                    raise RuntimeError("focus this dashboard tab and wait for Input fresh")
                self._authorized_transition = (
                    event,
                    time.monotonic_ns() + int(5e9),
                )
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
        device = CameraDeviceConfig(
            index=int(source["index"]),
            display_name=str(source.get("name", source_key)),
            width=None if resolution.get("width") is None else int(resolution["width"]),
            height=None if resolution.get("height") is None else int(resolution["height"]),
            fps=(25 if role == "wrist" and resolution_key == "1920x1080" else 30),
            fourcc=default_camera_fourcc(),
        )
        # Camera selection is not a torque command. Hold the current pose and
        # purge queued motion writes, but never collapse the arm by disabling
        # torque merely because a video source is being changed.
        with self._state_lock:
            if self._armed:
                self.executor.invalidate_motion_epoch_and_purge()
                self._lease_epoch = self.executor.acquire_motion("live_teleop")
            self._active_transition = None
            self._pending_lock_event = None
            if self._latest_observation is not None:
                self.controller.initialize(self._latest_observation.joint_positions)
        with self._input_lock:
            self.router.clear()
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
            self.executor.submit_camera_reconfiguration(
                role,
                make_official_camera_factory(device, recovering=role == "wrist"),
                priority=0,
            ).result(timeout=8.0)
        except Exception as exc:
            with self._state_lock:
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
            "control_rate_hz": self.control_rate_hz,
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
            sample = self.executor.submit_named_telemetry(
                register,
                priority=40,
                deadline_monotonic_ns=now_ns + int(0.15e9),
            ).result(timeout=0.2)
            self._telemetry[register] = dict(sample.values)
            self._telemetry_times[register] = sample.sample_monotonic_ns
            self._telemetry_read_failures = 0
        except Exception:
            self._telemetry_read_failures += 1
        self._last_telemetry_ns = now_ns

    def _tick_sync(self, intent, dt_s: float) -> None:
        with self._state_lock:
            observation = self.executor.submit_observation(
                priority=10,
                deadline_monotonic_ns=(
                    time.monotonic_ns() + int(OBSERVATION_IO_DEADLINE_S * 1e9)
                ),
            ).result(timeout=OBSERVATION_RESULT_TIMEOUT_S)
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
            self._dispatch_deadline_ns = (
                time.monotonic_ns() + int(DISPATCH_IO_DEADLINE_S * 1e9)
            )
            hard_fault = next(
                (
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
                ),
                None,
            )
            if self._replay_active and hard_fault is not None:
                self.executor.invalidate_motion_epoch_and_purge()
                self.executor.submit_torque_action(False, priority=-20)
                self.workflow.status_message = (
                    f"Replay aborted: {hard_fault['display_name']} {hard_fault['state']}"
                )
                return
            if hard_fault is not None:
                self.disarm(f"{hard_fault['display_name']}: {hard_fault['state']}")
                return
            self._handle_workflow_events(intent.discrete_events, observation.joint_positions)
            if not self._armed:
                return
            if self._active_transition is None:
                self._start_transition_if_requested(intent, observation.joint_positions)
                if self._active_transition is not None:
                    return
            if self._active_transition is not None:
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
        self._replay_active = True
        try:
            self.disarm("switching from live teleop to candidate replay")
            self._software_abort_requested.clear()
            self.executor.submit_torque_action(True, priority=-20).result(timeout=2.0)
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
                ),
            )
            self.workflow.status_message = report.message
        except Exception as exc:
            self.workflow.status_message = f"Physical replay rejected: {type(exc).__name__}: {exc}"
        finally:
            self.executor.invalidate_motion_epoch_and_purge()
            try:
                self.executor.submit_torque_action(False, priority=-20).result(timeout=2.0)
            except Exception:
                pass
            self._replay_active = False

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

    async def run(self, publish: Callable[[dict[str, object]], Awaitable[None]]) -> None:
        period_s = 1.0 / self.control_rate_hz
        while self._running:
            started = time.monotonic()
            now_ns = time.monotonic_ns()
            dt_s = max(1e-4, min(0.25, (now_ns - self._last_tick_ns) / 1e9))
            self._last_tick_ns = now_ns
            with self._input_lock:
                intent = self.router.build_intent(now_ns=now_ns)
            try:
                await asyncio.to_thread(self._tick_sync, intent, dt_s)
            except TimeoutError as exc:
                await asyncio.to_thread(self._pause_after_io_timeout, exc)
            except Exception as exc:
                await asyncio.to_thread(self.disarm, f"physical control fault: {type(exc).__name__}: {exc}")
            await publish(await asyncio.to_thread(self.snapshot))
            remaining = period_s - (time.monotonic() - started)
            if remaining > 0:
                await asyncio.sleep(remaining)

    def _pause_after_io_timeout(self, exc: TimeoutError) -> None:
        """Drop stale motion work and retry I/O without turning torque off."""

        with self._state_lock:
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
            return {
                "type": "session_snapshot",
                "backend": "physical",
                "armed": self._armed,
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
        self.disarm("physical server stopped")
        if self._replay_thread is not None and self._replay_thread.is_alive():
            self._replay_thread.join(timeout=3.0)
        self.executor.close()
        self._executor_finalizer.detach()
        if self.recorder is not None:
            self.recorder.abort("physical server stopped")
        if self._dataset is not None:
            self._dataset.finalize()
        if self._simulation is not None:
            self._simulation.close()
