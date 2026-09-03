from __future__ import annotations

import asyncio
import concurrent.futures
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from so101_motion.interactive.artifacts import (
    CameraMotionEnvelope,
    TelemetryProfile,
    TelemetryThreshold,
    load_artifact,
    save_artifact,
)
from so101_motion.interactive.generation import (
    GenerationGrid,
    TrajectoryGenerator,
    generate_c2_pass_through_plan,
)
from so101_motion.interactive.hardware_io import HardwareIOExecutor
from so101_motion.interactive.leader_control import ControlSource
from so101_motion.interactive.models import (
    CommandDecision,
    ControlIntent,
    DiscreteEvent,
    InteractiveTarget,
    JogProfileName,
    OrientationMode,
    ReasonCode,
)
from so101_motion.interactive.observation import ObservationEnvelope, TimestampSource
from so101_motion.interactive.online_limiter import JointChordLimiter
from so101_motion.interactive.physical_bootstrap import PhysicalRuntimeBootstrap
from so101_motion.interactive.physical_runtime import (
    FOLD_SHOULDER_LIFT_DEG,
    PhysicalRuntime,
    _best_effort_opencv_camera_type,
    _session_fold_target,
)
from so101_motion.interactive.physical_server import (
    CAMERA_RESOLUTION_OPTIONS,
    _camera_catalog,
    _default_camera_selection,
    _metadata_only_camera_slots,
    _parser,
    _selected_device_config,
)
from so101_motion.interactive.recording import (
    CriticalPoint,
    KeyframeSession,
    LeRobotEpisodeRecorder,
)
from so101_motion.interactive.telemetry import (
    ServoHealthClassifier,
    ServoHealthState,
    ServoSignals,
)
from so101_motion.models import ALL_JOINT_NAMES, ARM_JOINT_NAMES, MotionLimits


def joint_pose(offset=0.0):
    values = [0.0, -50.0, 65.0, 0.0, 0.0, 10.0]
    return {name: value + offset for name, value in zip(ALL_JOINT_NAMES, values, strict=True)}


def target():
    return InteractiveTarget(
        position_W_m=(0.2, 0.0, 0.15),
        orientation_mode=OrientationMode.POSITION_ONLY,
        orientation_quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
        elevation_rad=0.0,
        tool_roll_rad=0.0,
        free_azimuth_rad=0.0,
        jaw_position=10.0,
    )


def point(index, values):
    pose = {name: values[item] for item, name in enumerate(ALL_JOINT_NAMES)}
    return CriticalPoint(
        id=f"p{index}",
        controller_event_sequence=index,
        dataset_frame_index=index,
        semantic_kind="transit",
        exactness="HARD",
        position_tolerance_m=0.002,
        orientation_tolerance_rad=0.05,
        jaw_tolerance_units=2.0,
        measured_joints=pose,
        commanded_joints=pose,
        measured_tcp_position_m=(0.20 + index * 0.01, 0.0, 0.15),
        accepted_tcp_position_m=(0.20 + index * 0.01, 0.0, 0.15),
        orientation_mode=OrientationMode.POSITION_ONLY,
        camera_sequences={},
        artifact_hashes={"urdf": "abc"},
    )


class ArtifactAndTelemetryTests(unittest.TestCase):
    def test_camera_envelope_round_trip_and_hash(self):
        artifact = CameraMotionEnvelope(
            robot_id="waveshare_follower",
            joint_bounds={name: (-100.0, 100.0) for name in ALL_JOINT_NAMES},
            camera_extrinsic_sha256="e",
            camera_boundary_sha256="b",
            motor_calibration_sha256="m",
            approved=True,
        )
        with tempfile.TemporaryDirectory() as directory:
            path = save_artifact(Path(directory) / "envelope.json", artifact)
            loaded = load_artifact(path, CameraMotionEnvelope)
        self.assertEqual(loaded.artifact_sha256, artifact.artifact_sha256)
        self.assertTrue(loaded.contains(joint_pose()))

    def test_health_classifier_uses_dwell_and_staleness(self):
        profile = TelemetryProfile(
            robot_id="r",
            motor_model="sts3215",
            motor_calibration_sha256="m",
            validated=True,
            overload_status_mask=32,
            thresholds={
                name: TelemetryThreshold(
                    load_warn=10,
                    load_critical=20,
                    warning_dwell_s=0.1,
                    overload_dwell_s=0.1,
                    max_age_s=0.5,
                )
                for name in ALL_JOINT_NAMES
            },
        )
        classifier = ServoHealthClassifier(profile)
        sample = ServoSignals("wrist_flex", 1_000_000_000, 0, 5, velocity=0, load_raw=25)
        first = classifier.classify(sample, now_monotonic_ns=1_000_000_000)
        second = classifier.classify(sample, now_monotonic_ns=1_200_000_000)
        stale = classifier.classify(sample, now_monotonic_ns=2_000_000_000)
        self.assertNotEqual(first.state, ServoHealthState.STALLED)
        self.assertEqual(second.state, ServoHealthState.STALLED)
        self.assertEqual(stale.state, ServoHealthState.STALE)
        self.assertEqual(second.display_name, "Wrist pitch")

        overload_classifier = ServoHealthClassifier(profile)
        overload = ServoSignals(
            "wrist_flex",
            1_000_000_000,
            0,
            0,
            status_raw=32,
        )
        overload_classifier.classify(overload, now_monotonic_ns=1_000_000_000)
        latched_overload = overload_classifier.classify(
            overload, now_monotonic_ns=1_200_000_000
        )
        self.assertEqual(latched_overload.state, ServoHealthState.OVERLOADED)

    def test_unprofiled_sts3215_status_is_actionable_and_normal_is_neutral(self):
        classifier = ServoHealthClassifier(None)
        normal = ServoSignals("wrist_roll", 1_000_000_000, 0, 0, status_raw=0)
        normal_health = classifier.classify(normal, now_monotonic_ns=1_000_000_000)
        self.assertEqual(normal_health.state, ServoHealthState.NORMAL)
        self.assertIn("no active protection fault", normal_health.message)

        overload = ServoSignals("wrist_roll", 1_100_000_000, 0, 0, status_raw=32)
        overload_health = classifier.classify(overload, now_monotonic_ns=1_100_000_000)
        self.assertEqual(overload_health.state, ServoHealthState.OVERLOADED)
        self.assertIn("overload", overload_health.message)

        clearing = ServoSignals("wrist_roll", 1_200_000_000, 0, 0, status_raw=0)
        still_latched = classifier.classify(clearing, now_monotonic_ns=1_200_000_000)
        self.assertEqual(still_latched.state, ServoHealthState.OVERLOADED)
        fresh_clear = ServoSignals("wrist_roll", 2_300_000_000, 0, 0, status_raw=0)
        cleared = classifier.classify(fresh_clear, now_monotonic_ns=2_300_000_000)
        self.assertEqual(cleared.state, ServoHealthState.NORMAL)


class _FakeBus:
    def __init__(self, calls):
        self.calls = calls
        self.torque = False

    def sync_read(self, register):
        self.calls.append((threading.get_ident(), f"read:{register}"))
        return {name: 1 for name in ALL_JOINT_NAMES}

    def enable_torque(self, motors=None, num_retry=0):
        self.calls.append((threading.get_ident(), "torque:on"))
        self.torque = True

    def disable_torque(self, motors=None, num_retry=0):
        self.calls.append((threading.get_ident(), "torque:off"))
        self.torque = False


class _FakeRobot:
    name = "so_follower"
    id = "fake"
    observation_features = {**{f"{name}.pos": float for name in ALL_JOINT_NAMES}, "wrist": (4, 4, 3)}
    action_features = {f"{name}.pos": float for name in ALL_JOINT_NAMES}

    def __init__(self, calls):
        self.calls = calls
        self.bus = _FakeBus(calls)
        self.pose = joint_pose()

    def connect(self, calibrate=False):
        self.calls.append((threading.get_ident(), "connect"))

    def get_observation(self):
        self.calls.append((threading.get_ident(), "observe"))
        return {
            **{f"{name}.pos": value for name, value in self.pose.items()},
            "wrist": np.zeros((4, 4, 3), dtype=np.uint8),
        }

    def send_action(self, action):
        self.calls.append((threading.get_ident(), "dispatch"))
        for feature, value in action.items():
            self.pose[feature.removesuffix(".pos")] = value
        return dict(action)

    def disconnect(self):
        self.calls.append((threading.get_ident(), "disconnect"))


class _PartiallyConnectedRobot(_FakeRobot):
    def __init__(self, calls):
        super().__init__(calls)
        self.bus.is_connected = True
        self.cameras = {}

    def connect(self, calibrate=False):
        self.calls.append((threading.get_ident(), "connect:failed"))
        raise ConnectionError("simulated missing status packet")


class HardwareExecutorTests(unittest.TestCase):
    def test_all_device_calls_are_serialized_and_old_epoch_is_rejected(self):
        calls = []
        executor = HardwareIOExecutor(lambda: _FakeRobot(calls))
        executor.connect(connection_confirmed=True)
        description = executor.describe()
        observation = executor.submit_observation().result(timeout=1)
        epoch = executor.acquire_motion("test")
        returned = executor.submit_sparse_dispatch(
            {"shoulder_pan.pos": 1.0}, owner="test", motion_lease_epoch=epoch
        ).result(timeout=1)
        executor.invalidate_motion_epoch_and_purge()
        rejected = executor.submit_sparse_dispatch(
            {"shoulder_pan.pos": 2.0}, owner="test", motion_lease_epoch=epoch
        )
        with self.assertRaises(RuntimeError):
            rejected.result(timeout=1)
        executor.close()
        worker_ids = {thread_id for thread_id, _ in calls}
        self.assertEqual(len(worker_ids), 1)
        self.assertEqual(description.robot_id, "fake")
        self.assertEqual(returned.effective_return["shoulder_pan.pos"], 1.0)
        self.assertEqual(observation.cameras["wrist"].delivered_frame_sequence, 0)
        self.assertEqual(observation.cameras["wrist"].timestamp_source, TimestampSource.UNKNOWN)

    def test_connect_requires_explicit_confirmation(self):
        executor = HardwareIOExecutor(lambda: _FakeRobot([]))
        with self.assertRaises(PermissionError):
            executor.connect(connection_confirmed=False)
        executor.close()

    def test_motor_only_observation_reuses_camera_cache_without_reading_camera(self):
        calls = []

        class Camera:
            use_rgb = True
            is_connected = True
            thread = object()

            def __init__(self):
                self.read_count = 0

            def read_latest(self):
                self.read_count += 1
                return np.full((4, 4, 3), self.read_count, dtype=np.uint8)

            def disconnect(self):
                self.is_connected = False

        class Robot(_FakeRobot):
            def __init__(self):
                super().__init__(calls)
                self.cameras = {"wrist": Camera()}

        robot = Robot()
        executor = HardwareIOExecutor(lambda: robot)
        executor.connect(connection_confirmed=True)
        first = executor.submit_observation(include_cameras=True).result(timeout=1)
        second = executor.submit_observation(include_cameras=False).result(timeout=1)
        executor.close()

        self.assertEqual(robot.cameras["wrist"].read_count, 1)
        self.assertIs(second.cameras["wrist"], first.cameras["wrist"])
        self.assertEqual(
            [event for _, event in calls].count("read:Present_Position"),
            2,
        )

    def test_camera_failure_does_not_hide_joint_state_and_role_swap_is_local(self):
        calls = []

        class Camera:
            use_rgb = True

            def __init__(self, index, *, fails=False):
                self.index_or_path = index
                self.fails = fails
                self.is_connected = False
                self.thread = None
                self.disconnect_count = 0

            def connect(self):
                self.is_connected = True

            def disconnect(self):
                self.disconnect_count += 1
                self.is_connected = False

            def read_latest(self):
                if self.fails:
                    raise RuntimeError("read thread is not running")
                return np.full((4, 4, 3), self.index_or_path, dtype=np.uint8)

        class Robot(_FakeRobot):
            def __init__(self):
                super().__init__(calls)
                self.cameras = {
                    "global": Camera(2, fails=True),
                    "wrist": Camera(1),
                }

            def connect(self, calibrate=False):
                calls.append((threading.get_ident(), "connect"))
                for camera in self.cameras.values():
                    camera.connect()

        robot = Robot()
        original_wrist = robot.cameras["wrist"]
        executor = HardwareIOExecutor(lambda: robot)
        executor.connect(connection_confirmed=True)

        degraded = executor.submit_observation().result(timeout=1)
        self.assertEqual(set(degraded.joint_positions), set(ALL_JOINT_NAMES))
        self.assertEqual(set(degraded.cameras), {"wrist"})
        self.assertIn("read thread is not running", degraded.camera_errors["global"])

        replacement = Camera(3)
        torque_events_before = [event for _, event in calls if event.startswith("torque:")]
        executor.submit_camera_reconfiguration("global", lambda: replacement).result(timeout=1)
        recovered = executor.submit_observation().result(timeout=1)
        self.assertEqual(set(recovered.cameras), {"global", "wrist"})
        self.assertIs(robot.cameras["wrist"], original_wrist)
        self.assertEqual(original_wrist.disconnect_count, 0)
        self.assertEqual([event for _, event in calls].count("connect"), 1)
        self.assertEqual(
            [event for _, event in calls if event.startswith("torque:")],
            torque_events_before,
        )

        failed_replacement = Camera(4, fails=True)
        with self.assertRaisesRegex(RuntimeError, "read thread is not running"):
            executor.submit_camera_reconfiguration(
                "global", lambda: failed_replacement
            ).result(timeout=1)
        self.assertIs(robot.cameras["global"], replacement)
        executor.close()

    def test_stopped_camera_read_thread_reconnects_without_torque_change(self):
        calls = []

        class FlakyCamera:
            use_rgb = True
            index_or_path = 2
            thread = None

            def __init__(self):
                self.is_connected = False
                self.connect_count = 0

            def connect(self):
                self.connect_count += 1
                self.is_connected = True

            def disconnect(self):
                self.is_connected = False

            def read_latest(self):
                if self.connect_count < 2:
                    raise RuntimeError("read thread is not running")
                return np.zeros((4, 4, 3), dtype=np.uint8)

        class Robot(_FakeRobot):
            def __init__(self):
                super().__init__(calls)
                self.cameras = {"wrist": FlakyCamera()}

            def connect(self, calibrate=False):
                calls.append((threading.get_ident(), "connect"))
                self.cameras["wrist"].connect()

        robot = Robot()
        executor = HardwareIOExecutor(lambda: robot)
        executor.connect(connection_confirmed=True)
        torque_events_before = [event for _, event in calls if event.startswith("torque:")]

        observation = executor.submit_observation().result(timeout=1)

        self.assertIn("wrist", observation.cameras)
        self.assertNotIn("wrist", observation.camera_errors)
        self.assertEqual(robot.cameras["wrist"].connect_count, 2)
        self.assertEqual(
            [event for _, event in calls if event.startswith("torque:")],
            torque_events_before,
        )
        executor.close()

    def test_stale_camera_frame_reconnects_without_torque_change(self):
        calls = []

        class StaleCamera:
            use_rgb = True
            index_or_path = 2
            thread = object()

            def __init__(self):
                self.is_connected = False
                self.connect_count = 0

            def connect(self):
                self.connect_count += 1
                self.is_connected = True

            def disconnect(self):
                self.is_connected = False

            def read_latest(self):
                if self.connect_count < 2:
                    raise TimeoutError(
                        "OpenCVCamera(2) latest frame is too old: "
                        "6767.1 ms (max allowed: 500 ms)"
                    )
                return np.zeros((4, 4, 3), dtype=np.uint8)

        class Robot(_FakeRobot):
            def __init__(self):
                super().__init__(calls)
                self.cameras = {"wrist": StaleCamera()}

            def connect(self, calibrate=False):
                calls.append((threading.get_ident(), "connect"))
                self.cameras["wrist"].connect()

        robot = Robot()
        executor = HardwareIOExecutor(lambda: robot)
        executor.connect(connection_confirmed=True)
        torque_events_before = [
            event for _, event in calls if event.startswith("torque:")
        ]

        observation = executor.submit_observation().result(timeout=1)

        self.assertIn("wrist", observation.cameras)
        self.assertNotIn("wrist", observation.camera_errors)
        self.assertEqual(robot.cameras["wrist"].connect_count, 2)
        self.assertEqual(
            [event for _, event in calls if event.startswith("torque:")],
            torque_events_before,
        )
        executor.close()

    def test_active_motion_defers_camera_reconnect_without_blocking_joints(self):
        calls = []

        class StalledCamera:
            use_rgb = True
            index_or_path = 2
            thread = object()

            def __init__(self):
                self.is_connected = False
                self.connect_count = 0

            def connect(self):
                self.connect_count += 1
                self.is_connected = True

            def disconnect(self):
                self.is_connected = False

            def read_latest(self):
                raise TimeoutError(
                    "OpenCVCamera(2) latest frame is too old: "
                    "6767.1 ms (max allowed: 500 ms)"
                )

        class Robot(_FakeRobot):
            def __init__(self):
                super().__init__(calls)
                self.cameras = {"wrist": StalledCamera()}

            def connect(self, calibrate=False):
                calls.append((threading.get_ident(), "connect"))
                self.cameras["wrist"].connect()

        robot = Robot()
        executor = HardwareIOExecutor(lambda: robot)
        executor.connect(connection_confirmed=True)
        executor.acquire_motion("live_teleop")
        started = time.monotonic()

        observation = executor.submit_observation().result(timeout=1)

        self.assertLess(time.monotonic() - started, 0.5)
        self.assertEqual(set(observation.joint_positions), set(ALL_JOINT_NAMES))
        self.assertNotIn("wrist", observation.cameras)
        self.assertIn("automatic reconnect deferred", observation.camera_errors["wrist"])
        self.assertEqual(robot.cameras["wrist"].connect_count, 1)
        executor.close()

    def test_failed_connect_disables_torque_and_closes_partial_bus(self):
        calls = []
        robot = _PartiallyConnectedRobot(calls)
        robot.bus.disconnect = lambda disable_torque=False: calls.append(
            (threading.get_ident(), f"bus:disconnect:{disable_torque}")
        )
        executor = HardwareIOExecutor(lambda: robot)
        with self.assertRaisesRegex(ConnectionError, "missing status packet"):
            executor.connect(connection_confirmed=True)
        executor.close()
        events = [event for _, event in calls]
        self.assertIn("torque:off", events)
        self.assertIn("bus:disconnect:False", events)


class PhysicalSnapshotTests(unittest.TestCase):
    def test_remote_leader_loss_purges_and_holds_without_torque_change(self):
        calls = []
        measured = joint_pose()
        runtime = object.__new__(PhysicalRuntime)
        runtime._leader_reader = SimpleNamespace(
            read_pose=lambda: (_ for _ in ()).throw(RuntimeError("remote stale")),
            generation=1,
            is_remote=True,
        )
        runtime._leader_error = None
        runtime._leader_pickup_required = False
        runtime._gripper_pickup_required = False
        runtime._gripper_clutch_frozen = False
        runtime._leader_source_fault_latched = False
        runtime._armed = True
        runtime.executor = SimpleNamespace(
            invalidate_motion_epoch_and_purge=lambda: calls.append("purge"),
            acquire_motion=lambda owner: calls.append(("acquire", owner)) or 44,
        )
        runtime.controller = SimpleNamespace(
            initialize=lambda pose: calls.append(("initialize", dict(pose)))
        )
        runtime._leader_joint_limiter = SimpleNamespace(
            reset=lambda: calls.append("reset")
        )
        runtime._dispatch_deadline_ns = 0
        runtime._dispatch = lambda action: calls.append(("dispatch", dict(action))) or dict(action)
        runtime._last_decision = None

        runtime._leader_tick(
            SimpleNamespace(joint_positions=measured), 0.01, SimpleNamespace()
        )
        runtime._leader_tick(
            SimpleNamespace(joint_positions=measured), 0.01, SimpleNamespace()
        )

        self.assertEqual(calls.count("purge"), 1)
        dispatched = next(
            item[1]
            for item in calls
            if isinstance(item, tuple) and item[0] == "dispatch"
        )
        self.assertEqual(
            dispatched,
            {f"{name}.pos": measured[name] for name in ALL_JOINT_NAMES},
        )
        self.assertNotIn("torque_off", calls)
        self.assertTrue(runtime._leader_pickup_required)
        self.assertTrue(runtime._gripper_pickup_required)
        self.assertTrue(runtime._leader_resume_requires_reselect)

    def test_new_remote_epoch_holds_one_tick_and_requires_pickup(self):
        measured = joint_pose()
        leader = joint_pose(5.0)
        calls = []
        runtime = object.__new__(PhysicalRuntime)
        runtime._leader_reader = SimpleNamespace(
            read_pose=lambda: dict(leader), generation=2, is_remote=True
        )
        runtime._leader_source_generation = 1
        runtime._leader_source_fault_latched = True
        runtime._leader_error = "old disconnect"
        runtime._leader_pickup_required = False
        runtime._gripper_pickup_required = False
        runtime._gripper_clutch_frozen = False
        runtime._leader_pickup_tolerance_deg = 15.0
        runtime._leader_gripper_pickup_tolerance_units = 20.0
        runtime._armed = True
        runtime.executor = SimpleNamespace(
            invalidate_motion_epoch_and_purge=lambda: calls.append("purge"),
            acquire_motion=lambda owner: calls.append(("acquire", owner)) or 45,
        )
        runtime._leader_joint_limiter = SimpleNamespace(
            reset=lambda: calls.append("reset")
        )
        runtime.controller = SimpleNamespace(
            initialize=lambda pose: calls.append(("initialize", dict(pose)))
        )
        runtime._dispatch = lambda action: calls.append(("dispatch", dict(action))) or action
        runtime._last_decision = None

        runtime._leader_tick(
            SimpleNamespace(joint_positions=measured), 0.01, SimpleNamespace()
        )

        self.assertEqual(calls.count("purge"), 1)
        self.assertEqual(runtime._lease_epoch, 45)
        self.assertIn(("initialize", measured), calls)
        self.assertIn("reset", calls)
        dispatched = next(
            item[1]
            for item in calls
            if isinstance(item, tuple) and item[0] == "dispatch"
        )
        self.assertEqual(
            dispatched,
            {f"{name}.pos": measured[name] for name in ALL_JOINT_NAMES},
        )
        self.assertNotEqual(
            dispatched,
            {f"{name}.pos": leader[name] for name in ALL_JOINT_NAMES},
        )
        self.assertNotIn("torque_off", calls)
        self.assertTrue(runtime._leader_pickup_required)
        self.assertTrue(runtime._gripper_pickup_required)
        self.assertTrue(runtime._leader_resume_requires_reselect)
        self.assertEqual(
            runtime._last_decision["reason_code"],
            ReasonCode.LEADER_PICKUP_REQUIRED.value,
        )

    def test_failed_remote_hold_retries_then_disarms_without_false_latch(self):
        measured = joint_pose()
        calls = []

        def resolved(value):
            future = concurrent.futures.Future()
            future.set_result(value)
            return future

        runtime = object.__new__(PhysicalRuntime)
        runtime._state_lock = threading.RLock()
        runtime._input_lock = threading.Lock()
        runtime.router = SimpleNamespace(clear=lambda: calls.append("router_clear"))
        runtime._leader_reader = SimpleNamespace(
            read_pose=lambda: (_ for _ in ()).throw(RuntimeError("remote stale")),
            generation=1,
            is_remote=True,
        )
        runtime._leader_error = None
        runtime._leader_source_fault_latched = False
        runtime._leader_pickup_required = False
        runtime._gripper_pickup_required = False
        runtime._gripper_clutch_frozen = False
        runtime._pending_leader_pose_transition = None
        runtime._active_transition = None
        runtime._pending_lock_event = None
        runtime._armed = True
        runtime._lease_epoch = 1
        runtime.executor = SimpleNamespace(
            invalidate_motion_epoch_and_purge=lambda: calls.append("purge"),
            acquire_motion=lambda owner: calls.append(("acquire", owner)) or 52,
            submit_torque_action=lambda enabled, priority=-10: (
                calls.append(("torque", enabled)) or resolved(None)
            ),
        )
        runtime.controller = SimpleNamespace(initialize=lambda pose: None)
        runtime._leader_joint_limiter = SimpleNamespace(reset=lambda: None)
        runtime._leader_gripper_limiter = SimpleNamespace(reset=lambda: None)
        runtime._dispatch = lambda _action: (_ for _ in ()).throw(
            TimeoutError("hold write failed")
        )

        runtime._leader_tick(
            SimpleNamespace(joint_positions=measured), 0.01, SimpleNamespace()
        )

        self.assertFalse(runtime._armed)
        self.assertFalse(runtime._leader_source_fault_latched)
        self.assertEqual(calls.count(("acquire", "live_teleop")), 2)
        self.assertIn(("torque", False), calls)
        self.assertEqual(runtime._last_decision["reason_code"], "SOFTWARE_ABORT")
        self.assertIn("hold could not be established", runtime._last_decision["message"])

    def test_remote_gripper_jump_is_speed_and_acceleration_limited(self):
        measured = {**joint_pose(), "gripper": 0.0}
        leader = {**measured, "gripper": 100.0}
        dispatched = []
        runtime = object.__new__(PhysicalRuntime)
        runtime._leader_reader = SimpleNamespace(
            read_pose=lambda: leader, generation=1, is_remote=True
        )
        runtime._leader_source_generation = 1
        runtime._leader_source_fault_latched = False
        runtime._leader_resume_requires_reselect = False
        runtime._leader_pose_fresh = True
        runtime._leader_error = None
        runtime._leader_pickup_required = False
        runtime._gripper_pickup_required = False
        runtime._gripper_clutch_frozen = False
        runtime._leader_pickup_tolerance_deg = 15.0
        runtime._leader_gripper_pickup_tolerance_units = 20.0
        runtime._leader_joint_limiter = SimpleNamespace(
            propose=lambda current, target, dt_s: SimpleNamespace(
                feasible=True, message="ok", joint_positions=dict(target)
            ),
            commit=lambda proposal: None,
        )
        runtime._leader_gripper_limiter = JointChordLimiter(
            ("gripper",), max_speed=120.0, max_acceleration=240.0
        )
        runtime.planner = SimpleNamespace(
            joint_limits_deg={name: (-180.0, 180.0) for name in ARM_JOINT_NAMES}
        )
        runtime.camera_boundary = None
        runtime._dispatch = lambda action: dispatched.append(dict(action)) or dict(action)
        runtime.controller = SimpleNamespace(
            initialize=lambda pose: None, accepted_target=target()
        )
        runtime._record_tick = lambda intent, decision, observation: None
        runtime._controller_event_sequence = 0

        runtime._leader_tick(
            SimpleNamespace(joint_positions=measured), 0.1, SimpleNamespace()
        )

        self.assertGreater(dispatched[-1]["gripper.pos"], 0.0)
        self.assertLessEqual(dispatched[-1]["gripper.pos"], 2.4 + 1e-9)

    def test_remote_fault_mid_leader_transition_cancels_and_holds(self):
        measured = joint_pose()
        calls = []
        runtime = object.__new__(PhysicalRuntime)
        runtime._active_transition = SimpleNamespace(name="leader-pose")
        runtime._pending_leader_pose_transition = joint_pose(10.0)
        runtime._leader_reader = SimpleNamespace(
            read_pose=lambda: (_ for _ in ()).throw(RuntimeError("remote stale")),
            generation=1,
            is_remote=True,
        )
        runtime._control_source = ControlSource.LEADER
        runtime._leader_pose = joint_pose(10.0)
        runtime._leader_pose_fresh = True
        runtime._leader_resume_requires_reselect = False
        runtime._leader_source_generation = 1
        runtime._leader_source_fault_latched = False
        runtime._leader_pickup_required = False
        runtime._gripper_pickup_required = False
        runtime._gripper_clutch_frozen = False
        runtime._armed = True
        runtime.executor = SimpleNamespace(
            invalidate_motion_epoch_and_purge=lambda: calls.append("purge"),
            acquire_motion=lambda owner: calls.append(("acquire", owner)) or 53,
        )
        runtime.controller = SimpleNamespace(initialize=lambda pose: None)
        runtime._leader_joint_limiter = SimpleNamespace(reset=lambda: None)
        runtime._leader_gripper_limiter = SimpleNamespace(reset=lambda: None)
        runtime._dispatch = lambda action: calls.append(("dispatch", dict(action))) or action

        fresh = runtime._remote_leader_transition_is_fresh(
            SimpleNamespace(joint_positions=measured)
        )

        self.assertFalse(fresh)
        self.assertIsNone(runtime._active_transition)
        self.assertIsNone(runtime._pending_leader_pose_transition)
        self.assertEqual(calls.count("purge"), 1)
        dispatched = next(item[1] for item in calls if isinstance(item, tuple) and item[0] == "dispatch")
        self.assertEqual(
            dispatched,
            {f"{name}.pos": measured[name] for name in ALL_JOINT_NAMES},
        )
        self.assertNotIn("torque_off", calls)

    def test_arm_pickup_does_not_wait_for_gripper_pickup(self):
        measured = joint_pose()
        leader = {**measured, "gripper": measured["gripper"] + 40.0}
        dispatched = []
        runtime = object.__new__(PhysicalRuntime)
        runtime._leader_reader = SimpleNamespace(read_pose=lambda: leader)
        runtime._leader_error = None
        runtime._leader_pickup_required = True
        runtime._gripper_pickup_required = True
        runtime._gripper_clutch_frozen = False
        runtime._leader_pickup_tolerance_deg = 15.0
        runtime._leader_gripper_pickup_tolerance_units = 20.0
        runtime._leader_joint_limiter = SimpleNamespace(
            reset=lambda: None,
            propose=lambda current, target, dt_s: SimpleNamespace(
                feasible=True,
                message="ok",
                joint_positions=dict(target),
            ),
            commit=lambda proposal: None,
        )
        runtime.planner = SimpleNamespace(
            joint_limits_deg={name: (-180.0, 180.0) for name in ARM_JOINT_NAMES}
        )
        runtime.camera_boundary = None
        runtime._dispatch = lambda action: dispatched.append(dict(action)) or dict(action)
        runtime.controller = SimpleNamespace(
            initialize=lambda pose: None,
            accepted_target=target(),
        )
        runtime._record_tick = lambda intent, decision, observation: None
        runtime._controller_event_sequence = 0
        runtime._last_decision = None

        runtime._leader_tick(
            SimpleNamespace(joint_positions=measured),
            0.05,
            SimpleNamespace(),
        )

        self.assertFalse(runtime._leader_pickup_required)
        self.assertTrue(runtime._gripper_pickup_required)
        self.assertEqual(set(dispatched[-1]), {f"{name}.pos" for name in ARM_JOINT_NAMES})
        self.assertNotIn("gripper.pos", dispatched[-1])

    def test_control_source_and_gripper_clutch_switch_without_motion(self):
        calls = []
        runtime = object.__new__(PhysicalRuntime)
        runtime._active_transition = object()
        runtime._pending_lock_event = object()
        runtime._control_source = ControlSource.KEYBOARD
        runtime._leader_reader = SimpleNamespace(connected=True)
        runtime._leader_error = None
        runtime._leader_pickup_required = False
        runtime._gripper_clutch_frozen = False
        runtime._gripper_pickup_required = False
        runtime.controller = SimpleNamespace(
            initialize=lambda measured: calls.append(("initialize", dict(measured))),
            accepted_target=target(),
        )
        runtime._leader_joint_limiter = SimpleNamespace(
            reset=lambda: calls.append(("reset",))
        )
        runtime._last_decision = None
        runtime._armed = True
        runtime.executor = SimpleNamespace(
            invalidate_motion_epoch_and_purge=lambda: calls.append(("purge",)),
            acquire_motion=lambda owner: 60,
        )
        runtime._dispatch = lambda action: calls.append(("hold", dict(action))) or dict(action)
        measured = joint_pose()

        runtime._toggle_control_source(measured)
        self.assertEqual(runtime._control_source, ControlSource.LEADER)
        self.assertTrue(runtime._leader_pickup_required)
        self.assertIn(("hold", {f"{name}.pos": measured[name] for name in ALL_JOINT_NAMES}), calls)

        runtime._toggle_gripper_clutch(measured)
        self.assertTrue(runtime._gripper_clutch_frozen)
        self.assertFalse(runtime._gripper_pickup_required)

        runtime._toggle_gripper_clutch(measured)
        self.assertFalse(runtime._gripper_clutch_frozen)
        self.assertTrue(runtime._gripper_pickup_required)

        runtime._toggle_control_source(measured)
        self.assertEqual(runtime._control_source, ControlSource.KEYBOARD)
        self.assertFalse(runtime._leader_pickup_required)

    def test_source_handoff_hold_failure_escalates_to_disarm(self):
        runtime = object.__new__(PhysicalRuntime)
        runtime._active_transition = None
        runtime._pending_lock_event = None
        runtime._control_source = ControlSource.LEADER
        runtime._leader_reader = SimpleNamespace(connected=True)
        runtime._leader_error = None
        runtime._leader_pickup_required = False
        runtime._gripper_pickup_required = False
        runtime._gripper_clutch_frozen = False
        runtime._armed = True
        runtime.executor = SimpleNamespace(
            invalidate_motion_epoch_and_purge=lambda: None,
            acquire_motion=lambda owner: 61,
        )
        runtime.controller = SimpleNamespace(initialize=lambda measured: None)
        runtime._leader_joint_limiter = SimpleNamespace(reset=lambda: None)
        runtime._dispatch = lambda action: (_ for _ in ()).throw(TimeoutError("no hold"))
        disarmed = []
        runtime.disarm = lambda reason: disarmed.append(reason) or setattr(runtime, "_armed", False)

        with self.assertRaisesRegex(RuntimeError, "hold could not"):
            runtime._toggle_control_source(joint_pose())

        self.assertFalse(runtime._armed)
        self.assertEqual(len(disarmed), 1)

    def test_failed_stall_hold_disarms_without_protective_hold_claim(self):
        runtime = object.__new__(PhysicalRuntime)
        runtime._protective_hold_joints = ()
        runtime._control_source = ControlSource.KEYBOARD
        runtime._armed = True
        runtime.executor = SimpleNamespace(
            invalidate_motion_epoch_and_purge=lambda: None,
            acquire_motion=lambda owner: 62,
        )
        runtime.controller = SimpleNamespace(initialize=lambda measured: None)
        runtime._leader_joint_limiter = SimpleNamespace(reset=lambda: None)
        runtime._dispatch = lambda action: (_ for _ in ()).throw(TimeoutError("no hold"))
        runtime.disarm = lambda reason: (
            setattr(runtime, "_armed", False),
            setattr(runtime, "_last_decision", {"reason_code": "SOFTWARE_ABORT", "message": reason}),
        )

        runtime._enter_protective_hold(
            SimpleNamespace(joint_positions=joint_pose()),
            [{"display_name": "Elbow", "state": "STALLED"}],
        )

        self.assertFalse(runtime._armed)
        self.assertEqual(runtime._protective_hold_joints, ())
        self.assertEqual(runtime._last_decision["reason_code"], "SOFTWARE_ABORT")

    def test_camera_reconfigure_does_not_mask_immediate_servo_fault(self):
        runtime = object.__new__(PhysicalRuntime)
        runtime._armed = True
        runtime._camera_reconfigure_active = True
        runtime._health = {
            "elbow_flex": {"display_name": "Elbow", "state": "OFFLINE"}
        }
        calls = []
        runtime.disarm = lambda reason: calls.append(reason) or setattr(runtime, "_armed", False)

        self.assertTrue(runtime._disarm_for_immediate_health_fault())
        self.assertFalse(runtime._armed)
        self.assertIn("Elbow: OFFLINE", calls[0])

    def test_toggle_buttons_queue_the_same_p_and_o_events(self):
        queued = []
        runtime = object.__new__(PhysicalRuntime)
        runtime._control_client_id = "browser"
        runtime._armed = True
        runtime._input_lock = threading.Lock()
        runtime.router = SimpleNamespace(
            input_is_fresh=lambda: True,
            queue_event=lambda event: queued.append(event),
        )

        runtime.handle_control_message("browser", {"type": "toggle_control_source"})
        runtime.handle_control_message("browser", {"type": "toggle_gripper_clutch"})

        self.assertEqual(
            queued,
            [
                DiscreteEvent.TOGGLE_CONTROL_SOURCE,
                DiscreteEvent.TOGGLE_GRIPPER_CLUTCH,
            ],
        )

    def test_move_to_leader_button_latches_one_sample(self):
        queued = []
        runtime = object.__new__(PhysicalRuntime)
        runtime._control_client_id = "browser"
        runtime._armed = True
        runtime._control_source = ControlSource.LEADER
        runtime._leader_pose = joint_pose(3.0)
        runtime._leader_pose_fresh = True
        runtime._leader_resume_requires_reselect = False
        runtime._leader_reader = SimpleNamespace(
            read_pose=lambda: dict(runtime._leader_pose)
        )
        runtime._leader_source_generation = 0
        runtime._state_lock = threading.RLock()
        runtime._latest_observation = SimpleNamespace(joint_positions=joint_pose())
        runtime._input_lock = threading.Lock()
        runtime.router = SimpleNamespace(
            input_is_fresh=lambda: True,
            queue_event=lambda event: queued.append(event),
        )

        runtime.handle_control_message(
            "browser",
            {
                "type": "request_transition",
                "event": "request_leader_pose",
                "confirmed": True,
            },
        )
        runtime._leader_pose["shoulder_pan"] = 99.0

        self.assertEqual(queued, [DiscreteEvent.REQUEST_LEADER_POSE])
        self.assertNotEqual(
            runtime._pending_leader_pose_transition["shoulder_pan"],
            runtime._leader_pose["shoulder_pan"],
        )

    def test_stale_cached_leader_pose_cannot_start_move_to_leader(self):
        measured = joint_pose()
        stale = joint_pose(20.0)
        calls = []
        queued = []
        runtime = object.__new__(PhysicalRuntime)
        runtime._control_client_id = "browser"
        runtime._armed = True
        runtime._control_source = ControlSource.LEADER
        runtime._leader_pose = stale
        runtime._leader_pose_fresh = True
        runtime._leader_resume_requires_reselect = False
        runtime._leader_reader = SimpleNamespace(
            read_pose=lambda: (_ for _ in ()).throw(RuntimeError("remote stale")),
            generation=1,
            is_remote=True,
        )
        runtime._leader_source_generation = 1
        runtime._leader_source_fault_latched = False
        runtime._leader_pickup_required = False
        runtime._gripper_pickup_required = False
        runtime._gripper_clutch_frozen = False
        runtime._state_lock = threading.RLock()
        runtime._input_lock = threading.Lock()
        runtime._latest_observation = SimpleNamespace(joint_positions=measured)
        runtime.router = SimpleNamespace(
            input_is_fresh=lambda: True,
            queue_event=lambda event: queued.append(event),
        )
        runtime.executor = SimpleNamespace(
            invalidate_motion_epoch_and_purge=lambda: calls.append("purge"),
            acquire_motion=lambda owner: calls.append(("acquire", owner)) or 51,
        )
        runtime.controller = SimpleNamespace(
            initialize=lambda pose: calls.append(("initialize", dict(pose)))
        )
        runtime._leader_joint_limiter = SimpleNamespace(
            reset=lambda: calls.append("reset")
        )
        runtime._dispatch = lambda action: calls.append(("dispatch", dict(action))) or action
        runtime._pending_leader_pose_transition = None

        with self.assertRaisesRegex(RuntimeError, "not fresh"):
            runtime.handle_control_message(
                "browser",
                {
                    "type": "request_transition",
                    "event": "request_leader_pose",
                    "confirmed": True,
                },
            )

        self.assertEqual(queued, [])
        self.assertIsNone(runtime._leader_pose)
        self.assertIsNone(runtime._pending_leader_pose_transition)
        dispatched = next(
            item[1]
            for item in calls
            if isinstance(item, tuple) and item[0] == "dispatch"
        )
        self.assertEqual(
            dispatched,
            {f"{name}.pos": measured[name] for name in ALL_JOINT_NAMES},
        )
        self.assertNotEqual(
            dispatched,
            {f"{name}.pos": stale[name] for name in ALL_JOINT_NAMES},
        )
        self.assertNotIn("torque_off", calls)

    def test_stall_hold_retargets_measured_pose_without_torque_off(self):
        calls = []
        runtime = object.__new__(PhysicalRuntime)
        runtime.executor = SimpleNamespace(
            invalidate_motion_epoch_and_purge=lambda: calls.append("purge"),
            acquire_motion=lambda owner: calls.append(owner) or 12,
        )
        runtime.controller = SimpleNamespace(
            initialize=lambda measured: calls.append(("initialize", dict(measured)))
        )
        runtime._leader_joint_limiter = SimpleNamespace(
            reset=lambda: calls.append("reset")
        )
        runtime._dispatch = lambda action: calls.append(("dispatch", dict(action))) or dict(action)
        runtime._protective_hold_joints = ()
        runtime._armed = True
        runtime._control_source = ControlSource.LEADER
        runtime._leader_pickup_required = False
        runtime._gripper_clutch_frozen = False
        runtime._gripper_pickup_required = False
        runtime._last_decision = None
        measured = joint_pose()
        observation = SimpleNamespace(joint_positions=measured)

        runtime._enter_protective_hold(
            observation,
            [{"display_name": "Elbow", "state": "STALLED"}],
        )

        self.assertEqual(runtime._lease_epoch, 12)
        self.assertTrue(runtime._leader_pickup_required)
        dispatched = next(
            item[1]
            for item in calls
            if isinstance(item, tuple) and item[0] == "dispatch"
        )
        self.assertEqual(
            dispatched,
            {f"{name}.pos": measured[name] for name in ALL_JOINT_NAMES},
        )
        self.assertNotIn("torque_off", calls)
        self.assertEqual(
            runtime._last_decision["reason_code"], ReasonCode.PROTECTIVE_HOLD.value
        )

    def test_transient_io_timeout_pauses_motion_without_disabling_torque(self):
        calls = []
        runtime = object.__new__(PhysicalRuntime)
        runtime._state_lock = threading.RLock()
        runtime._armed = True
        runtime._lease_epoch = 7
        runtime._active_transition = object()
        runtime._latest_observation = SimpleNamespace(joint_positions=joint_pose())
        runtime.executor = SimpleNamespace(
            invalidate_motion_epoch_and_purge=lambda: calls.append("purge"),
            acquire_motion=lambda owner: calls.append(owner) or 8,
        )
        runtime.controller = SimpleNamespace(
            initialize=lambda measured: calls.append(dict(measured))
        )
        runtime._last_decision = None

        runtime._pause_after_io_timeout(TimeoutError())

        self.assertTrue(runtime._armed)
        self.assertIsNone(runtime._active_transition)
        self.assertEqual(runtime._lease_epoch, 8)
        self.assertEqual(calls[:2], ["purge", "live_teleop"])
        self.assertEqual(calls[2], joint_pose())
        self.assertEqual(runtime._last_decision["reason_code"], "IO_TIMEOUT")
        self.assertIn("Torque remains enabled", runtime._last_decision["message"])

    def test_session_fold_is_fixed_operator_captured_pose(self):
        startup = {
            "shoulder_pan": 11.0,
            "shoulder_lift": -50.0,
            "elbow_flex": 72.0,
            "wrist_flex": 18.0,
            "wrist_roll": -37.0,
        }

        target = _session_fold_target(startup)

        self.assertEqual(target["shoulder_lift"], FOLD_SHOULDER_LIFT_DEG)
        self.assertAlmostEqual(target["shoulder_pan"], -0.7032967032967034)
        self.assertAlmostEqual(target["elbow_flex"], 95.25274725274726)
        self.assertAlmostEqual(target["wrist_flex"], 74.85714285714286)
        self.assertAlmostEqual(target["wrist_roll"], -0.9230769230769231)
        self.assertEqual(startup["shoulder_lift"], -50.0)

    def test_browser_disconnect_stops_input_without_disabling_torque(self):
        initialized = []
        runtime = object.__new__(PhysicalRuntime)
        runtime._state_lock = threading.RLock()
        runtime._input_lock = threading.Lock()
        runtime._control_client_id = "browser"
        runtime._armed = True
        runtime._active_transition = object()
        runtime._latest_observation = SimpleNamespace(joint_positions=joint_pose())
        runtime.router = SimpleNamespace(reset_client=lambda: initialized.append("reset"))
        runtime.controller = SimpleNamespace(
            initialize=lambda measured: initialized.append(dict(measured))
        )
        runtime._last_decision = None

        runtime.release_client("browser")

        self.assertTrue(runtime._armed)
        self.assertIsNone(runtime._active_transition)
        self.assertIsNone(runtime._control_client_id)
        self.assertEqual(initialized[0], "reset")
        self.assertEqual(initialized[1], joint_pose())
        self.assertEqual(runtime._last_decision["reason_code"], "INPUT_INACTIVE")
        self.assertIn("torque remains enabled", runtime._last_decision["message"])

    def test_wrist_view_shortcuts_use_one_click_and_removed_locks_are_rejected(self):
        runtime = object.__new__(PhysicalRuntime)
        runtime._control_client_id = "browser"
        runtime._armed = True
        runtime._input_lock = threading.Lock()
        runtime.router = SimpleNamespace(input_is_fresh=lambda: True)
        runtime._authorized_transition = None

        for event in (
            DiscreteEvent.WRIST_ROLL_REFERENCE_MINUS_90,
            DiscreteEvent.WRIST_ROLL_REFERENCE,
            DiscreteEvent.WRIST_ROLL_REFERENCE_PLUS_90,
        ):
            runtime.handle_control_message(
                "browser",
                {
                    "type": "authorize_transition",
                    "event": event.value,
                    "confirmed": True,
                },
            )
            self.assertEqual(runtime._authorized_transition[0], event)
            self.assertEqual(len(runtime._authorized_transition), 2)

        for removed_event in (
            DiscreteEvent.ALIGN_STRAIGHT_DOWN,
            DiscreteEvent.TOGGLE_DOWN_LOCK,
            DiscreteEvent.ALIGN_CAMERA_PLANE,
            DiscreteEvent.TOGGLE_CAMERA_LOCK,
        ):
            with self.assertRaises(PermissionError):
                runtime.handle_control_message(
                    "browser",
                    {
                        "type": "authorize_transition",
                        "event": removed_event.value,
                        "confirmed": True,
                    },
                )

        runtime._authorized_transition = None
        with self.assertRaises(PermissionError):
            runtime.handle_control_message(
                "browser",
                {
                    "type": "authorize_transition",
                    "event": "wrist_roll_reference_plus_90",
                    "confirmed": False,
                },
            )
        self.assertIsNone(runtime._authorized_transition)

    def test_physical_snapshot_uses_json_serializable_joint_mapping(self):
        runtime = object.__new__(PhysicalRuntime)
        runtime._state_lock = threading.RLock()
        runtime._input_lock = threading.Lock()
        runtime._latest_observation = ObservationEnvelope(
            sequence=0,
            read_started_monotonic_ns=1,
            read_complete_monotonic_ns=2,
            joint_positions=joint_pose(),
            raw_observation={},
            cameras={},
            backend="physical",
            camera_errors={"global": "RuntimeError: stopped"},
        )
        runtime._display_cameras = {}
        runtime.controller = SimpleNamespace(accepted_target=None)
        runtime.router = SimpleNamespace(
            input_is_fresh=lambda: True,
            active_profile=SimpleNamespace(value="normal"),
            speed_boost_active=False,
            held_codes=(),
        )
        runtime.planner = SimpleNamespace(forward=lambda _pose: np.eye(4))
        runtime.workflow = SimpleNamespace(snapshot=lambda: {})
        runtime._armed = False
        runtime._control_client_id = "browser"
        runtime._last_decision = None
        runtime.camera_boundary = None
        runtime.camera_extrinsic = None
        runtime.camera_catalog = ()
        runtime.camera_selection = {}
        runtime.camera_resolution_options = ()
        runtime.camera_resolution_selection = {}
        runtime.camera_assignments = {}
        runtime._health = {}
        runtime._render_error = None
        runtime.recorder = None
        runtime._simulation = None
        runtime._simulation_passed_candidates = set()
        runtime._replay_active = False
        runtime._active_transition = None
        runtime._wrist_roll_reference_deg = 17.0

        snapshot = runtime.snapshot()

        self.assertIs(type(snapshot["measured_joints"]), dict)
        self.assertEqual(snapshot["camera_errors"]["global"], "RuntimeError: stopped")
        self.assertEqual(snapshot["wrist_roll_reference_deg"], 17.0)
        json.dumps(snapshot, allow_nan=False)

    def test_role_local_camera_change_holds_motion_without_disabling_torque(self):
        hold_dispatches = []
        order = []
        def resolved(value):
            future = concurrent.futures.Future()
            future.set_result(value)
            return future

        observation = ObservationEnvelope(
            sequence=2,
            read_started_monotonic_ns=10,
            read_complete_monotonic_ns=20,
            joint_positions=joint_pose(),
            raw_observation={},
            cameras={"global": SimpleNamespace(image=np.zeros((2, 2, 3)))},
            backend="physical",
        )

        class Executor:
            def __init__(self):
                self.invalidations = 0

            def invalidate_motion_epoch_and_purge(self):
                self.invalidations += 1
                order.append("purge")

            def acquire_motion(self, owner):
                self.owner = owner
                return 9

            def submit_camera_reconfiguration(self, role, factory, priority=0):
                self.role = role
                self.factory = factory
                return resolved(None)

            def submit_observation(self, priority=0):
                return resolved(observation)

        runtime = object.__new__(PhysicalRuntime)
        runtime._state_lock = threading.RLock()
        runtime._input_lock = threading.Lock()
        runtime._control_client_id = "browser"
        runtime._armed = True
        runtime._lease_epoch = 3
        runtime._active_transition = object()
        runtime._latest_observation = observation
        runtime._display_cameras = {}
        runtime.controller = SimpleNamespace(initialize=lambda _pose: None)
        runtime._leader_joint_limiter = SimpleNamespace(reset=lambda: None)
        runtime._control_source = ControlSource.KEYBOARD
        runtime._dispatch = lambda action: (
            order.append("hold") or hold_dispatches.append(dict(action)) or dict(action)
        )
        runtime.router = SimpleNamespace(clear=lambda: None)
        runtime.executor = Executor()
        stable_path = "/dev/v4l/by-id/usb-Arducam_SN0001-video-index0"
        stable_key = f"v4l2:{stable_path}"
        runtime.camera_catalog = (
            {"key": "opencv-0", "index": 0, "name": "old global"},
            {"key": "opencv-1", "index": 1, "name": "wrist"},
            {"key": stable_key, "index": stable_path, "name": "new global"},
        )
        runtime.camera_resolution_options = (
            {"key": "640x480", "width": 640, "height": 480},
        )
        runtime.camera_selection = {"global": "opencv-0", "wrist": "opencv-1"}
        runtime.camera_resolution_selection = {
            "global": "640x480",
            "wrist": "640x480",
        }
        runtime.camera_assignments = {}
        runtime._last_decision = None

        captured_devices = []
        with patch(
            "so101_motion.interactive.physical_runtime.make_official_camera_factory",
            side_effect=lambda device, recovering=False: (
                order.append("factory")
                or captured_devices.append(device)
                or (lambda: object())
            ),
        ):
            runtime.reconfigure_camera(
                "browser",
                role="global",
                source_key=stable_key,
                resolution_key="640x480",
            )

        self.assertTrue(runtime._armed)
        self.assertEqual(runtime._lease_epoch, 9)
        self.assertEqual(runtime.executor.invalidations, 1)
        self.assertEqual(runtime.camera_selection["global"], stable_key)
        self.assertEqual(captured_devices[0].index, Path(stable_path))
        self.assertLess(order.index("hold"), order.index("factory"))
        self.assertEqual(
            hold_dispatches,
            [
                {
                    f"{name}.pos": observation.joint_positions[name]
                    for name in ALL_JOINT_NAMES
                }
            ],
        )
        self.assertIsNone(runtime._active_transition)
        self.assertEqual(runtime._last_decision["reason_code"], "CAMERA_RECONFIGURED")


class CameraBootstrapTests(unittest.TestCase):
    DEVICES = [
        {
            "id": index,
            "backend_api": "AVFOUNDATION",
            "default_stream_profile": {
                "width": width,
                "height": height,
                "fps": 30.0,
            },
        }
        for index, width, height in (
            (0, 1920, 1080),
            (1, 1280, 720),
            (2, 640, 480),
            (6, 1920, 1080),
        )
    ]
    DEFAULT_RESOLUTIONS = {"global": "640x480", "wrist": "640x480"}

    def test_physical_server_does_not_load_mujoco_by_default(self):
        args = _parser().parse_args(["--serial-port=/dev/null"])
        self.assertIsNone(args.scene)
        self.assertEqual(args.leader_pickup_tolerance_deg, 15.0)
        self.assertEqual(args.leader_gripper_pickup_tolerance_units, 20.0)
        self.assertEqual(args.robot_control_fps, 60.0)
        self.assertEqual(args.camera_fps, 30.0)
        self.assertEqual(args.remote_leader_freshness_ms, 600.0)
        self.assertEqual(args.remote_leader_challenge_ms, 500.0)

    def test_robot_and_camera_fps_are_best_effort_targets(self):
        args = _parser().parse_args(
            [
                "--serial-port=/dev/null",
                "--robot-control-fps=1000",
                "--camera-fps=240",
            ]
        )
        self.assertEqual(args.robot_control_fps, 1000.0)
        self.assertEqual(args.camera_fps, 240.0)
        compatibility = _parser().parse_args(
            ["--serial-port=/dev/null", "--control-rate=75"]
        )
        self.assertEqual(compatibility.robot_control_fps, 75.0)

    def test_keyboard_control_tick_runs_while_browser_snapshot_is_blocked(self):
        class Router:
            def __init__(self):
                self.samples = 0

            def build_intent(self, *, now_ns):
                self.samples += 1
                return SimpleNamespace(source_monotonic_ns=now_ns)

        runtime = object.__new__(PhysicalRuntime)
        runtime.control_rate_hz = 500.0
        runtime.camera_target_fps = 30.0
        runtime._camera_publish_actual_fps = 0.0
        runtime._robot_control_actual_fps = 0.0
        runtime._control_thread = None
        runtime._running = True
        runtime._last_tick_ns = time.monotonic_ns()
        runtime._input_lock = threading.Lock()
        runtime.router = Router()
        runtime._leader_reader = None
        runtime.leader_poll_rate_hz = 260.0
        snapshot_started = threading.Event()
        snapshot_finished = threading.Event()
        tick_during_snapshot = threading.Event()

        def snapshot():
            snapshot_started.set()
            time.sleep(0.08)
            snapshot_finished.set()
            return {"type": "session_snapshot"}

        def tick_sync(_intent, _dt_s):
            self.assertTrue(snapshot_started.wait(timeout=0.5))
            if not snapshot_finished.is_set():
                tick_during_snapshot.set()
            runtime._running = False

        runtime.snapshot = snapshot
        runtime._tick_sync = tick_sync
        runtime._pause_after_io_timeout = lambda _exc: None
        runtime.disarm = lambda _reason: None

        async def exercise():
            async def publish(_snapshot):
                return None

            await runtime.run(publish)

        asyncio.run(exercise())
        runtime._control_thread.join(timeout=1.0)
        self.assertTrue(tick_during_snapshot.is_set())
        self.assertGreaterEqual(runtime.router.samples, 1)

    def test_camera_accepts_a_lower_negotiated_fps(self):
        class Capture:
            def set(self, _property, _value):
                return True

            def get(self, _property):
                return 300.0

        camera_type = _best_effort_opencv_camera_type()
        camera = object.__new__(camera_type)
        camera.videocapture = Capture()
        camera.fps = 1000.0
        camera._validate_fps()
        self.assertEqual(camera.fps, 300.0)

    def test_verified_resolution_defaults_and_native_is_supported(self):
        args = _parser().parse_args(["--serial-port=/dev/null"])
        self.assertEqual(args.global_resolution, "640x480")
        self.assertEqual(args.wrist_resolution, "640x480")
        catalog = _camera_catalog(self.DEVICES)
        native = _selected_device_config(
            dict(catalog[0]),
            role="global",
            verified_fps=30,
            resolution_key="native",
        )
        self.assertIsNone(native.width)
        self.assertIsNone(native.height)

    def test_avfoundation_does_not_force_unsupported_mjpg(self):
        catalog = _camera_catalog(self.DEVICES)
        with patch(
            "so101_motion.interactive.physical_runtime.sys.platform", "darwin"
        ):
            wrist = _selected_device_config(
                dict(catalog[2]),
                role="wrist",
                verified_fps=30,
                resolution_key="1920x1080",
            )

        self.assertIsNone(wrist.fourcc)

    def test_catalog_uses_neutral_opencv_indices_without_probe_results(self):
        catalog = _camera_catalog(self.DEVICES)
        self.assertEqual([item["index"] for item in catalog], [0, 1, 2, 6])
        self.assertEqual([item["key"] for item in catalog], [
            "opencv-0", "opencv-1", "opencv-2", "opencv-6"
        ])
        self.assertEqual(catalog[1]["profile"], "not opened during startup")
        global_camera = _selected_device_config(
            dict(catalog[1]),
            role="global",
            verified_fps=30,
            resolution_key="640x360",
        )
        wrist_camera = _selected_device_config(
            dict(catalog[2]),
            role="wrist",
            verified_fps=30,
            resolution_key="1920x1080",
        )
        self.assertEqual((global_camera.index, global_camera.width, global_camera.height), (1, 640, 360))
        self.assertEqual((wrist_camera.index, wrist_camera.width, wrist_camera.height), (2, 1920, 1080))
        self.assertEqual(global_camera.fps, 30)
        self.assertEqual(wrist_camera.fps, 25)

    def test_metadata_enumeration_excludes_screen_and_desk_view_without_opening(self):
        slots = _metadata_only_camera_slots(
            [
                (0, "Brio 100"),
                (1, "USB相机"),
                (2, "Arducam-5648-5MP-S-HDR"),
                (3, "FaceTime高清相机"),
                (4, "“Vincent Pu (2)”的桌上视角相机"),
                (5, "“Vincent Pu (2)”的相机"),
                (6, "Capture screen 0"),
                (7, "Capture screen 1"),
            ]
        )
        self.assertEqual([item["id"] for item in slots], [0, 1, 2, 3, 4])

    def test_opencv_defaults_remain_editable_browser_selection(self):
        catalog = _camera_catalog(self.DEVICES)
        selection = _default_camera_selection(
            catalog,
            global_selector=None,
            wrist_selector=None,
        )
        self.assertEqual(
            selection,
            {"global": "opencv-0", "wrist": "opencv-1"},
        )

    def test_browser_selection_builds_runtime_on_one_click_without_secondary_confirmation(self):
        catalog = _camera_catalog(self.DEVICES)
        built = []

        class Delegate:
            def __init__(self):
                self.registered = []
                self.closed = False

            def register_client(self, client_id):
                self.registered.append(client_id)

            def snapshot(self):
                return {"type": "session_snapshot", "backend": "physical"}

            async def run(self, publish):
                while not self.closed:
                    await publish(self.snapshot())
                    await asyncio.sleep(0.01)

            def close(self):
                self.closed = True

        delegate = Delegate()

        def factory(selection, resolutions):
            built.append((dict(selection), dict(resolutions)))
            return delegate

        bootstrap = PhysicalRuntimeBootstrap(
            camera_catalog=catalog,
            camera_resolution_options=CAMERA_RESOLUTION_OPTIONS,
            runtime_factory=factory,
            default_resolution_selection=self.DEFAULT_RESOLUTIONS,
        )
        self.assertEqual(bootstrap.register_client("browser"), "control")
        bootstrap.handle_control_message(
            "browser",
            {
                "type": "connect_hardware",
                "global_camera_key": "opencv-0",
                "wrist_camera_key": "opencv-1",
                "global_camera_resolution": "1920x1080",
                "wrist_camera_resolution": "320x240",
            },
        )
        published = []

        async def publish(snapshot):
            published.append(snapshot)

        async def exercise():
            task = asyncio.create_task(bootstrap.run(publish))
            deadline = time.monotonic() + 2.0
            while not built or not any(
                snapshot.get("backend") == "physical" for snapshot in published
            ):
                if time.monotonic() > deadline:
                    raise TimeoutError("physical delegate was not published")
                await asyncio.sleep(0.01)
            bootstrap.close()
            await task

        asyncio.run(exercise())
        self.assertEqual(
            built,
            [
                (
                    {"global": "opencv-0", "wrist": "opencv-1"},
                    {"global": "1920x1080", "wrist": "320x240"},
                )
            ],
        )
        self.assertEqual(delegate.registered, ["browser"])
        self.assertEqual(published[-1]["backend"], "physical")

    def test_connection_progress_is_visible_while_factory_is_running(self):
        catalog = _camera_catalog(self.DEVICES)
        bootstrap = None

        class Delegate:
            def __init__(self):
                self.closed = False

            def register_client(self, _client_id):
                return "control"

            def snapshot(self):
                return {"type": "session_snapshot", "backend": "physical"}

            async def run(self, publish):
                while not self.closed:
                    await publish(self.snapshot())
                    await asyncio.sleep(0.01)

            def close(self):
                self.closed = True

        def factory(_selection, _resolutions):
            assert bootstrap is not None
            bootstrap.report_connection_progress("Reading initial camera frames...")
            time.sleep(0.15)
            return Delegate()

        bootstrap = PhysicalRuntimeBootstrap(
            camera_catalog=catalog,
            camera_resolution_options=CAMERA_RESOLUTION_OPTIONS,
            runtime_factory=factory,
            default_resolution_selection=self.DEFAULT_RESOLUTIONS,
        )
        bootstrap.register_client("browser")
        bootstrap.handle_control_message(
            "browser",
            {
                "type": "connect_hardware",
                "global_camera_key": "opencv-0",
                "wrist_camera_key": "opencv-1",
            },
        )
        published = []

        async def publish(snapshot):
            published.append(snapshot)

        async def exercise():
            task = asyncio.create_task(bootstrap.run(publish))
            deadline = time.monotonic() + 2.0
            while not any(
                snapshot.get("last_decision", {}).get("message")
                == "Reading initial camera frames..."
                for snapshot in published
            ):
                if time.monotonic() > deadline:
                    raise TimeoutError("connection progress was not published")
                await asyncio.sleep(0.01)
            bootstrap.close()
            await task

        asyncio.run(exercise())
        messages = [
            snapshot.get("last_decision", {}).get("message")
            for snapshot in published
        ]
        self.assertIn("Reading initial camera frames...", messages)

    def test_stale_connect_message_cannot_close_connected_runtime(self):
        catalog = _camera_catalog(self.DEVICES)
        built = []

        class Delegate:
            def __init__(self, selection, resolutions):
                self.selection = dict(selection)
                self.resolutions = dict(resolutions)
                self.registered = []
                self.closed = False

            def register_client(self, client_id):
                self.registered.append(client_id)

            def snapshot(self):
                return {
                    "type": "session_snapshot",
                    "backend": "physical",
                    "camera_selection": dict(self.selection),
                    "camera_resolution_selection": dict(self.resolutions),
                }

            async def run(self, publish):
                while not self.closed:
                    await publish(self.snapshot())
                    await asyncio.sleep(0.01)

            def render_jpeg(self, role, *, expected_source=None):
                self.asserted_source = expected_source
                return role.encode()

            def close(self):
                self.closed = True

        def factory(selection, resolutions):
            delegate = Delegate(selection, resolutions)
            built.append(delegate)
            return delegate

        bootstrap = PhysicalRuntimeBootstrap(
            camera_catalog=catalog,
            camera_resolution_options=CAMERA_RESOLUTION_OPTIONS,
            runtime_factory=factory,
            default_resolution_selection=self.DEFAULT_RESOLUTIONS,
        )
        bootstrap.register_client("browser")

        async def exercise():
            published = []

            async def publish(snapshot):
                published.append(snapshot)

            task = asyncio.create_task(bootstrap.run(publish))
            bootstrap.handle_control_message(
                "browser",
                {
                    "type": "connect_hardware",
                    "global_camera_key": "opencv-0",
                    "wrist_camera_key": "opencv-1",
                },
            )
            deadline = time.monotonic() + 2.0
            while len(built) < 1:
                if time.monotonic() > deadline:
                    raise TimeoutError("first assignment did not connect")
                await asyncio.sleep(0.01)
            while bootstrap.snapshot()["camera_setup_connecting"]:
                await asyncio.sleep(0.01)

            with self.assertRaisesRegex(ValueError, "already connected"):
                bootstrap.handle_control_message(
                    "browser",
                    {
                        "type": "connect_hardware",
                        "global_camera_key": "opencv-2",
                        "wrist_camera_key": "opencv-0",
                        "global_camera_resolution": "1280x720",
                        "wrist_camera_resolution": "native",
                    },
                )
            await asyncio.sleep(0.15)
            self.assertEqual(len(built), 1)
            self.assertFalse(built[0].closed)
            self.assertEqual(
                bootstrap.render_jpeg("global", expected_source="opencv-0"),
                b"global",
            )
            bootstrap.close()
            await task

        asyncio.run(exercise())

    def test_role_local_reconfiguration_does_not_replace_delegate(self):
        catalog = _camera_catalog(self.DEVICES)

        class Delegate:
            def __init__(self):
                self.messages = []
                self.closed = False

            def handle_control_message(self, client_id, message):
                self.messages.append((client_id, dict(message)))

        bootstrap = PhysicalRuntimeBootstrap(
            camera_catalog=catalog,
            camera_resolution_options=CAMERA_RESOLUTION_OPTIONS,
            runtime_factory=lambda *_args: None,
            default_resolution_selection=self.DEFAULT_RESOLUTIONS,
        )
        bootstrap.register_client("browser")
        delegate = Delegate()
        bootstrap._delegate = delegate
        bootstrap._active_selection = {"global": "opencv-0", "wrist": "opencv-1"}
        bootstrap._active_resolution_selection = dict(self.DEFAULT_RESOLUTIONS)

        bootstrap.handle_control_message(
            "browser",
            {
                "type": "reconfigure_camera",
                "role": "global",
                "camera_key": "opencv-2",
                "camera_resolution": "1280x720",
            },
        )

        self.assertIs(bootstrap._delegate, delegate)
        self.assertFalse(delegate.closed)
        self.assertEqual(len(delegate.messages), 1)
        self.assertEqual(bootstrap._active_selection["global"], "opencv-2")
        self.assertEqual(bootstrap._active_selection["wrist"], "opencv-1")


class GenerationTests(unittest.TestCase):
    def setUp(self):
        self.points = (
            point(0, [0, -50, 65, 0, 0, 10]),
            point(1, [5, -45, 60, 4, 3, 20]),
            point(2, [10, -40, 55, 8, 6, 30]),
        )
        self.limits = MotionLimits(
            control_rate_hz=30,
            max_joint_speed_deg_s=20,
            max_joint_acceleration_deg_s2=40,
            max_gripper_speed_units_s=30,
            max_gripper_acceleration_units_s2=60,
        )

    def test_pass_through_is_c2_at_internal_knot_and_within_limits(self):
        plan = generate_c2_pass_through_plan(self.points, self.limits)
        knot_index = plan.waypoints[0].arrival_sample_index
        self.assertIsNotNone(knot_index)
        knot = plan.samples[knot_index]
        self.assertGreater(abs(knot.joint_velocities_deg_s["shoulder_pan"]), 0.1)
        self.assertAlmostEqual(knot.joint_accelerations_deg_s2["shoulder_pan"], 0.0, places=7)
        self.assertLessEqual(
            max(abs(sample.joint_velocities_deg_s["shoulder_pan"]) for sample in plan.samples),
            self.limits.joint_speed_deg_s("shoulder_pan") + 1e-8,
        )

    def test_bundle_is_finite_deterministic_and_contains_both_interpolators(self):
        session = KeyframeSession("session", "task", self.points, {"urdf": "abc"})
        grid = GenerationGrid(
            interpolation=("stop_quintic", "c2_pass_through_quintic"),
            time_scales=(1.0,),
            dwell_s=(0.0,),
            max_grid_cells=4,
        )
        generator = TrajectoryGenerator(self.limits)
        first = generator.generate(session, grid, seed=7)
        second = generator.generate(session, grid, seed=7)
        self.assertEqual(first.bundle_sha256, second.bundle_sha256)
        self.assertEqual(first.counters["accepted"], 2)
        self.assertEqual(first.status, "COMPLETE")


class _FakeDataset:
    def __init__(self):
        names = [f"{name}.pos" for name in ALL_JOINT_NAMES]
        self.features = {
            "observation.state": {"dtype": "float32", "shape": (6,), "names": names},
            "action": {"dtype": "float32", "shape": (6,), "names": names},
        }
        self.frames = []
        self.saved = 0
        self.cleared = 0
        self.meta = SimpleNamespace(total_episodes=0)

    def add_frame(self, frame):
        self.frames.append(frame)

    def save_episode(self):
        self.saved += 1
        self.meta.total_episodes += 1

    def clear_episode_buffer(self, delete_images=True):
        self.cleared += 1


class RecorderTests(unittest.TestCase):
    def test_official_feature_packing_and_sidecar_finish(self):
        dataset = _FakeDataset()
        pose = joint_pose()
        now = time.monotonic_ns()
        observation = ObservationEnvelope(
            1,
            now,
            now + 1,
            pose,
            {f"{name}.pos": value for name, value in pose.items()},
            {},
            "physical",
        )
        desired = target()
        decision = CommandDecision(True, ReasonCode.OK, "ok", desired, desired)
        with tempfile.TemporaryDirectory() as directory:
            recorder = LeRobotEpisodeRecorder(dataset, sidecar_directory=directory)
            recorder.start("pick item", {"rate": 20})
            recorder.request_critical_point()
            frame_index = recorder.append_dataset_frame(
                observation,
                pose,
                controller_event_sequence=1,
                decision=decision,
                measured_tcp_position_m=(0.2, 0, 0.15),
                write_sequence=None,
            )
            reference = recorder.finish()
            self.assertTrue(Path(reference.sidecar_path).is_file())
        self.assertEqual(frame_index, 0)
        self.assertEqual(dataset.saved, 1)
        self.assertEqual(dataset.frames[0]["action"].shape, (6,))
        self.assertEqual(len(reference.keyframe_session.critical_points), 1)


if __name__ == "__main__":
    unittest.main()
