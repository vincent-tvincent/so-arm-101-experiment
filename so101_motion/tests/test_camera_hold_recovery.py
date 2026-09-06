from __future__ import annotations

import concurrent.futures
import math
import tempfile
import threading
import time
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

from so101_motion import SO101MotionPlanner, WristCameraSafetyBoundary
from so101_motion.interactive.boundary_recovery import WristBoundaryRecovery
from so101_motion.interactive.hardware_io import PostClipDispatch
from so101_motion.interactive.input_router import BrowserInputRouter
from so101_motion.interactive.leader_control import ControlSource
from so101_motion.interactive.physical_runtime import PhysicalRuntime, _motor_connected_follower_type
from so101_motion.models import ALL_JOINT_NAMES, ARM_JOINT_NAMES
from test_safety import FakeKinematics, pose


def future(value=None, error=None):
    result = concurrent.futures.Future()
    if error is None:
        result.set_result(value)
    else:
        result.set_exception(error)
    return result


class Planner(FakeKinematics):
    joint_limits_deg = {name: (-180.0, 180.0) for name in ARM_JOINT_NAMES}

    def forward(self, joints):
        if not isinstance(joints, dict):
            joints = dict(zip(ARM_JOINT_NAMES, joints, strict=False))
        return self._relative_transform(joints)


class BoundaryRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        urdf = Path(self.temp.name) / "robot.urdf"
        urdf.write_text("<robot/>")
        self.planner = Planner(urdf)
        self.boundary = replace(
            WristCameraSafetyBoundary.from_contact_pose(self.planner, pose(wrist_roll=90), position_radius_m=0.03),
            dangerous_wrist_roll_endpoint_a_deg=35.0,
            dangerous_wrist_roll_endpoint_b_deg=151.0,
        )
        self.start = {**pose(wrist_flex=5.0, wrist_roll=36.8), "gripper": 25.0}

    def recovery(self, start=None):
        return WristBoundaryRecovery(self.planner, self.boundary, start or self.start,
                                     control_rate_hz=60, started_ns=0)

    def test_regular_validator_stays_strict_but_explicit_recovery_exits(self):
        safe = dict(self.start, wrist_roll=0.0)
        rejected = self.boundary.assess_joint_segment(self.planner, self.start, safe)
        self.assertTrue(rejected.hazardous)
        self.assertEqual(rejected.first_hazard_fraction, 0.0)
        recovery = self.recovery()
        self.assertEqual(recovery.target_roll, 33.0)
        measured = dict(self.start)
        rolls = []
        for index in range(len(recovery.plan.samples) + 10):
            action = recovery.next_action(measured, now_ns=int(index / 60 * 1e9))
            self.assertLessEqual(set(action), {"wrist_roll.pos"})
            if action:
                recovery.validate_return(action, action)
            measured.update({key.removesuffix(".pos"): value for key, value in action.items()})
            rolls.append(measured["wrist_roll"])
        self.assertTrue(recovery.complete)
        self.assertFalse(self.boundary.assess_joint_pose(self.planner, measured).hazardous)
        self.assertTrue(all(a >= b for a, b in zip(rolls, rolls[1:])))
        self.assertLessEqual(max(abs(a - b) * 60 for a, b in zip(rolls, rolls[1:])), 2.001)
        for name in ALL_JOINT_NAMES:
            if name != "wrist_roll":
                self.assertEqual(measured[name], self.start[name])

    def test_deep_or_safe_start_does_not_authorize_generic_escape(self):
        for roll in (0.0, 90.0):
            with self.subTest(roll=roll), self.assertRaises(ValueError):
                self.recovery(dict(self.start, wrist_roll=roll))

    def test_legacy_boundary_without_recorded_roll_arc_is_not_guessed(self):
        boundary = replace(self.boundary, dangerous_wrist_roll_endpoint_a_deg=None,
                           dangerous_wrist_roll_endpoint_b_deg=None)
        with self.assertRaisesRegex(ValueError, "recorded wrist-roll"):
            WristBoundaryRecovery(self.planner, boundary, self.start, control_rate_hz=60, started_ns=0)

    def test_recovery_does_not_leave_a_configured_motion_envelope(self):
        envelope = SimpleNamespace(contains=lambda q: q["wrist_roll"] >= 34.5)
        with self.assertRaisesRegex(ValueError, "non-worsening"):
            WristBoundaryRecovery(self.planner, self.boundary, self.start, control_rate_hz=60,
                                  started_ns=0, motion_envelope=envelope)

    def test_wrong_direction_other_joint_motion_and_nan_abort(self):
        cases = [dict(self.start, wrist_roll=37.1), dict(self.start, shoulder_lift=0.6),
                 dict(self.start, gripper=27), dict(self.start, wrist_roll=math.nan)]
        for measured in cases:
            with self.subTest(measured=measured), self.assertRaises(ValueError):
                self.recovery().next_action(measured, now_ns=1)

    def test_tracking_lead_is_bounded_and_stall_times_out(self):
        recovery = self.recovery()
        sent = []
        for index in range(len(recovery.plan.samples) + 20):
            action = recovery.next_action(self.start, now_ns=1)
            if action:
                recovery.validate_return(action, action)
                sent.append(action["wrist_roll.pos"])
        self.assertTrue(sent)
        self.assertTrue(all(abs(value - self.start["wrist_roll"]) <= 1.0 for value in sent))
        self.assertFalse(recovery.complete)
        with self.assertRaisesRegex(ValueError, "timed out"):
            recovery.next_action(self.start, now_ns=recovery.deadline_ns + 1)

    def test_dispatch_cannot_add_joints_or_change_target(self):
        recovery = self.recovery()
        action = {"wrist_roll.pos": 36.0}
        for returned in ({}, {**action, "gripper.pos": 2}, {"wrist_roll.pos": 34.0},
                         {"wrist_roll.pos": math.nan}):
            with self.subTest(returned=returned), self.assertRaises(ValueError):
                recovery.validate_return(action, returned)

    def test_clipped_commands_keep_progressing_without_a_goal_jump(self):
        recovery = self.recovery()
        measured = dict(self.start)
        for index in range(len(recovery.plan.samples) * 3):
            action = recovery.next_action(measured, now_ns=int(index / 60 * 1e9))
            if action:
                value = max(action["wrist_roll.pos"], measured["wrist_roll"] - 0.015)
                recovery.validate_return(action, {"wrist_roll.pos": value})
                measured["wrist_roll"] = value
            if recovery.complete:
                break
        self.assertTrue(recovery.complete)

    def test_exit_that_deepens_other_clearance_terms_is_rejected(self):
        original = self.planner.forward_relative_to
        def moving_inward(joints, frame):
            transform = original(joints, frame)
            roll = joints["wrist_roll"]
            anchor = self.start["wrist_roll"]
            transform[0, 3] = 0.01 * (roll - 90.0) * (roll - 30.0) / ((anchor - 90.0) * (anchor - 30.0))
            return transform
        self.planner.forward_relative_to = moving_inward
        with self.assertRaisesRegex(ValueError, "non-worsening"):
            self.recovery()

    def runtime(self):
        runtime = make_runtime()
        runtime.planner = self.planner
        runtime.camera_boundary = self.boundary
        runtime._latest_observation.joint_positions = dict(self.start)
        return runtime

    def start_runtime_recovery(self):
        runtime = self.runtime()
        tick(runtime)
        self.assertTrue(runtime._boundary_hold_latched)
        runtime.handle_control_message("operator", {"type": "recover_camera_boundary", "confirmed": True})
        tick(runtime)
        self.assertIsNotNone(runtime._boundary_recovery)
        return runtime

    def test_runtime_recovery_is_explicit_and_completion_requires_resume(self):
        runtime = self.start_runtime_recovery()
        count = len(runtime.executor.actions)
        for _ in range(400):
            tick(runtime)
            for action in runtime.executor.actions[count:]:
                runtime._latest_observation.joint_positions.update({
                    key.removesuffix(".pos"): value for key, value in action.items()
                })
            count = len(runtime.executor.actions)
            if runtime._boundary_recovery is None:
                break
        self.assertIsNone(runtime._boundary_recovery)
        self.assertFalse(runtime._boundary_recovery_needed)
        self.assertTrue(runtime._boundary_hold_latched)
        self.assertEqual(runtime.executor.torques, [])
        tick(runtime)
        self.assertTrue(runtime._boundary_hold_latched)
        runtime.router.heartbeat(sequence=2, focus=True, visible=True)
        runtime.handle_control_message("operator", {"type": "resume_motion", "confirmed": True})
        tick(runtime)
        self.assertFalse(runtime._boundary_hold_latched)

    def test_camera_loss_cancels_recovery_and_reconnect_does_not_restart(self):
        runtime = self.start_runtime_recovery()
        runtime._latest_observation.camera_errors = {"wrist": "USB disconnected"}
        tick(runtime)
        self.assertIsNone(runtime._boundary_recovery)
        self.assertTrue(runtime._camera_hold_latched)
        self.assertEqual(runtime.executor.torques, [])
        runtime._latest_observation.camera_errors = {}
        tick(runtime)
        self.assertIsNone(runtime._boundary_recovery)
        self.assertTrue(runtime._camera_hold_latched)

    def test_stale_motor_health_stops_recovery_without_dropping_torque(self):
        runtime = self.start_runtime_recovery()
        runtime._health["wrist_roll"]["state"] = "STALE"
        tick(runtime)
        self.assertIsNone(runtime._boundary_recovery)
        self.assertTrue(runtime._boundary_hold_latched)
        self.assertEqual(runtime.executor.torques, [])

    def test_lost_input_timeout_or_ownership_cancels_recovery(self):
        for cause in ("input", "timeout", "ownership"):
            with self.subTest(cause=cause):
                runtime = self.start_runtime_recovery()
                if cause == "input":
                    tick(runtime, fresh=False)
                elif cause == "timeout":
                    runtime._pause_after_io_timeout(TimeoutError("observation delayed"))
                    tick(runtime)
                else:
                    runtime.release_client("operator")
                self.assertIsNone(runtime._boundary_recovery)
                self.assertTrue(runtime._boundary_hold_latched)
                self.assertEqual(runtime.executor.torques, [])

    def test_recorded_real_deadlock_recovers_offline(self):
        root = Path(__file__).resolve().parents[2]
        urdf = root / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf"
        if not urdf.exists():
            self.skipTest("external SO-ARM100 assets not installed")
        planner = SO101MotionPlanner(urdf)
        boundary = WristCameraSafetyBoundary.load(root / "calibration/wrist_camera/waveshare_follower_base_contact.json")
        start = dict(zip(ALL_JOINT_NAMES, (-7.4725274725, -63.2087912088, 60.2637362637,
                                          62.1978021978, 36.7912087912, 28.6), strict=True))
        recovery = WristBoundaryRecovery(planner, boundary, start, control_rate_hz=60, started_ns=0)
        self.assertAlmostEqual(recovery.target_roll, 33.032967032967036)
        measured = dict(start)
        for index in range(len(recovery.plan.samples) + 10):
            action = recovery.next_action(measured, now_ns=int(index / 60 * 1e9))
            if action:
                recovery.validate_return(action, action)
            measured.update({key.removesuffix(".pos"): value for key, value in action.items()})
        self.assertTrue(recovery.complete)
        self.assertFalse(boundary.assess_joint_pose(planner, measured).hazardous)


class MotorConnectionTests(unittest.TestCase):
    def test_official_clipping_and_motor_dispatch_survive_camera_disconnect(self):
        from lerobot.robots.so_follower import SOFollower
        from lerobot.utils.errors import DeviceNotConnectedError
        follower = object.__new__(_motor_connected_follower_type(SOFollower))
        writes = []
        follower.bus = SimpleNamespace(
            is_connected=True,
            sync_read=lambda name: {joint: 4.0 for joint in ALL_JOINT_NAMES},
            sync_write=lambda register, values: writes.append((register, dict(values))),
        )
        follower.cameras = {"wrist": SimpleNamespace(is_connected=False)}
        follower.config = SimpleNamespace(max_relative_target=1.0)
        returned = follower.send_action({"elbow_flex.pos": 10.0})
        self.assertEqual(returned, {"elbow_flex.pos": 5.0})
        self.assertEqual(writes, [("Goal_Position", {"elbow_flex": 5.0})])
        follower.bus.is_connected = False
        with self.assertRaises(DeviceNotConnectedError):
            follower.send_action({"elbow_flex.pos": 4.0})
        self.assertEqual(len(writes), 1)


class HoldExecutor:
    def __init__(self, runtime):
        self.runtime = runtime
        self.actions = []
        self.torques = []
        self.purges = 0
        self.epoch = 0
        self.fail_dispatch = False

    def invalidate_motion_epoch_and_purge(self):
        self.purges += 1

    def acquire_motion(self, owner):
        self.epoch += 1
        return self.epoch

    def submit_observation(self, **kwargs):
        return future(self.runtime._latest_observation)

    def submit_sparse_dispatch(self, action, **kwargs):
        if self.fail_dispatch:
            return future(error=ConnectionError("motor bus unavailable"))
        self.actions.append(dict(action))
        return future(PostClipDispatch(len(self.actions), action, action, 0, 0, self.epoch))

    def submit_torque_action(self, enabled, **kwargs):
        self.torques.append(enabled)
        return future()


def make_runtime():
    runtime = object.__new__(PhysicalRuntime)
    runtime._state_lock = threading.RLock()
    runtime._input_lock = threading.Lock()
    runtime.router = BrowserInputRouter()
    runtime.router.heartbeat(sequence=1, focus=True, visible=True)
    runtime._control_client_id = "operator"
    runtime._armed = True
    runtime._replay_active = False
    runtime._replay_torque_enabled = False
    runtime._camera_hold_latched = False
    runtime._boundary_hold_latched = False
    runtime._boundary_recovery = None
    runtime._boundary_recovery_requested = False
    runtime._boundary_recovery_needed = False
    runtime._resume_motion_requested = False
    runtime._required_camera_roles = ("wrist",)
    runtime.camera_boundary = None
    runtime._control_source = ControlSource.KEYBOARD
    runtime._leader_reader = None
    runtime._leader_joint_limiter = SimpleNamespace(reset=lambda: None)
    runtime._gripper_clutch_frozen = False
    runtime._software_abort_requested = threading.Event()
    runtime._active_transition = None
    runtime._pending_lock_event = None
    runtime._camera_reconfigure_active = False
    runtime._protective_hold_joints = ()
    runtime._display_cameras = {}
    runtime._last_camera_observation_ns = 0
    runtime._camera_observation_period_ns = 1
    runtime.control_rate_hz = 60
    runtime.recording = None
    measured = {**pose(), "gripper": 20.0}
    runtime._latest_observation = SimpleNamespace(
        joint_positions=measured, camera_errors={}, cameras={"wrist": object()},
        read_complete_monotonic_ns=time.monotonic_ns(),
    )
    runtime.initialized = []
    runtime.controller = SimpleNamespace(initialize=lambda q: runtime.initialized.append(dict(q)))
    runtime.executor = HoldExecutor(runtime)
    runtime._poll_telemetry = lambda now: None
    runtime._update_health = lambda observation: None
    runtime._health = {name: {"state": "NORMAL", "display_name": name} for name in ALL_JOINT_NAMES}
    return runtime


def tick(runtime, *, fresh=True):
    runtime._tick_sync(SimpleNamespace(input_fresh=fresh, discrete_events=()), 0.01)


class CameraHoldTests(unittest.TestCase):
    def test_camera_fault_retargets_measured_pose_cancels_transition_and_latches(self):
        runtime = make_runtime()
        runtime._active_transition = object()
        runtime._latest_observation.camera_errors = {"wrist": "device disconnected"}
        tick(runtime)
        self.assertTrue(runtime._armed)
        self.assertTrue(runtime._camera_hold_latched)
        self.assertIsNone(runtime._active_transition)
        self.assertEqual(runtime.executor.torques, [])
        self.assertEqual(runtime.executor.actions, [{
            f"{key}.pos": value for key, value in runtime._latest_observation.joint_positions.items()
        }])
        tick(runtime)
        self.assertEqual(len(runtime.executor.actions), 1)
        runtime._latest_observation.camera_errors = {}
        tick(runtime)
        self.assertTrue(runtime._camera_hold_latched)
        self.assertEqual(len(runtime.executor.actions), 1)
        runtime.handle_control_message("operator", {"type": "resume_motion", "confirmed": True})
        tick(runtime)
        self.assertFalse(runtime._camera_hold_latched)
        self.assertEqual(runtime.router.held_codes, ())
        self.assertEqual(runtime.executor.torques, [])

    def test_missing_required_frame_also_holds(self):
        runtime = make_runtime()
        runtime._latest_observation.cameras = {}
        tick(runtime)
        self.assertTrue(runtime._camera_hold_latched)
        self.assertEqual(runtime.executor.torques, [])

    def test_resume_cannot_override_missing_camera(self):
        runtime = make_runtime()
        runtime._latest_observation.camera_errors = {"wrist": "stale frame"}
        tick(runtime)
        runtime.handle_control_message("operator", {"type": "resume_motion", "confirmed": True})
        tick(runtime)
        self.assertTrue(runtime._camera_hold_latched)

    def test_motor_fault_still_disarms_even_with_camera_loss(self):
        runtime = make_runtime()
        runtime._latest_observation.camera_errors = {"wrist": "disconnected"}
        runtime._health["elbow_flex"]["state"] = "OFFLINE"
        tick(runtime)
        self.assertFalse(runtime._armed)
        self.assertEqual(runtime.executor.torques, [False])
        self.assertEqual(runtime.executor.actions, [])

    def test_failed_motor_hold_does_not_claim_success(self):
        runtime = make_runtime()
        runtime.executor.fail_dispatch = True
        runtime._latest_observation.camera_errors = {"wrist": "disconnected"}
        with self.assertRaisesRegex(RuntimeError, "could not be established"):
            tick(runtime)
        self.assertFalse(runtime._armed)
        self.assertIn(False, runtime.executor.torques)
        self.assertEqual(runtime._last_decision["reason_code"], "SOFTWARE_ABORT")

    def test_recovery_and_resume_require_owner_confirmation_and_fresh_input(self):
        for kind in ("recover_camera_boundary", "resume_motion"):
            runtime = make_runtime()
            with self.assertRaises(PermissionError):
                runtime.handle_control_message("observer", {"type": kind, "confirmed": True})
            with self.assertRaises(PermissionError):
                runtime.handle_control_message("operator", {"type": kind})
            runtime.router.reset_client()
            with self.assertRaises(RuntimeError):
                runtime.handle_control_message("operator", {"type": kind, "confirmed": True})

    def test_camera_loss_during_replay_retains_torque_and_reacquires_hold(self):
        runtime = make_runtime()
        runtime.workflow = SimpleNamespace(bundle=object(), artifact_hashes={})
        runtime._simulation_passed_candidates = set()
        runtime._candidate_physical_safe = lambda candidate: True
        def replay(**kwargs):
            runtime._latest_observation.camera_errors = {"wrist": "disconnected"}
            return SimpleNamespace(message="camera failure")
        runtime.replay = SimpleNamespace(replay_hardware=lambda *args, **kwargs: replay(**kwargs))
        runtime._physical_replay_worker("candidate", "REPLAY candidate")
        self.assertEqual(runtime.executor.torques, [False, True])
        self.assertTrue(runtime._armed)
        self.assertTrue(runtime._camera_hold_latched)
        self.assertFalse(runtime._replay_active)
        self.assertTrue(runtime.executor.actions)

    def test_replay_cannot_clear_a_latched_hold(self):
        runtime = make_runtime()
        runtime._camera_hold_latched = True
        with self.assertRaisesRegex(RuntimeError, "Resume motion"):
            runtime.handle_control_message("operator", {"type": "replay_physical"})
        runtime.workflow = SimpleNamespace(bundle=object())
        runtime._physical_replay_worker("candidate", "REPLAY candidate")
        self.assertEqual(runtime.executor.torques, [])
        self.assertTrue(runtime._armed)
        self.assertTrue(runtime._camera_hold_latched)

    def test_operator_disarm_during_replay_is_not_undone_by_camera_hold(self):
        runtime = make_runtime()
        runtime.workflow = SimpleNamespace(bundle=object(), artifact_hashes={})
        runtime._simulation_passed_candidates = set()
        runtime._candidate_physical_safe = lambda candidate: True
        def replay(**kwargs):
            runtime._latest_observation.camera_errors = {"wrist": "disconnected"}
            runtime._software_abort_requested.set()
            runtime.disarm("operator")
            return SimpleNamespace(message="operator stopped")
        runtime.replay = SimpleNamespace(replay_hardware=lambda *args, **kwargs: replay(**kwargs))
        runtime._physical_replay_worker("candidate", "REPLAY candidate")
        self.assertFalse(runtime._armed)
        self.assertFalse(runtime._camera_hold_latched)
        self.assertFalse(runtime.executor.torques[-1])


if __name__ == "__main__":
    unittest.main()
