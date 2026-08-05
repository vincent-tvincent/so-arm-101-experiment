"""Offline driver tests. No serial port is opened and no robot can move."""

from __future__ import annotations

import math
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from so101_motion.drivers import LeRobotArmDriver, MuJoCoArmDriver
from so101_motion.models import (
    ALL_JOINT_NAMES,
    ARM_JOINT_NAMES,
    MotionPlan,
    TrajectorySample,
)
from so101_motion.safety import WristCameraSafetyBoundary


def sample(
    timestamp: float,
    *,
    shoulder_pan: float = 0.0,
    shoulder_lift: float = -50.0,
    elbow_flex: float = 65.0,
    wrist_flex: float = 0.0,
    wrist_roll: float = 0.0,
    gripper: float = 25.0,
) -> TrajectorySample:
    positions = {
        "shoulder_pan": shoulder_pan,
        "shoulder_lift": shoulder_lift,
        "elbow_flex": elbow_flex,
        "wrist_flex": wrist_flex,
        "wrist_roll": wrist_roll,
    }
    zeros = {name: 0.0 for name in ARM_JOINT_NAMES}
    return TrajectorySample(
        time_from_start_s=timestamp,
        joint_positions_deg=positions,
        joint_velocities_deg_s=zeros,
        joint_accelerations_deg_s2=zeros,
        gripper_position=gripper,
    )


def plan(*samples: TrajectorySample) -> MotionPlan:
    return MotionPlan(
        samples=tuple(samples),
        waypoints=(),
        control_rate_hz=10.0,
    )


def observation_for(item: TrajectorySample) -> dict[str, float]:
    return item.to_lerobot_action()


class FakeClock:
    def __init__(self) -> None:
        self.now = 100.0
        self.sleeps: list[float] = []

    def __call__(self) -> float:
        return self.now

    def sleep(self, seconds: float) -> None:
        self.sleeps.append(seconds)
        self.now += seconds


class FakeFollower:
    def __init__(
        self,
        initial_observation: dict[str, float],
        *,
        fail_on_send: int | None = None,
        clip_on_send: int | None = None,
        track_actions: bool = True,
        max_relative_target: float | dict[str, float] | None = None,
    ) -> None:
        self.is_connected = False
        self.observation = dict(initial_observation)
        self.fail_on_send = fail_on_send
        self.clip_on_send = clip_on_send
        self.track_actions = track_actions
        self.config = SimpleNamespace(
            max_relative_target=max_relative_target
        )
        self.connect_calls: list[bool] = []
        self.actions: list[dict[str, float]] = []
        self.disconnect_count = 0

    def connect(self, *, calibrate: bool) -> None:
        self.connect_calls.append(calibrate)
        self.is_connected = True

    def get_observation(self) -> dict[str, float]:
        return dict(self.observation)

    def send_action(
        self, action: dict[str, float]
    ) -> dict[str, float]:
        if self.fail_on_send == len(self.actions):
            raise RuntimeError("fake bus fault")
        sent = dict(action)
        if self.clip_on_send == len(self.actions):
            sent["shoulder_pan.pos"] -= 0.25
        self.actions.append(dict(action))
        if self.track_actions:
            self.observation.update(sent)
        return sent

    def disconnect(self) -> None:
        self.disconnect_count += 1
        self.is_connected = False


class FakeCameraKinematics:
    """Tiny frame-relative FK double for hardware-gate tests."""

    target_frame_name = "gripper_frame_link"
    urdf_path = Path(__file__).resolve()

    @staticmethod
    def _relative_transform(joints) -> list[list[float]]:
        elevation = math.radians(30.0 + float(joints["wrist_flex"]))
        roll = math.radians(float(joints["wrist_roll"]))
        tool = [
            math.cos(elevation) * math.cos(roll),
            math.cos(elevation) * math.sin(roll),
            -math.sin(elevation),
        ]
        side = [-tool[1], tool[0], 0.0]
        side_norm = math.hypot(side[0], side[1])
        side = [value / side_norm for value in side]
        up = [
            tool[1] * side[2] - tool[2] * side[1],
            tool[2] * side[0] - tool[0] * side[2],
            tool[0] * side[1] - tool[1] * side[0],
        ]
        return [
            [side[0], up[0], tool[0], (float(joints["shoulder_lift"]) + 50.0) * 0.01],
            [side[1], up[1], tool[1], 0.0],
            [side[2], up[2], tool[2], 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]

    def forward(self, joints):
        return self._relative_transform(joints)

    def forward_frame(self, joints, frame_name: str):
        if frame_name != "shoulder_link":
            raise ValueError(frame_name)
        return [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]

    def forward_relative_to(self, joints, reference_frame_name: str):
        if reference_frame_name != "shoulder_link":
            raise ValueError(reference_frame_name)
        return self._relative_transform(joints)


class LeRobotArmDriverTests(unittest.TestCase):
    def setUp(self) -> None:
        self.start = sample(0.0)
        self.finish = sample(
            0.1,
            shoulder_pan=0.8,
            shoulder_lift=-49.2,
            elbow_flex=64.2,
            wrist_flex=0.8,
            wrist_roll=0.0,
            gripper=25.0,
        )
        self.plan = plan(self.start, self.finish)

    def test_requires_confirmation_before_connecting(self) -> None:
        robot = FakeFollower(observation_for(self.start))
        driver = LeRobotArmDriver(robot, final_hold_s=0.0)

        with self.assertRaises(PermissionError):
            driver.execute(self.plan)

        self.assertFalse(robot.connect_calls)
        self.assertFalse(robot.actions)

    def test_sends_official_actions_on_schedule_and_disconnects(self) -> None:
        clock = FakeClock()
        robot = FakeFollower(observation_for(self.start))
        driver = LeRobotArmDriver(
            robot,
            clock=clock,
            sleeper=clock.sleep,
            final_hold_s=0.0,
        )

        report = driver.execute(
            self.plan,
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        self.assertTrue(report.completed)
        self.assertEqual(report.backend, "lerobot")
        self.assertEqual(report.samples_commanded, 2)
        self.assertEqual(robot.actions, list(self.plan.to_lerobot_actions()))
        self.assertEqual(len(clock.sleeps), 1)
        self.assertAlmostEqual(clock.sleeps[0], 0.1)
        self.assertEqual(robot.disconnect_count, 1)
        self.assertFalse(robot.is_connected)
        self.assertEqual(
            report.final_gripper_position, self.finish.gripper_position
        )

    def test_start_mismatch_aborts_and_disconnects_without_motion(self) -> None:
        wrong = observation_for(self.start)
        wrong["shoulder_pan.pos"] = 20.0
        robot = FakeFollower(wrong)
        driver = LeRobotArmDriver(robot, final_hold_s=0.0)

        report = driver.execute(
            self.plan,
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        self.assertFalse(report.completed)
        self.assertIn("does not match", report.message)
        self.assertFalse(robot.actions)
        self.assertEqual(robot.disconnect_count, 1)

    def test_runtime_fault_disconnects_and_returns_incomplete_report(self) -> None:
        robot = FakeFollower(
            observation_for(self.start),
            fail_on_send=1,
        )
        clock = FakeClock()
        driver = LeRobotArmDriver(
            robot,
            clock=clock,
            sleeper=clock.sleep,
            final_hold_s=0.0,
        )

        report = driver.execute(
            self.plan,
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        self.assertFalse(report.completed)
        self.assertEqual(report.samples_commanded, 1)
        self.assertIn("fake bus fault", report.message)
        self.assertEqual(robot.disconnect_count, 1)

    def test_unexpected_official_clipping_aborts_and_disconnects(self) -> None:
        robot = FakeFollower(
            observation_for(self.start),
            clip_on_send=1,
        )
        clock = FakeClock()
        driver = LeRobotArmDriver(
            robot,
            clock=clock,
            sleeper=clock.sleep,
            final_hold_s=0.0,
        )

        report = driver.execute(
            self.plan,
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        self.assertFalse(report.completed)
        self.assertEqual(report.samples_commanded, 2)
        self.assertIn("clipped or altered", report.message)
        self.assertEqual(robot.disconnect_count, 1)

    def test_relative_limit_is_rejected_before_moving_sample_is_sent(self) -> None:
        robot = FakeFollower(
            observation_for(self.start),
            max_relative_target=0.2,
        )
        clock = FakeClock()
        driver = LeRobotArmDriver(
            robot,
            clock=clock,
            sleeper=clock.sleep,
            final_hold_s=0.0,
        )

        report = driver.execute(
            self.plan,
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        self.assertFalse(report.completed)
        self.assertIn("nothing was sent for this sample", report.message)
        self.assertEqual(robot.actions, [self.start.to_lerobot_action()])
        self.assertEqual(robot.disconnect_count, 1)

    def test_final_tracking_error_is_reported(self) -> None:
        robot = FakeFollower(
            observation_for(self.start),
            track_actions=False,
        )
        clock = FakeClock()
        driver = LeRobotArmDriver(
            robot,
            clock=clock,
            sleeper=clock.sleep,
            final_hold_s=0.0,
            final_tracking_tolerance=0.1,
        )

        report = driver.execute(
            self.plan,
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        self.assertFalse(report.completed)
        self.assertIn("did not reach", report.message)
        self.assertEqual(robot.disconnect_count, 1)

    def test_camera_gate_rejects_large_wrist_motion_before_connecting(self) -> None:
        unsafe_plan = plan(
            self.start,
            sample(0.1, wrist_flex=1.1),
        )
        robot = FakeFollower(observation_for(self.start))
        driver = LeRobotArmDriver(robot, final_hold_s=0.0)

        with self.assertRaisesRegex(ValueError, "wrist-camera safety"):
            driver.execute(unsafe_plan, confirmed=True)

        self.assertFalse(robot.connect_calls)
        self.assertFalse(robot.actions)

    def test_localized_camera_gate_allows_large_motion_away_from_contact(
        self,
    ) -> None:
        kinematics = FakeCameraKinematics()
        boundary = WristCameraSafetyBoundary.from_contact_pose(
            kinematics,  # type: ignore[arg-type]
            {
                **self.start.joint_positions_deg,
                "gripper": self.start.gripper_position,
            },
            position_radius_m=0.02,
        )
        safe_finish = sample(
            0.1,
            shoulder_pan=45.0,
            shoulder_lift=-47.0,
            elbow_flex=40.0,
            wrist_flex=-1.0,
            wrist_roll=90.0,
            gripper=40.0,
        )
        safe_plan = plan(self.start, safe_finish)
        robot = FakeFollower(observation_for(self.start))
        clock = FakeClock()
        driver = LeRobotArmDriver(
            robot,
            clock=clock,
            sleeper=clock.sleep,
            camera_safety_boundary=boundary,
            camera_kinematics=kinematics,  # type: ignore[arg-type]
            final_hold_s=0.0,
        )

        report = driver.execute(
            safe_plan,
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        self.assertTrue(report.completed)
        self.assertEqual(len(robot.actions), 2)
        self.assertEqual(
            report.metadata["camera_safety_gate"],
            "localized_base_joint_relative_contact_boundary",
        )

    def test_localized_camera_gate_rejects_near_more_downward_pose(
        self,
    ) -> None:
        kinematics = FakeCameraKinematics()
        boundary = WristCameraSafetyBoundary.from_contact_pose(
            kinematics,  # type: ignore[arg-type]
            {
                **self.start.joint_positions_deg,
                "gripper": self.start.gripper_position,
            },
            position_radius_m=0.02,
        )
        unsafe_plan = plan(
            self.start,
            sample(0.1, wrist_flex=1.0),
        )
        robot = FakeFollower(observation_for(self.start))
        driver = LeRobotArmDriver(
            robot,
            camera_safety_boundary=boundary,
            camera_kinematics=kinematics,  # type: ignore[arg-type]
            final_hold_s=0.0,
        )

        with self.assertRaisesRegex(
            ValueError,
            "camera/base-joint hazard",
        ):
            driver.execute(
                unsafe_plan,
                confirmed=True,
                camera_clearance_confirmed=True,
            )

        self.assertFalse(robot.connect_calls)
        self.assertFalse(robot.actions)

    def test_confirmation_hook_can_approve(self) -> None:
        robot = FakeFollower(observation_for(self.start))
        noop_plan = plan(self.start)
        driver = LeRobotArmDriver(
            robot,
            confirmation_hook=lambda candidate: candidate is noop_plan,
            camera_mounted=False,
            final_hold_s=0.0,
        )

        report = driver.execute(noop_plan)

        self.assertTrue(report.completed)
        self.assertEqual(report.samples_commanded, 0)
        self.assertFalse(robot.actions)

    def test_mounted_camera_requires_clearance_even_for_connection(self) -> None:
        robot = FakeFollower(observation_for(self.start))
        driver = LeRobotArmDriver(robot, final_hold_s=0.0)

        with self.assertRaisesRegex(
            PermissionError, "camera_clearance_confirmed"
        ):
            driver.execute(self.plan, confirmed=True)

        self.assertFalse(robot.connect_calls)

    def test_measured_locked_joint_mismatch_sends_no_action(self) -> None:
        noop_plan = plan(self.start)
        measured = observation_for(self.start)
        measured["wrist_roll.pos"] = 0.2
        robot = FakeFollower(measured)
        driver = LeRobotArmDriver(robot, final_hold_s=0.0)

        report = driver.execute(
            noop_plan,
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        self.assertFalse(report.completed)
        self.assertIn("after measuring the arm", report.message)
        self.assertFalse(robot.actions)
        self.assertEqual(robot.disconnect_count, 1)

    def test_noop_with_small_start_difference_sends_zero_actions(self) -> None:
        noop_plan = plan(self.start)
        measured = observation_for(self.start)
        measured["shoulder_pan.pos"] = 0.1
        robot = FakeFollower(measured)
        driver = LeRobotArmDriver(robot, final_hold_s=0.0)

        report = driver.execute(
            noop_plan,
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        self.assertTrue(report.completed)
        self.assertEqual(report.samples_commanded, 0)
        self.assertFalse(robot.actions)
        self.assertEqual(
            report.final_joint_positions_deg["shoulder_pan"],
            0.1,
        )

    def test_runtime_camera_envelope_drift_aborts_before_next_send(self) -> None:
        class DriftingFollower(FakeFollower):
            def __init__(self, initial_observation: dict[str, float]) -> None:
                super().__init__(initial_observation)
                self.read_count = 0

            def get_observation(self) -> dict[str, float]:
                self.read_count += 1
                result = super().get_observation()
                if self.read_count >= 2:
                    result["shoulder_pan.pos"] = 1.2
                return result

        robot = DriftingFollower(observation_for(self.start))
        clock = FakeClock()
        driver = LeRobotArmDriver(
            robot,
            clock=clock,
            sleeper=clock.sleep,
            final_hold_s=0.0,
        )

        report = driver.execute(
            self.plan,
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        self.assertFalse(report.completed)
        self.assertIn("wrist-camera envelope", report.message)
        self.assertEqual(robot.actions, [self.start.to_lerobot_action()])

    def test_slow_commands_shift_future_deadlines_without_catchup(self) -> None:
        clock = FakeClock()

        class SlowFollower(FakeFollower):
            def __init__(self, initial_observation: dict[str, float]) -> None:
                super().__init__(initial_observation)
                self.command_times: list[float] = []

            def send_action(
                self,
                action: dict[str, float],
            ) -> dict[str, float]:
                clock.sleep(0.08)
                result = super().send_action(action)
                self.command_times.append(clock())
                return result

        middle = sample(
            0.1,
            shoulder_pan=0.4,
            shoulder_lift=-49.6,
            elbow_flex=64.6,
            wrist_flex=0.4,
        )
        finish = sample(
            0.2,
            shoulder_pan=0.8,
            shoulder_lift=-49.2,
            elbow_flex=64.2,
            wrist_flex=0.8,
        )
        robot = SlowFollower(observation_for(self.start))
        driver = LeRobotArmDriver(
            robot,
            clock=clock,
            sleeper=clock.sleep,
            final_hold_s=0.0,
        )

        report = driver.execute(
            plan(self.start, middle, finish),
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        self.assertTrue(report.completed)
        intervals = [
            right - left
            for left, right in zip(
                robot.command_times,
                robot.command_times[1:],
            )
        ]
        self.assertTrue(
            all(interval >= 0.1 - 1e-9 for interval in intervals)
        )

    def test_direct_connect_requires_confirmation(self) -> None:
        robot = FakeFollower(observation_for(self.start))
        driver = LeRobotArmDriver(robot, final_hold_s=0.0)

        with self.assertRaisesRegex(PermissionError, "confirmed=True"):
            driver.connect()

        self.assertFalse(robot.connect_calls)

    def test_nonfinite_hardware_safety_parameter_is_rejected(self) -> None:
        robot = FakeFollower(observation_for(self.start))
        with self.assertRaisesRegex(ValueError, "finite"):
            LeRobotArmDriver(
                robot,
                camera_gate_tolerance=float("nan"),
            )

    def test_preconnected_validation_failure_disconnects(self) -> None:
        robot = FakeFollower(observation_for(self.start))
        driver = LeRobotArmDriver(robot, final_hold_s=0.0)
        driver.connect(
            confirmed=True,
            camera_clearance_confirmed=True,
        )

        with self.assertRaises(PermissionError):
            driver.execute(self.plan)

        self.assertFalse(robot.is_connected)
        self.assertEqual(robot.disconnect_count, 1)

    def test_from_port_normalizes_integer_relative_limit_for_lerobot_06(
        self,
    ) -> None:
        class Config:
            def __init__(self, **kwargs) -> None:
                self.__dict__.update(kwargs)

        class Follower:
            def __init__(self, config) -> None:
                self.config = config

        with patch(
            "so101_motion.drivers.lerobot._import_lerobot_follower",
            return_value=(Follower, Config),
        ):
            driver = LeRobotArmDriver.from_port(
                port="/dev/null",
                robot_id="test",
                calibration_dir=".",
                max_relative_target_deg=1,  # type: ignore[arg-type]
            )

        self.assertIsInstance(
            driver.robot.config.max_relative_target,
            float,
        )
        self.assertEqual(driver.robot.config.max_relative_target, 1.0)

    def test_confirmed_connect_then_read_uses_official_observation(self) -> None:
        robot = FakeFollower(observation_for(self.start))
        driver = LeRobotArmDriver(robot, final_hold_s=0.0)

        driver.connect(
            confirmed=True,
            camera_clearance_confirmed=True,
        )
        measured = driver.read_joint_positions()
        driver.disconnect()

        self.assertEqual(robot.connect_calls, [False])
        self.assertEqual(measured["shoulder_lift"], -50.0)
        self.assertEqual(measured["gripper"], 25.0)
        self.assertEqual(robot.disconnect_count, 1)


class FakeMuJoCo:
    def __init__(self) -> None:
        self.steps = 0
        self.forward_calls = 0
        self.forward_qpos: list[float] | None = None

    def mj_step(self, model, data) -> None:
        self.steps += 1
        data.qpos[:] = data.ctrl
        data.time += model.opt.timestep

    def mj_forward(self, model, data) -> None:
        self.forward_calls += 1
        self.forward_qpos = list(data.qpos)


class FakeViewer:
    def __init__(self, *, running_checks: int) -> None:
        self.running_checks = running_checks
        self.is_running_calls = 0
        self.sync_calls = 0

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        return None

    def is_running(self) -> bool:
        self.is_running_calls += 1
        return self.is_running_calls <= self.running_checks

    def sync(self) -> None:
        self.sync_calls += 1


class MuJoCoArmDriverTests(unittest.TestCase):
    def test_rejects_nonfinite_execution_tolerance(self) -> None:
        model = SimpleNamespace(
            opt=SimpleNamespace(timestep=0.01),
            actuator_ctrlrange=[
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-3.0, 3.0],
                [-0.2, 1.8],
            ],
            actuator_trnid=[[index, 0] for index in range(6)],
            jnt_qposadr=list(range(6)),
            jnt_dofadr=list(range(6)),
        )
        data = SimpleNamespace(
            ctrl=[0.0] * 6,
            qpos=[0.0] * 6,
            qvel=[0.0] * 6,
            time=0.0,
        )
        driver = MuJoCoArmDriver(
            model=model,
            data=data,
            mujoco_module=FakeMuJoCo(),
            actuator_ids={
                name: index for index, name in enumerate(ALL_JOINT_NAMES)
            },
        )

        with self.assertRaisesRegex(ValueError, "finite"):
            driver.execute(
                plan(sample(0.0)),
                final_settle_s=float("inf"),
            )

    def test_initializes_start_once_then_dynamically_steps_controls(self) -> None:
        start = sample(0.0, gripper=0.0)
        finish = sample(
            0.02,
            shoulder_pan=8.0,
            shoulder_lift=-42.0,
            elbow_flex=57.0,
            wrist_flex=4.0,
            wrist_roll=-4.0,
            gripper=100.0,
        )
        motion_plan = plan(start, finish)
        model = SimpleNamespace(
            opt=SimpleNamespace(timestep=0.01),
            actuator_ctrlrange=[
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-3.0, 3.0],
                [-0.2, 1.8],
            ],
            actuator_trnid=[[index, 0] for index in range(6)],
            jnt_qposadr=list(range(6)),
            jnt_dofadr=list(range(6)),
        )
        data = SimpleNamespace(
            ctrl=[0.0] * 6,
            qpos=[99.0] * 6,
            qvel=[99.0] * 6,
            time=0.0,
        )
        fake_mujoco = FakeMuJoCo()
        actuator_ids = {
            name: index for index, name in enumerate(ALL_JOINT_NAMES)
        }
        driver = MuJoCoArmDriver(
            model=model,
            data=data,
            mujoco_module=fake_mujoco,
            actuator_ids=actuator_ids,
        )

        report = driver.execute(
            motion_plan,
            realtime=False,
            final_settle_s=0.01,
        )

        self.assertTrue(report.completed)
        self.assertEqual(report.backend, "mujoco")
        self.assertEqual(report.samples_commanded, 2)
        self.assertGreaterEqual(fake_mujoco.steps, 3)
        self.assertEqual(fake_mujoco.forward_calls, 1)
        self.assertAlmostEqual(
            fake_mujoco.forward_qpos[1], math.radians(-50.0)
        )
        self.assertTrue(all(value == 0.0 for value in data.qvel))
        self.assertAlmostEqual(data.ctrl[0], math.radians(8.0))
        self.assertAlmostEqual(data.ctrl[3], math.radians(4.0))
        self.assertAlmostEqual(data.ctrl[5], 1.8)
        self.assertEqual(report.final_gripper_position, 100.0)

    def test_viewer_holds_final_pose_until_window_closes(self) -> None:
        motion_plan = plan(sample(0.0))
        model = SimpleNamespace(
            opt=SimpleNamespace(timestep=0.01),
            actuator_ctrlrange=[
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-3.0, 3.0],
                [-0.2, 1.8],
            ],
            actuator_trnid=[[index, 0] for index in range(6)],
            jnt_qposadr=list(range(6)),
            jnt_dofadr=list(range(6)),
        )
        data = SimpleNamespace(
            ctrl=[0.0] * 6,
            qpos=[0.0] * 6,
            qvel=[0.0] * 6,
            time=0.0,
        )
        fake_viewer = FakeViewer(running_checks=2)
        clock = FakeClock()
        driver = MuJoCoArmDriver(
            model=model,
            data=data,
            mujoco_module=FakeMuJoCo(),
            actuator_ids={
                name: index for index, name in enumerate(ALL_JOINT_NAMES)
            },
            sleeper=clock.sleep,
        )

        with patch.object(
            driver,
            "_viewer_context",
            return_value=fake_viewer,
        ):
            report = driver.execute(
                motion_plan,
                viewer=True,
                viewer_hold_s=None,
                final_settle_s=0.0,
            )

        self.assertTrue(report.completed)
        self.assertEqual(fake_viewer.is_running_calls, 3)
        self.assertEqual(fake_viewer.sync_calls, 2)
        self.assertEqual(clock.sleeps, [1.0 / 60.0])
        self.assertIsNone(report.metadata["viewer_hold_s"])

    def test_rejects_joint_target_outside_actuator_range(self) -> None:
        motion_plan = plan(
            sample(0.0),
            sample(0.1, shoulder_pan=90.0),
        )
        model = SimpleNamespace(
            opt=SimpleNamespace(timestep=0.01),
            actuator_ctrlrange=[
                [-1.0, 1.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-3.0, 3.0],
                [-0.2, 1.8],
            ],
            actuator_trnid=[[index, 0] for index in range(6)],
            jnt_qposadr=list(range(6)),
            jnt_dofadr=list(range(6)),
        )
        data = SimpleNamespace(
            ctrl=[0.0] * 6,
            qpos=[0.0] * 6,
            qvel=[0.0] * 6,
            time=0.0,
        )
        driver = MuJoCoArmDriver(
            model=model,
            data=data,
            mujoco_module=FakeMuJoCo(),
            actuator_ids={
                name: index for index, name in enumerate(ALL_JOINT_NAMES)
            },
        )

        with self.assertRaisesRegex(ValueError, "actuator range"):
            driver.execute(motion_plan)

    def test_rejects_existing_simulation_start_mismatch_when_not_reset(self) -> None:
        motion_plan = plan(sample(0.0))
        model = SimpleNamespace(
            opt=SimpleNamespace(timestep=0.01),
            actuator_ctrlrange=[
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-3.0, 3.0],
                [-0.2, 1.8],
            ],
            actuator_trnid=[[index, 0] for index in range(6)],
            jnt_qposadr=list(range(6)),
            jnt_dofadr=list(range(6)),
        )
        data = SimpleNamespace(
            ctrl=[0.0] * 6,
            qpos=[0.0] * 6,
            qvel=[0.0] * 6,
            time=0.0,
        )
        driver = MuJoCoArmDriver(
            model=model,
            data=data,
            mujoco_module=FakeMuJoCo(),
            actuator_ids={
                name: index for index, name in enumerate(ALL_JOINT_NAMES)
            },
        )

        with self.assertRaisesRegex(ValueError, "does not match"):
            driver.execute(
                motion_plan,
                reset_to_plan_start=False,
                final_settle_s=0.0,
            )

    def test_reports_simulation_final_tracking_error(self) -> None:
        class NonTrackingMuJoCo(FakeMuJoCo):
            def mj_step(self, model, data) -> None:
                self.steps += 1
                data.time += model.opt.timestep

        start = sample(0.0, gripper=0.0)
        finish = sample(0.02, shoulder_pan=8.0, gripper=100.0)
        motion_plan = plan(start, finish)
        model = SimpleNamespace(
            opt=SimpleNamespace(timestep=0.01),
            actuator_ctrlrange=[
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-2.0, 2.0],
                [-3.0, 3.0],
                [-0.2, 1.8],
            ],
            actuator_trnid=[[index, 0] for index in range(6)],
            jnt_qposadr=list(range(6)),
            jnt_dofadr=list(range(6)),
        )
        data = SimpleNamespace(
            ctrl=[0.0] * 6,
            qpos=[0.0] * 6,
            qvel=[0.0] * 6,
            time=0.0,
        )
        driver = MuJoCoArmDriver(
            model=model,
            data=data,
            mujoco_module=NonTrackingMuJoCo(),
            actuator_ids={
                name: index for index, name in enumerate(ALL_JOINT_NAMES)
            },
        )

        report = driver.execute(
            motion_plan,
            final_settle_s=0.0,
            final_tracking_tolerance=0.1,
        )

        self.assertFalse(report.completed)
        self.assertIn("did not reach", report.message)
        self.assertIn("shoulder_pan", report.metadata["tracking_errors"])


if __name__ == "__main__":
    unittest.main()
