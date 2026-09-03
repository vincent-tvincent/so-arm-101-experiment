from __future__ import annotations

import math
import importlib.util
import threading
import time
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

from so101_motion.interactive import (
    BrowserInputRouter,
    DiscreteEvent,
    InputRouterConfig,
    InteractiveController,
    JawTargetIntegrator,
    JogProfileName,
    JointChordLimiter,
    LatestOnlyIKWorker,
    MotionLease,
    MotionLeaseError,
    OrientationMode,
    PersistentMuJoCoSession,
    ReasonCode,
    ResolvedPose,
    SemanticIKResolver,
    camera_plane_error_rad,
    camera_plane_rotation,
    gripper_to_tool_rotation,
    semantic_from_tool_rotation,
    tool_rotation_from_semantic,
    tool_to_gripper_rotation,
)
from so101_motion.interactive.models import InteractiveTarget
from so101_motion.interactive.physical_runtime import (
    WRIST_VIEW_MAX_ACCELERATION_DEG_S2,
    WRIST_VIEW_MAX_SPEED_DEG_S,
    _install_minimum_single_motor_retries,
    make_official_follower_factory,
)
from so101_motion.interactive.leader_control import (
    LeaderArmReader,
    arm_pose_skeleton,
    leader_alignment_errors,
    leader_is_aligned,
    normalized_leader_pose,
)
from so101_motion.interactive.transitions import (
    ActiveTransition,
    bounded_transition_return,
    home_wrist_roll_reference_deg,
    plan_joint_pose_transition,
    plan_preset_transition,
    plan_wrist_roll_transition,
    transition_rejection_reason,
)
from so101_motion.interactive.artifacts import PresetArtifact
from so101_motion.models import ARM_JOINT_NAMES, MotionLimits


ARM_ZERO = {name: 0.0 for name in ARM_JOINT_NAMES}


class InstalledLeRobotCompatibilityTests(unittest.TestCase):
    def test_feetech_extra_runtime_is_importable(self) -> None:
        import scservo_sdk  # noqa: F401
        from lerobot.motors.feetech import FeetechMotorsBus

        self.assertEqual(FeetechMotorsBus.__name__, "FeetechMotorsBus")

    def test_motor_retry_wrapper_covers_group_reads(self) -> None:
        calls = []

        class Bus:
            def read(self, data_name, motor, *, normalize=True, num_retry=0):
                return None

            def write(self, data_name, motor, value, *, normalize=True, num_retry=0):
                return None

            def sync_read(self, data_name, motors=None, *, normalize=True, num_retry=0):
                calls.append(num_retry)
                return {}

        bus = Bus()
        _install_minimum_single_motor_retries(bus, 3)
        bus.sync_read("Present_Position")
        self.assertEqual(calls, [3])

    def test_dual_camera_factory_uses_public_lerobot_06_exports(self) -> None:
        factory = make_official_follower_factory(
            port="/dev/null",
            robot_id="import-check-only",
            calibration_dir=Path("/tmp/nonexistent-calibration"),
            camera_indices={"global": 0, "wrist": 1},
        )
        robot = factory()
        self.assertEqual(robot.cameras["global"].config.fps, 30)
        self.assertEqual(robot.cameras["wrist"].config.fps, 30)
        self.assertEqual(robot.bus.so101_minimum_single_motor_retries, 3)
        self.assertIsNone(robot.config.max_relative_target)
        self.assertEqual(
            (
                robot.cameras["global"].config.width,
                robot.cameras["global"].config.height,
            ),
            (1280, 720),
        )
        self.assertEqual(
            (
                robot.cameras["wrist"].config.width,
                robot.cameras["wrist"].config.height,
            ),
            (640, 480),
        )


class MutableClock:
    def __init__(self, now_ns: int = 1_000_000_000) -> None:
        self.now_ns = now_ns

    def __call__(self) -> int:
        return self.now_ns


class InputRouterTests(unittest.TestCase):
    def setUp(self) -> None:
        self.clock = MutableClock()
        self.router = BrowserInputRouter(
            InputRouterConfig(require_deadman=True),
            clock_ns=self.clock,
        )
        self.assertTrue(
            self.router.heartbeat(sequence=0, focus=True, visible=True)
        )

    def test_optional_deadman_and_shift_boost_with_diagonal_normalization(self) -> None:
        self.router.key_down("KeyK", sequence=1)
        self.router.key_down("KeyH", sequence=2)
        self.router.key_down("KeyD", sequence=3)
        no_deadman = self.router.build_intent()
        self.assertEqual(no_deadman.translation_velocity_W_m_s, (0.0, 0.0, 0.0))

        self.router.key_down("ShiftLeft", sequence=4)
        intent = self.router.build_intent()
        self.assertTrue(intent.deadman_active)
        self.assertEqual(intent.profile, JogProfileName.MAXIMUM)
        self.assertAlmostEqual(
            np.linalg.norm(intent.translation_velocity_W_m_s), 0.160, places=12
        )
        self.assertGreater(intent.translation_velocity_W_m_s[0], 0.0)
        self.assertGreater(intent.translation_velocity_W_m_s[1], 0.0)
        self.assertGreater(intent.translation_velocity_W_m_s[2], 0.0)

    def test_continuous_motion_can_be_configured_without_deadman(self) -> None:
        router = BrowserInputRouter(clock_ns=self.clock)
        router.heartbeat(sequence=0, focus=True, visible=True)
        router.key_down("KeyK", sequence=1)

        intent = router.build_intent()

        self.assertFalse(intent.deadman_active)
        self.assertEqual(intent.profile, JogProfileName.COARSE)
        self.assertGreater(intent.translation_velocity_W_m_s[0], 0.0)

    def test_shift_temporarily_uses_maximum_profile_then_restores_selection(self) -> None:
        router = BrowserInputRouter(clock_ns=self.clock)
        router.heartbeat(sequence=0, focus=True, visible=True)
        router.key_down("Digit1", sequence=1)
        router.key_down("KeyK", sequence=2)
        fine = router.build_intent()

        router.key_down("ShiftLeft", sequence=3)
        boosted = router.build_intent()

        router.key_up("ShiftLeft", sequence=4)
        restored = router.build_intent()

        self.assertEqual(router.selected_profile, JogProfileName.FINE)
        self.assertEqual(fine.profile, JogProfileName.FINE)
        self.assertEqual(boosted.profile, JogProfileName.MAXIMUM)
        self.assertGreater(
            boosted.translation_velocity_W_m_s[0],
            fine.translation_velocity_W_m_s[0],
        )
        self.assertEqual(restored.profile, JogProfileName.FINE)
        self.assertEqual(
            restored.translation_velocity_W_m_s,
            fine.translation_velocity_W_m_s,
        )

    def test_p_and_o_are_one_shot_control_source_events(self) -> None:
        router = BrowserInputRouter(clock_ns=self.clock)
        router.heartbeat(sequence=0, focus=True, visible=True)
        router.key_down("KeyP", sequence=1)
        router.key_down("KeyO", sequence=2)
        first = router.build_intent()
        second = router.build_intent()

        self.assertEqual(
            first.discrete_events,
            (
                DiscreteEvent.TOGGLE_CONTROL_SOURCE,
                DiscreteEvent.TOGGLE_GRIPPER_CLUTCH,
            ),
        )
        self.assertEqual(second.discrete_events, ())

    def test_vim_x_z_and_brackets_use_the_requested_directions(self) -> None:
        self.router.key_down("ShiftLeft", sequence=1)
        self.router.key_down("KeyJ", sequence=2)
        self.router.key_down("BracketLeft", sequence=3)
        first = self.router.build_intent()
        self.assertLess(first.translation_velocity_W_m_s[0], 0.0)
        self.assertGreater(first.jaw_velocity_units_s, 0.0)

        self.router.key_up("KeyJ", sequence=4)
        self.router.key_up("BracketLeft", sequence=5)
        self.router.key_down("KeyK", sequence=6)
        self.router.key_down("BracketRight", sequence=7)
        second = self.router.build_intent()
        self.assertGreater(second.translation_velocity_W_m_s[0], 0.0)
        self.assertLess(second.jaw_velocity_units_s, 0.0)

    def test_d_and_f_move_z_up_and_down(self) -> None:
        self.router.key_down("ShiftLeft", sequence=1)
        self.router.key_down("KeyD", sequence=2)
        up = self.router.build_intent()
        self.assertGreater(up.translation_velocity_W_m_s[2], 0.0)

        self.router.key_up("KeyD", sequence=3)
        self.router.key_down("KeyF", sequence=4)
        down = self.router.build_intent()
        self.assertLess(down.translation_velocity_W_m_s[2], 0.0)

    def test_orientation_signs_and_profile_keys(self) -> None:
        router = BrowserInputRouter(clock_ns=self.clock)
        router.heartbeat(sequence=0, focus=True, visible=True)
        router.key_down("Digit1", sequence=1)
        router.key_down("KeyU", sequence=2)
        router.key_down("KeyS", sequence=3)
        intent = router.build_intent()
        self.assertEqual(router.selected_profile, JogProfileName.FINE)
        self.assertEqual(intent.profile, JogProfileName.FINE)
        self.assertAlmostEqual(intent.elevation_rate_rad_s, math.radians(10.0))
        self.assertAlmostEqual(intent.tool_roll_rate_rad_s, math.radians(10.0))

        router.key_up("KeyU", sequence=4)
        router.key_up("KeyS", sequence=5)
        router.key_down("KeyI", sequence=6)
        router.key_down("KeyG", sequence=7)
        reversed_intent = router.build_intent()
        self.assertAlmostEqual(
            reversed_intent.elevation_rate_rad_s, -math.radians(10.0)
        )
        self.assertAlmostEqual(
            reversed_intent.tool_roll_rate_rad_s, -math.radians(10.0)
        )

    def test_speed_keys_four_and_five_select_faster_profiles(self) -> None:
        router = BrowserInputRouter(clock_ns=self.clock)
        router.heartbeat(sequence=0, focus=True, visible=True)
        router.key_down("Digit4", sequence=1)
        router.key_down("KeyK", sequence=2)
        fast = router.build_intent()
        router.key_up("Digit4", sequence=3)
        router.key_down("Digit5", sequence=4)
        maximum = router.build_intent()

        self.assertEqual(fast.profile, JogProfileName.FAST)
        self.assertAlmostEqual(fast.translation_velocity_W_m_s[0], 0.120)
        self.assertEqual(maximum.profile, JogProfileName.MAXIMUM)
        self.assertAlmostEqual(maximum.translation_velocity_W_m_s[0], 0.160)

    def test_edge_events_ignore_repeat_and_ctrl_shortcuts(self) -> None:
        self.router.key_down("Tab", sequence=1)
        self.router.key_down("Tab", sequence=2)
        first = self.router.build_intent()
        second = self.router.build_intent()
        self.assertEqual(first.discrete_events, (DiscreteEvent.TOGGLE_POSITION_ONLY,))
        self.assertEqual(second.discrete_events, ())

        self.router.key_down("Space", sequence=3)
        partial_home = self.router.build_intent()
        self.assertIn(
            DiscreteEvent.REQUEST_HOME_PRESERVE_WRIST,
            partial_home.discrete_events,
        )
        self.router.key_up("Space", sequence=4)
        self.router.key_down("KeyN", sequence=5)
        full_home = self.router.build_intent()
        self.assertIn(DiscreteEvent.REQUEST_HOME, full_home.discrete_events)
        self.router.key_up("KeyN", sequence=6)
        self.router.key_down("KeyM", sequence=7)
        fold = self.router.build_intent()
        self.assertIn(DiscreteEvent.REQUEST_FOLD, fold.discrete_events)

    def test_three_wrist_view_shortcuts_are_edge_triggered(self) -> None:
        cases = (
            ("KeyR", DiscreteEvent.WRIST_ROLL_REFERENCE_MINUS_90),
            ("KeyE", DiscreteEvent.WRIST_ROLL_REFERENCE_PLUS_90),
            ("KeyT", DiscreteEvent.WRIST_ROLL_REFERENCE),
        )
        sequence = 1
        for code, expected in cases:
            self.router.key_down(code, sequence=sequence)
            sequence += 1
            self.assertEqual(
                self.router.build_intent().discrete_events,
                (expected,),
            )
            self.router.key_up(code, sequence=sequence)
            sequence += 1

    def test_ui_can_queue_one_discrete_event(self) -> None:
        self.router.queue_event(DiscreteEvent.REQUEST_HOME)
        intent = self.router.build_intent()
        self.assertEqual(intent.discrete_events, (DiscreteEvent.REQUEST_HOME,))
        self.assertEqual(self.router.build_intent().discrete_events, ())
    def test_focus_loss_and_stale_heartbeat_clear_held_keys(self) -> None:
        self.router.key_down("ShiftLeft", sequence=1)
        self.router.key_down("KeyK", sequence=2)
        self.clock.now_ns += 300_000_000
        stale = self.router.build_intent()
        self.assertFalse(stale.input_fresh)
        self.assertEqual(stale.held_codes, ())
        self.assertEqual(stale.translation_velocity_W_m_s, (0.0, 0.0, 0.0))

    def test_quick_deadman_chord_produces_exactly_one_motion_tick(self) -> None:
        self.router.key_down("ShiftLeft", sequence=1)
        self.router.key_down("KeyJ", sequence=2)
        self.router.key_up("KeyJ", sequence=3)
        self.router.key_up("ShiftLeft", sequence=4)

        tap = self.router.build_intent()
        self.assertFalse(tap.deadman_active)
        self.assertLess(tap.translation_velocity_W_m_s[0], 0.0)
        self.assertEqual(
            self.router.build_intent().translation_velocity_W_m_s,
            (0.0, 0.0, 0.0),
        )

    def test_out_of_order_client_sequence_is_rejected(self) -> None:
        self.assertTrue(self.router.key_down("KeyK", sequence=1))
        self.assertFalse(self.router.key_up("KeyK", sequence=1))
        self.assertIn("KeyK", self.router.held_codes)

    def test_new_control_client_resets_sequence_and_keys(self) -> None:
        self.router.key_down("KeyK", sequence=1)
        self.router.reset_client()
        self.assertEqual(self.router.held_codes, ())
        self.assertTrue(
            self.router.heartbeat(sequence=0, focus=True, visible=True)
        )

    def test_control_frame_yaw_rotates_only_xy(self) -> None:
        router = BrowserInputRouter(
            InputRouterConfig(control_frame_yaw_rad=math.pi / 2.0),
            clock_ns=self.clock,
        )
        router.heartbeat(sequence=0, focus=True, visible=True)
        router.key_down("ShiftLeft", sequence=1)
        router.key_down("KeyK", sequence=2)
        intent = router.build_intent()
        self.assertAlmostEqual(intent.translation_velocity_W_m_s[0], 0.0, places=12)
        self.assertGreater(intent.translation_velocity_W_m_s[1], 0.0)


class LeaderControlTests(unittest.TestCase):
    def test_fk_skeleton_contains_arm_chain_and_visible_jaw_motion(self) -> None:
        from so101_motion import SO101MotionPlanner

        workspace = Path(__file__).resolve().parents[2]
        planner = SO101MotionPlanner(
            workspace / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf"
        )
        pose = {**ARM_ZERO, "shoulder_lift": -50.0, "elbow_flex": 65.0, "gripper": 0.0}
        closed = arm_pose_skeleton(planner, pose)
        opened = arm_pose_skeleton(planner, {**pose, "gripper": 100.0})

        self.assertIn(["base", "shoulder"], closed["segments"])
        self.assertEqual(closed["joint_points"]["wrist_roll"], "gripper_root")
        self.assertEqual(closed["joint_points"]["gripper"], "gripper_hinge")
        self.assertEqual(closed["vector_points"]["gripper"], "moving_jaw")
        self.assertEqual(
            set(closed["helper_points"]), {"base", "fixed_jaw", "moving_jaw"}
        )
        self.assertEqual(len(set(closed["joint_points"].values())), 6)
        self.assertIn(["gripper_root", "fixed_jaw"], closed["segments"])
        self.assertTrue(all(
            np.all(np.isfinite(point)) for point in closed["points"].values()
        ))
        self.assertFalse(np.allclose(
            closed["points"]["moving_jaw"], opened["points"]["moving_jaw"]
        ))
        self.assertTrue(np.allclose(
            closed["points"]["fixed_jaw"], opened["points"]["fixed_jaw"]
        ))

    def test_official_action_normalization_and_pickup_tolerance(self) -> None:
        action = {
            f"{name}.pos": float(index)
            for index, name in enumerate((*ARM_ZERO, "gripper"))
        }
        pose = normalized_leader_pose(action)
        follower = dict(pose)
        follower["shoulder_lift"] += 4.0
        follower["gripper"] += 7.0
        errors = leader_alignment_errors(pose, follower, include_gripper=True)
        self.assertTrue(
            leader_is_aligned(
                errors, arm_tolerance_deg=5.0, gripper_tolerance_units=8.0
            )
        )
        follower["shoulder_lift"] += 2.0
        errors = leader_alignment_errors(pose, follower, include_gripper=True)
        self.assertFalse(
            leader_is_aligned(
                errors, arm_tolerance_deg=5.0, gripper_tolerance_units=8.0
            )
        )

    def test_leader_reader_uses_official_get_action_and_disconnect(self) -> None:
        calls = []

        class FakeLeader:
            def connect(self, calibrate=True):
                calls.append(("connect", calibrate))

            def get_action(self):
                calls.append(("get_action",))
                return {f"{name}.pos": 1.0 for name in (*ARM_ZERO, "gripper")}

            def disconnect(self):
                calls.append(("disconnect",))

        reader = LeaderArmReader(FakeLeader)
        reader.connect()
        self.assertEqual(reader.read_pose()["wrist_roll"], 1.0)
        time.sleep(0.025)
        stats = reader.polling_stats()
        reader.close()
        self.assertEqual(calls[0], ("connect", False))
        self.assertEqual(calls[-1], ("disconnect",))
        self.assertGreaterEqual(calls.count(("get_action",)), 3)
        self.assertEqual(stats["target_hz"], 260.0)
        self.assertGreater(stats["actual_hz"], 100.0)

    def test_leader_reader_rejects_polling_below_240_hz(self) -> None:
        with self.assertRaisesRegex(ValueError, "at least 240 Hz"):
            LeaderArmReader(lambda: object(), poll_rate_hz=120.0)


class TransitionDispatchTests(unittest.TestCase):
    def test_sampled_leader_pose_transition_moves_all_joints_and_gripper(self) -> None:
        from so101_motion import SO101MotionPlanner

        workspace = Path(__file__).resolve().parents[2]
        planner = SO101MotionPlanner(
            workspace / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf"
        )
        measured = {
            **ARM_ZERO,
            "shoulder_lift": -50.0,
            "elbow_flex": 65.0,
            "gripper": 10.0,
        }
        leader = {
            **measured,
            "shoulder_pan": 8.0,
            "shoulder_lift": -42.0,
            "elbow_flex": 57.0,
            "wrist_flex": 8.0,
            "wrist_roll": 8.0,
            "gripper": 30.0,
        }
        checked = []
        plan = plan_joint_pose_transition(
            planner,
            measured,
            leader,
            MotionLimits(
                control_rate_hz=20.0,
                max_joint_speed_deg_s=120.0,
                max_joint_acceleration_deg_s2=480.0,
            ),
            name="leader-pose",
            segment_validator=lambda start, end: checked.append((dict(start), dict(end))),
        )

        self.assertEqual(checked[0][1], {name: leader[name] for name in ARM_JOINT_NAMES})
        self.assertEqual(plan.final_sample.gripper_position, 30.0)
        self.assertEqual(dict(plan.final_sample.joint_positions_deg), {
            name: leader[name] for name in ARM_JOINT_NAMES
        })

    def test_camera_view_reference_comes_from_home_not_measured_startup(self) -> None:
        home_pose = {**ARM_ZERO, "wrist_roll": 17.0}
        home = PresetArtifact(
            name="home",
            robot_id="test",
            joint_positions_deg=home_pose,
            gripper_position=None,
            gripper_policy="preserve",
            entry_anchor_deg=ARM_ZERO,
            allowed_entry_region_deg={
                name: (-180.0, 180.0) for name in ARM_JOINT_NAMES
            },
        )

        self.assertEqual(home_wrist_roll_reference_deg({"home": home}), 17.0)

    def test_absolute_wrist_roll_transition_preserves_other_joints(self) -> None:
        from so101_motion import SO101MotionPlanner

        planner = SO101MotionPlanner(
            Path("SO-ARM100/Simulation/SO101/so101_new_calib.urdf").resolve()
        )
        measured = {
            "shoulder_pan": 0.0,
            "shoulder_lift": -50.0,
            "elbow_flex": 65.0,
            "wrist_flex": 0.0,
            "wrist_roll": 12.0,
            "gripper": 3.36,
        }
        limits = MotionLimits(
            control_rate_hz=30.0,
            max_joint_speed_deg_s=10.0,
            max_joint_acceleration_deg_s2=20.0,
        )
        plan = plan_wrist_roll_transition(
            planner,
            measured,
            90.0,
            limits,
        )
        endpoint = plan.samples[-1].joint_positions_deg
        self.assertEqual(endpoint["wrist_roll"], 90.0)
        for sample in plan.samples:
            for name in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex"):
                self.assertEqual(sample.joint_positions_deg[name], measured[name])
            self.assertEqual(sample.gripper_position, measured["gripper"])

        faster_view_plan = plan_wrist_roll_transition(
            planner,
            {**measured, "wrist_roll": 0.0},
            90.0,
            MotionLimits(
                control_rate_hz=30.0,
                max_joint_speed_deg_s=WRIST_VIEW_MAX_SPEED_DEG_S,
                max_joint_acceleration_deg_s2=WRIST_VIEW_MAX_ACCELERATION_DEG_S2,
            ),
        )
        self.assertLess(faster_view_plan.duration_s, 2.1)

        moved_measured = {**measured, "wrist_roll": -35.0}
        repeated = plan_wrist_roll_transition(
            planner,
            moved_measured,
            90.0,
            limits,
        )
        self.assertEqual(repeated.samples[-1].joint_positions_deg["wrist_roll"], 90.0)

        with self.assertRaisesRegex(ValueError, "outside the URDF range"):
            plan_wrist_roll_transition(
                planner,
                measured,
                190.0,
                limits,
            )
        self.assertIs(
            transition_rejection_reason(ValueError("outside the URDF range")),
            ReasonCode.JOINT_LIMIT,
        )

    def test_partial_home_preserves_wrist_roll_and_gripper_for_every_sample(self) -> None:
        from so101_motion import SO101MotionPlanner

        planner = SO101MotionPlanner(
            Path("SO-ARM100/Simulation/SO101/so101_new_calib.urdf").resolve()
        )
        measured = {
            "shoulder_pan": 18.0,
            "shoulder_lift": -30.0,
            "elbow_flex": 40.0,
            "wrist_flex": 20.0,
            "wrist_roll": 37.0,
            "gripper": 24.0,
        }
        home = {
            "shoulder_pan": 0.0,
            "shoulder_lift": -50.0,
            "elbow_flex": 65.0,
            "wrist_flex": 0.0,
            "wrist_roll": 0.0,
        }
        preset = PresetArtifact(
            name="home",
            robot_id="test",
            joint_positions_deg=home,
            gripper_position=3.0,
            gripper_policy="explicit",
            entry_anchor_deg=home,
            allowed_entry_region_deg={name: (-180.0, 180.0) for name in ARM_JOINT_NAMES},
            motion_limits=MotionLimits(
                control_rate_hz=30.0,
                max_joint_speed_deg_s=10.0,
                max_joint_acceleration_deg_s2=20.0,
            ),
        )
        plan = plan_preset_transition(
            planner,
            measured,
            preset,
            preserve_joint_names=("wrist_roll",),
            preserve_gripper=True,
            limits_override=MotionLimits(
                control_rate_hz=30.0,
                max_joint_speed_deg_s=30.0,
                max_joint_acceleration_deg_s2=120.0,
            ),
        )

        for sample in plan.samples:
            self.assertEqual(sample.joint_positions_deg["wrist_roll"], 37.0)
            self.assertEqual(sample.gripper_position, 24.0)
        endpoint = plan.samples[-1].joint_positions_deg
        for name in ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex"):
            self.assertEqual(endpoint[name], home[name])
        slow_plan = plan_preset_transition(
            planner,
            measured,
            preset,
            preserve_joint_names=("wrist_roll",),
            preserve_gripper=True,
        )
        self.assertLess(plan.duration_s, slow_plan.duration_s)

    def test_accepts_quantized_and_clipped_return_on_requested_path(self) -> None:
        effective = {"shoulder_lift": -60.0, "elbow_flex": 95.0}
        accepted = bounded_transition_return(
            {"shoulder_lift.pos": -57.0, "elbow_flex.pos": 94.96},
            {"shoulder_lift.pos": -58.0, "elbow_flex.pos": 94.989},
            effective,
        )
        self.assertEqual(accepted["shoulder_lift.pos"], -58.0)
        self.assertEqual(accepted["elbow_flex.pos"], 94.989)

    def test_rejects_transition_reversal_or_overshoot(self) -> None:
        with self.assertRaisesRegex(ValueError, "outside bounded"):
            bounded_transition_return(
                {"shoulder_lift.pos": -57.0},
                {"shoulder_lift.pos": -60.5},
                {"shoulder_lift": -60.0},
            )

    def test_transition_holds_sample_until_measured_tracking_arrives(self) -> None:
        class Sample:
            def __init__(self, value):
                self.value = value

            def to_lerobot_action(self):
                return {"shoulder_lift.pos": self.value}

        class Plan:
            samples = (Sample(-60.0), Sample(-59.0), Sample(-58.0))

        transition = ActiveTransition(Plan(), "test")
        self.assertEqual(
            transition.next_sparse({"shoulder_lift": -60.0}),
            {"shoulder_lift.pos": -59.0},
        )
        self.assertEqual(
            transition.next_sparse({"shoulder_lift": -62.1}),
            {"shoulder_lift.pos": -58.0},
        )
        self.assertEqual(
            transition.next_sparse({"shoulder_lift": -53.9}),
            {"shoulder_lift.pos": -58.0},
        )
        self.assertFalse(transition.complete)
        self.assertEqual(transition.next_sparse({"shoulder_lift": -54.0}), {})
        self.assertTrue(transition.complete)

    def test_transition_accepts_observed_three_point_four_degree_settling_error(self) -> None:
        class Sample:
            def __init__(self, value):
                self.value = value

            def to_lerobot_action(self):
                return {"elbow_flex.pos": self.value}

        class Plan:
            samples = (Sample(68.4), Sample(65.0))

        transition = ActiveTransition(Plan(), "partial-home")
        self.assertEqual(transition.next_sparse({"elbow_flex": 68.4}), {})
        self.assertTrue(transition.complete)

    def test_transition_logs_endpoint_residual_without_per_tick_spam(self) -> None:
        class Sample:
            def __init__(self, value):
                self.value = value

            def to_lerobot_action(self):
                return {"elbow_flex.pos": self.value}

        class Plan:
            samples = (Sample(68.4), Sample(65.0))

        transition = ActiveTransition(Plan(), "partial-home")
        with self.assertLogs(
            "so101_motion.interactive.transitions", level="INFO"
        ) as first:
            transition.next_sparse(
                {"elbow_flex": 69.1}, arrival_tolerance_deg=4.0
            )
        self.assertIn("transition_endpoint_wait", first.output[0])
        self.assertIn("elbow_flex measured=69.100", first.output[0])
        self.assertIn("error=+4.100", first.output[0])

        with self.assertNoLogs(
            "so101_motion.interactive.transitions", level="INFO"
        ):
            for _ in range(18):
                transition.next_sparse(
                    {"elbow_flex": 69.1}, arrival_tolerance_deg=4.0
                )

        with self.assertLogs(
            "so101_motion.interactive.transitions", level="WARNING"
        ) as repeated:
            transition.next_sparse(
                {"elbow_flex": 69.1}, arrival_tolerance_deg=4.0
            )
        self.assertIn("attempt=20", repeated.output[0])

        with self.assertLogs(
            "so101_motion.interactive.transitions", level="INFO"
        ) as completed:
            self.assertEqual(
                transition.next_sparse(
                    {"elbow_flex": 68.4}, arrival_tolerance_deg=4.0
                ),
                {},
            )
        self.assertIn("transition_complete", completed.output[0])


class FrameMathTests(unittest.TestCase):
    def test_tool_gripper_conversion_round_trip(self) -> None:
        tool = tool_rotation_from_semantic(0.3, -0.4, 1.2)
        recovered = gripper_to_tool_rotation(tool_to_gripper_rotation(tool))
        np.testing.assert_allclose(recovered, tool, atol=1e-12)

    def test_semantic_orientation_round_trip(self) -> None:
        for elevation in (-math.pi / 2.0, -0.4, 0.0, 0.6, math.pi / 2.0):
            tool = tool_rotation_from_semantic(elevation, 0.35, -0.8)
            actual_elevation, actual_roll, actual_azimuth = semantic_from_tool_rotation(
                tool, previous_azimuth_rad=-0.8
            )
            self.assertAlmostEqual(actual_elevation, elevation, places=10)
            self.assertAlmostEqual(actual_roll, 0.35, places=10)
            if abs(abs(elevation) - math.pi / 2.0) > 1e-8:
                self.assertAlmostEqual(actual_azimuth, -0.8, places=10)

    def test_camera_plane_error_ignores_in_plane_yaw_but_keeps_branch(self) -> None:
        camera_GK = np.eye(3)
        first = camera_plane_rotation(-1, 0.0)
        second = camera_plane_rotation(-1, 1.7)
        first_error, first_branch = camera_plane_error_rad(first, camera_GK)
        second_error, second_branch = camera_plane_error_rad(second, camera_GK)
        self.assertAlmostEqual(first_error, 0.0)
        self.assertAlmostEqual(second_error, 0.0)
        self.assertEqual(first_branch, -1)
        self.assertEqual(second_branch, -1)
        self.assertFalse(np.allclose(first, second))


class OnlineLimiterTests(unittest.TestCase):
    def test_joint_chord_uses_one_progress_factor(self) -> None:
        limiter = JointChordLimiter(
            ("a", "b"), max_speed=10.0, max_acceleration=20.0
        )
        proposal = limiter.propose(
            {"a": 0.0, "b": 0.0}, {"a": 10.0, "b": -20.0}, dt_s=0.1
        )
        self.assertTrue(proposal.feasible)
        self.assertTrue(proposal.limited)
        self.assertAlmostEqual(
            proposal.joint_positions["b"] / proposal.joint_positions["a"],
            -2.0,
        )
        for name in ("a", "b"):
            self.assertLessEqual(abs(proposal.joint_velocities[name]), 2.0 + 1e-12)

    def test_limiter_state_changes_only_after_commit(self) -> None:
        limiter = JointChordLimiter(("a",), max_speed=10.0, max_acceleration=10.0)
        first = limiter.propose({"a": 0.0}, {"a": 1.0}, dt_s=0.1)
        second_without_commit = limiter.propose(
            {"a": 0.0}, {"a": 1.0}, dt_s=0.1
        )
        self.assertEqual(first.progress, second_without_commit.progress)
        limiter.commit(first)
        second = limiter.propose(
            {"a": first.joint_positions["a"]}, {"a": 1.0}, dt_s=0.1
        )
        self.assertGreater(
            abs(second.joint_velocities["a"]), abs(first.joint_velocities["a"])
        )

    def test_limiter_brakes_remembered_velocity_during_a_position_hold(self) -> None:
        limiter = JointChordLimiter(("a",), max_speed=10.0, max_acceleration=20.0)
        forward = limiter.propose({"a": 0.0}, {"a": 1.0}, dt_s=0.1)
        limiter.commit(forward)
        self.assertGreater(limiter.committed_velocity["a"], 0.0)

        braked = limiter.brake(dt_s=0.1)

        self.assertEqual(braked["a"], 0.0)
        reverse = limiter.propose(
            {"a": forward.joint_positions["a"]}, {"a": -1.0}, dt_s=0.1
        )
        self.assertTrue(reverse.feasible)
        self.assertGreater(reverse.progress, 0.0)
        self.assertLess(reverse.joint_velocities["a"], 0.0)

    def test_jaw_direction_uses_configured_endpoints_and_is_transactional(self) -> None:
        jaw = JawTargetIntegrator(
            open_endpoint_units=100.0,
            close_endpoint_units=0.0,
            max_speed_units_s=20.0,
            max_acceleration_units_s2=100.0,
            initial_position=50.0,
        )
        close = jaw.propose(close_velocity_units_s=20.0, dt_s=0.1)
        self.assertLess(close.commanded_position, 50.0)
        self.assertEqual(jaw.accepted_position, 50.0)
        jaw.commit(close)
        self.assertEqual(jaw.accepted_position, close.commanded_position)
        opening = jaw.propose(close_velocity_units_s=-20.0, dt_s=0.1)
        self.assertGreater(opening.commanded_velocity_units_s, -20.0)


class MotionLeaseTests(unittest.TestCase):
    def test_stop_invalidates_old_epoch_and_releases_owner(self) -> None:
        lease = MotionLease()
        acquired = lease.acquire("teleop")
        lease.require(owner="teleop", epoch=acquired.epoch)
        stopped = lease.invalidate_and_release()
        self.assertGreater(stopped.epoch, acquired.epoch)
        with self.assertRaises(MotionLeaseError):
            lease.require(owner="teleop", epoch=acquired.epoch)
        replay = lease.acquire("replay")
        lease.require(owner="replay", epoch=replay.epoch)

    def test_only_one_motion_owner_is_allowed(self) -> None:
        lease = MotionLease()
        lease.acquire("teleop")
        with self.assertRaises(MotionLeaseError):
            lease.acquire("replay")


class IKWorkerTests(unittest.TestCase):
    def test_invalidation_marks_completed_result_stale(self) -> None:
        gate = threading.Event()
        worker: LatestOnlyIKWorker[int] = LatestOnlyIKWorker()
        try:
            worker.submit(
                lambda: (gate.wait(), 7)[1],
                deadline_ns=time.monotonic_ns() + 1_000_000_000,
            )
            worker.invalidate()
            gate.set()
            result = None
            for _ in range(100):
                result = worker.poll()
                if result is not None:
                    break
                time.sleep(0.005)
            self.assertIsNotNone(result)
            assert result is not None
            self.assertTrue(result.stale)
            self.assertEqual(result.value, 7)
        finally:
            gate.set()
            worker.close()

    def test_result_reports_missed_deadline(self) -> None:
        clock = MutableClock()
        worker: LatestOnlyIKWorker[int] = LatestOnlyIKWorker(clock_ns=clock)
        try:
            worker.submit(lambda: 3, deadline_ns=clock.now_ns + 100)
            time.sleep(0.01)
            clock.now_ns += 101
            result = worker.poll()
            self.assertIsNotNone(result)
            assert result is not None
            self.assertTrue(result.missed_deadline)
        finally:
            worker.close()


class FakeResolver:
    def __init__(self) -> None:
        self.camera_rotation_GK = None
        self.resolve_calls = 0
        self.fail = False
        self.minimum_translation_step_m = 0.0
        self.maximum_translation_step_m = math.inf

    def latch_from_measured(
        self,
        measured,
        *,
        jaw_position=None,
        orientation_mode=OrientationMode.ELEVATION_ROLL,
        previous_azimuth_rad=0.0,
    ) -> InteractiveTarget:
        gripper = float(measured.get("gripper", 0.0) if jaw_position is None else jaw_position)
        return InteractiveTarget(
            position_W_m=(
                float(measured["shoulder_pan"]) / 1000.0,
                float(measured["shoulder_lift"]) / 1000.0,
                float(measured["elbow_flex"]) / 1000.0,
            ),
            orientation_mode=orientation_mode,
            orientation_quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
            elevation_rad=0.0,
            tool_roll_rad=0.0,
            free_azimuth_rad=previous_azimuth_rad,
            jaw_position=gripper,
        )

    def resolve(
        self,
        target,
        *,
        seed_joint_positions_deg,
        locked_joint_positions_deg=None,
    ) -> ResolvedPose:
        self.resolve_calls += 1
        if self.fail:
            from so101_motion import IKPlanningError

            raise IKPlanningError("fake unreachable")
        seed_position = (
            float(seed_joint_positions_deg["shoulder_pan"]) / 1000.0,
            float(seed_joint_positions_deg["shoulder_lift"]) / 1000.0,
            float(seed_joint_positions_deg["elbow_flex"]) / 1000.0,
        )
        translation = math.sqrt(
            sum(
                (target.position_W_m[index] - seed_position[index]) ** 2
                for index in range(3)
            )
        )
        if 0.0 < translation < self.minimum_translation_step_m:
            from so101_motion import IKPlanningError

            raise IKPlanningError("fake sub-resolution Cartesian step")
        if translation > self.maximum_translation_step_m:
            from so101_motion import IKPlanningError

            raise IKPlanningError("fake oversized Cartesian step")
        joints = dict(seed_joint_positions_deg)
        joints["shoulder_pan"] = target.position_W_m[0] * 1000.0
        joints["shoulder_lift"] = target.position_W_m[1] * 1000.0
        joints["elbow_flex"] = target.position_W_m[2] * 1000.0
        return ResolvedPose(
            target=target,
            joint_positions_deg=joints,
            achieved_position_W_m=target.position_W_m,
            achieved_orientation_quaternion_xyzw=target.orientation_quaternion_xyzw,
            position_error_m=0.0,
            semantic_error_rad=0.0,
            chosen_free_angle_rad=target.free_azimuth_rad,
            ik_iterations=1,
        )


def fresh_intent(**overrides) -> object:
    defaults = dict(
        sequence=0,
        source_monotonic_ns=1,
        held_codes=("ShiftLeft",),
        translation_velocity_W_m_s=(0.0, 0.0, 0.0),
        elevation_rate_rad_s=0.0,
        tool_roll_rate_rad_s=0.0,
        jaw_velocity_units_s=0.0,
        profile=JogProfileName.NORMAL,
        deadman_active=True,
        input_fresh=True,
        discrete_events=(),
    )
    defaults.update(overrides)
    from so101_motion.interactive import ControlIntent

    return ControlIntent(**defaults)


class ControllerTests(unittest.TestCase):
    def setUp(self) -> None:
        self.resolver = FakeResolver()
        self.controller = InteractiveController(
            self.resolver,  # type: ignore[arg-type]
            JointChordLimiter(
                ARM_JOINT_NAMES, max_speed=20.0, max_acceleration=200.0
            ),
            JawTargetIntegrator(
                open_endpoint_units=100.0,
                close_endpoint_units=0.0,
                max_speed_units_s=20.0,
                max_acceleration_units_s2=200.0,
                initial_position=50.0,
            ),
        )
        self.measured = {**ARM_ZERO, "gripper": 50.0}
        self.controller.initialize(self.measured)
        self.dispatched: list[dict[str, float]] = []

    def dispatch(self, action):
        frozen = dict(action)
        self.dispatched.append(frozen)
        return frozen

    def test_jaw_only_skips_ik_and_dispatches_only_gripper(self) -> None:
        decision = self.controller.step(
            fresh_intent(jaw_velocity_units_s=10.0),
            measured=self.measured,
            dt_s=0.1,
            dispatch=self.dispatch,
        )
        self.assertTrue(decision.accepted)
        self.assertEqual(self.resolver.resolve_calls, 0)
        self.assertEqual(set(self.dispatched[0]), {"gripper.pos"})

    def test_failed_mixed_arm_and_jaw_chord_dispatches_neither(self) -> None:
        self.resolver.fail = True
        before = self.controller.accepted_target
        decision = self.controller.step(
            fresh_intent(
                translation_velocity_W_m_s=(0.005, 0.0, 0.0),
                jaw_velocity_units_s=10.0,
            ),
            measured=self.measured,
            dt_s=0.1,
            dispatch=self.dispatch,
        )
        self.assertFalse(decision.accepted)
        self.assertEqual(decision.reason_code, ReasonCode.IK_NO_CONVERGENCE)
        self.assertEqual(self.dispatched, [])
        self.assertEqual(self.controller.accepted_target, before)
        self.assertEqual(self.controller.jaw_integrator.accepted_position, 50.0)

    def test_xyz_step_dispatches_sparse_arm_target(self) -> None:
        decision = self.controller.step(
            fresh_intent(translation_velocity_W_m_s=(0.005, 0.0, 0.0)),
            measured=self.measured,
            dt_s=0.1,
            dispatch=self.dispatch,
        )
        self.assertTrue(decision.accepted)
        self.assertIn("shoulder_pan.pos", self.dispatched[0])
        self.assertNotIn("gripper.pos", self.dispatched[0])

    def test_small_y_requests_accumulate_until_ik_can_resolve_them(self) -> None:
        self.resolver.minimum_translation_step_m = 0.0005
        intent = fresh_intent(
            translation_velocity_W_m_s=(0.0, 0.002, 0.0)
        )

        first = self.controller.step(
            intent, measured=self.measured, dt_s=0.1, dispatch=self.dispatch
        )
        second = self.controller.step(
            intent, measured=self.measured, dt_s=0.1, dispatch=self.dispatch
        )
        third = self.controller.step(
            intent, measured=self.measured, dt_s=0.1, dispatch=self.dispatch
        )

        self.assertEqual(first.reason_code, ReasonCode.NO_CHANGE)
        self.assertEqual(second.reason_code, ReasonCode.NO_CHANGE)
        self.assertIn("retained", first.message)
        self.assertEqual(third.reason_code, ReasonCode.OK)
        self.assertEqual(len(self.dispatched), 1)
        self.assertAlmostEqual(
            self.controller.accepted_target.position_W_m[1], 0.0006
        )
        self.assertEqual(
            self.controller.pending_translation_W_m, (0.0, 0.0, 0.0)
        )

    def test_large_y_tick_backs_off_to_a_solvable_step(self) -> None:
        self.resolver.maximum_translation_step_m = 0.0021

        decision = self.controller.step(
            fresh_intent(
                translation_velocity_W_m_s=(0.0, 0.040, 0.0)
            ),
            measured=self.measured,
            dt_s=0.1,
            dispatch=self.dispatch,
        )

        self.assertEqual(decision.reason_code, ReasonCode.OK)
        self.assertIn("backoff", decision.message)
        self.assertAlmostEqual(
            self.controller.accepted_target.position_W_m[1], 0.002
        )

    def test_direction_reversal_brakes_then_moves_without_rate_limit_error(self) -> None:
        controller = InteractiveController(
            FakeResolver(),  # type: ignore[arg-type]
            JointChordLimiter(
                ARM_JOINT_NAMES, max_speed=10.0, max_acceleration=20.0
            ),
            JawTargetIntegrator(
                open_endpoint_units=100.0,
                close_endpoint_units=0.0,
                max_speed_units_s=20.0,
                max_acceleration_units_s2=40.0,
                initial_position=50.0,
            ),
        )
        controller.initialize(self.measured)
        dispatched: list[dict[str, float]] = []

        def dispatch(action):
            dispatched.append(dict(action))
            return dict(action)

        forward = controller.step(
            fresh_intent(translation_velocity_W_m_s=(0.005, 0.0, 0.0)),
            measured=self.measured,
            dt_s=0.1,
            dispatch=dispatch,
        )
        braking = controller.step(
            fresh_intent(translation_velocity_W_m_s=(-0.005, 0.0, 0.0)),
            measured=self.measured,
            dt_s=0.1,
            dispatch=dispatch,
        )
        reverse = controller.step(
            fresh_intent(translation_velocity_W_m_s=(-0.005, 0.0, 0.0)),
            measured=self.measured,
            dt_s=0.1,
            dispatch=dispatch,
        )

        self.assertEqual(forward.reason_code, ReasonCode.OK)
        self.assertTrue(braking.accepted)
        self.assertEqual(braking.reason_code, ReasonCode.NO_CHANGE)
        self.assertIn("direction reversal", braking.message)
        self.assertEqual(reverse.reason_code, ReasonCode.OK)
        self.assertLess(
            dispatched[-1]["shoulder_pan.pos"],
            dispatched[0]["shoulder_pan.pos"],
        )

    def test_position_only_toggle_latches_without_dispatch(self) -> None:
        self.controller.joint_limiter.commit(
            self.controller.joint_limiter.propose(
                {name: self.measured[name] for name in ARM_JOINT_NAMES},
                {
                    **{name: self.measured[name] for name in ARM_JOINT_NAMES},
                    "shoulder_pan": self.measured["shoulder_pan"] + 1.0,
                },
                dt_s=0.1,
            )
        )
        decision = self.controller.step(
            fresh_intent(discrete_events=(DiscreteEvent.TOGGLE_POSITION_ONLY,)),
            measured=self.measured,
            dt_s=0.1,
            dispatch=self.dispatch,
        )
        self.assertTrue(decision.accepted)
        self.assertEqual(
            self.controller.accepted_target.orientation_mode,
            OrientationMode.POSITION_ONLY,
        )
        self.assertTrue(
            all(
                abs(value) < 1e-12
                for value in self.controller.joint_limiter.committed_velocity.values()
            )
        )
        self.assertEqual(
            self.controller.accepted_joints,
            {name: self.measured[name] for name in ARM_JOINT_NAMES},
        )
        self.assertEqual(self.dispatched, [])

    def test_alignment_shortcuts_do_not_jump_in_one_tick(self) -> None:
        decision = self.controller.step(
            fresh_intent(discrete_events=(DiscreteEvent.ALIGN_STRAIGHT_DOWN,)),
            measured=self.measured,
            dt_s=0.1,
            dispatch=self.dispatch,
        )
        self.assertFalse(decision.accepted)
        self.assertEqual(decision.reason_code, ReasonCode.PRESET_UNAVAILABLE)
        self.assertEqual(self.dispatched, [])

    def test_dispatch_alteration_does_not_commit_accumulators(self) -> None:
        before = self.controller.accepted_target

        def clipped(action):
            return {name: value / 2.0 for name, value in action.items()}

        decision = self.controller.step(
            fresh_intent(jaw_velocity_units_s=10.0),
            measured=self.measured,
            dt_s=0.1,
            dispatch=clipped,
        )
        self.assertFalse(decision.accepted)
        self.assertEqual(decision.reason_code, ReasonCode.ACTION_ALTERED)
        self.assertEqual(self.controller.accepted_target, before)
        self.assertEqual(
            self.controller.effective_dispatched_target["gripper"], 24.5
        )

    def test_dispatch_exception_does_not_commit_accumulators(self) -> None:
        def failed(_action):
            raise RuntimeError("fake backend failure")

        decision = self.controller.step(
            fresh_intent(jaw_velocity_units_s=10.0),
            measured=self.measured,
            dt_s=0.1,
            dispatch=failed,
        )
        self.assertFalse(decision.accepted)
        self.assertEqual(decision.reason_code, ReasonCode.DISPATCH_FAILED)
        self.assertEqual(self.controller.jaw_integrator.accepted_position, 50.0)

    def test_camera_lock_requires_extrinsic(self) -> None:
        decision = self.controller.step(
            fresh_intent(discrete_events=(DiscreteEvent.TOGGLE_CAMERA_LOCK,)),
            measured=self.measured,
            dt_s=0.1,
            dispatch=self.dispatch,
        )
        self.assertFalse(decision.accepted)
        self.assertEqual(
            decision.reason_code, ReasonCode.CAMERA_EXTRINSIC_UNAVAILABLE
        )


class SemanticIKIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        from so101_motion import SO101MotionPlanner

        urdf = Path("SO-ARM100/Simulation/SO101/so101_new_calib.urdf").resolve()
        if not urdf.is_file():
            raise unittest.SkipTest("official SO-101 URDF is unavailable")
        cls.resolver = SemanticIKResolver(SO101MotionPlanner(urdf))
        cls.start = {
            "shoulder_pan": 0.0,
            "shoulder_lift": -50.0,
            "elbow_flex": 65.0,
            "wrist_flex": 0.0,
            "wrist_roll": 0.0,
            "gripper": 3.36,
        }

    def test_position_only_reuses_official_lerobot_ik(self) -> None:
        self.assertEqual(self.resolver.config.joint_limit_margin_deg, 1.0)
        latched = self.resolver.latch_from_measured(self.start)
        target = replace(
            latched,
            orientation_mode=OrientationMode.POSITION_ONLY,
            position_W_m=(
                latched.position_W_m[0] + 0.001,
                latched.position_W_m[1],
                latched.position_W_m[2],
            ),
        )
        solved = self.resolver.resolve(
            target, seed_joint_positions_deg=self.start
        )
        self.assertLess(solved.position_error_m, 0.0005)
        self.assertIsNone(solved.semantic_error_rad)

    def test_leader_handoff_pose_can_jog_inward_from_wrist_margin(self) -> None:
        measured = {
            "shoulder_pan": 6.7,
            "shoulder_lift": 12.9,
            "elbow_flex": -17.1,
            "wrist_flex": 93.8,
            "wrist_roll": 32.5,
            "gripper": 15.3,
        }
        latched = self.resolver.latch_from_measured(measured)
        target = replace(
            latched,
            position_W_m=(
                latched.position_W_m[0],
                latched.position_W_m[1] + 0.001,
                latched.position_W_m[2],
            ),
        )

        solved = self.resolver.resolve(
            target,
            seed_joint_positions_deg=measured,
            locked_joint_positions_deg={"wrist_roll": measured["wrist_roll"]},
        )

        self.assertLess(solved.joint_positions_deg["wrist_flex"], 93.8)
        self.assertAlmostEqual(
            solved.joint_positions_deg["wrist_roll"], 32.5, places=9
        )
        self.assertLess(solved.position_error_m, 0.0005)

    def test_elevation_roll_search_preserves_semantic_orientation(self) -> None:
        latched = self.resolver.latch_from_measured(self.start)
        target = replace(
            latched,
            position_W_m=(
                latched.position_W_m[0] + 0.001,
                latched.position_W_m[1],
                latched.position_W_m[2],
            ),
        )
        solved = self.resolver.resolve(
            target, seed_joint_positions_deg=self.start
        )
        self.assertLess(solved.position_error_m, 0.0005)
        self.assertIsNotNone(solved.semantic_error_rad)
        assert solved.semantic_error_rad is not None
        self.assertLess(solved.semantic_error_rad, math.radians(2.0))

    def test_camera_mounted_wrist_pose_accepts_both_lateral_directions(self) -> None:
        measured = {
            "shoulder_pan": -0.4,
            "shoulder_lift": -49.9,
            "elbow_flex": 68.7,
            "wrist_flex": 1.7,
            "wrist_roll": -111.0,
            "gripper": 12.5,
        }
        latched = self.resolver.latch_from_measured(measured)
        for offset_m in (-0.001333, 0.001333):
            with self.subTest(offset_m=offset_m):
                solved = self.resolver.resolve(
                    replace(
                        latched,
                        position_W_m=(
                            latched.position_W_m[0],
                            latched.position_W_m[1] + offset_m,
                            latched.position_W_m[2],
                        ),
                    ),
                    seed_joint_positions_deg=measured,
                )
                self.assertLess(solved.position_error_m, 0.0005)
                assert solved.semantic_error_rad is not None
                self.assertLess(solved.semantic_error_rad, math.radians(2.0))

    def test_elevation_reversal_finishes_rate_convergence_at_camera_pose(self) -> None:
        measured = {
            "shoulder_pan": -6.9,
            "shoulder_lift": 6.9,
            "elbow_flex": 51.2,
            "wrist_flex": -37.3,
            "wrist_roll": -92.2,
            "gripper": 17.8,
        }
        controller = InteractiveController(
            self.resolver,
            JointChordLimiter(
                ARM_JOINT_NAMES, max_speed=10.0, max_acceleration=20.0
            ),
            JawTargetIntegrator(
                open_endpoint_units=100.0,
                close_endpoint_units=0.0,
                max_speed_units_s=20.0,
                max_acceleration_units_s2=40.0,
                initial_position=measured["gripper"],
            ),
        )
        controller.initialize(measured)
        dispatch = lambda action: dict(action)

        for _ in range(6):
            controller.step(
                fresh_intent(elevation_rate_rad_s=math.radians(25.0)),
                measured=measured,
                dt_s=0.05,
                dispatch=dispatch,
            )
        elevation_before_reverse = controller.accepted_target.elevation_rad

        decisions = []
        for _ in range(20):
            decision = controller.step(
                fresh_intent(elevation_rate_rad_s=-math.radians(25.0)),
                measured=measured,
                dt_s=0.05,
                dispatch=dispatch,
            )
            decisions.append(decision)
            if controller.accepted_target.elevation_rad < elevation_before_reverse:
                break

        self.assertLess(
            controller.accepted_target.elevation_rad, elevation_before_reverse
        )
        self.assertTrue(any(item.reason_code is ReasonCode.OK for item in decisions))

    def test_home_pose_accepts_both_maximum_elevation_directions_with_backoff(self) -> None:
        """A large orientation tick must shrink instead of failing outright."""

        measured = {
            "shoulder_pan": 0.44,
            "shoulder_lift": -47.736,
            "elbow_flex": 65.626,
            "wrist_flex": -0.484,
            "wrist_roll": -0.659,
            "gripper": 13.306,
        }
        for direction in (-1.0, 1.0):
            with self.subTest(direction=direction):
                controller = InteractiveController(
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
                        initial_position=measured["gripper"],
                    ),
                )
                controller.initialize(measured)
                before = controller.accepted_target.elevation_rad
                decision = controller.step(
                    fresh_intent(
                        elevation_rate_rad_s=direction * math.radians(100.0),
                        profile=JogProfileName.MAXIMUM,
                    ),
                    measured=measured,
                    dt_s=0.05,
                    dispatch=lambda action: dict(action),
                )

                self.assertEqual(decision.reason_code, ReasonCode.OK)
                self.assertAlmostEqual(
                    decision.resolved_pose.joint_positions_deg["wrist_roll"],
                    measured["wrist_roll"],
                    places=9,
                )
                self.assertGreater(
                    direction * (controller.accepted_target.elevation_rad - before),
                    0.0,
                )

    def test_delayed_four_mm_y_tick_backs_off_at_live_camera_pose(self) -> None:
        measured = {
            "shoulder_pan": -0.6,
            "shoulder_lift": -48.1,
            "elbow_flex": 58.9,
            "wrist_flex": 31.4,
            "wrist_roll": -94.3,
            "gripper": 21.7,
        }
        controller = InteractiveController(
            self.resolver,
            JointChordLimiter(
                ARM_JOINT_NAMES, max_speed=10.0, max_acceleration=20.0
            ),
            JawTargetIntegrator(
                open_endpoint_units=100.0,
                close_endpoint_units=0.0,
                max_speed_units_s=20.0,
                max_acceleration_units_s2=40.0,
                initial_position=measured["gripper"],
            ),
        )
        controller.initialize(measured)
        before_y = controller.accepted_target.position_W_m[1]

        decision = controller.step(
            fresh_intent(
                translation_velocity_W_m_s=(0.0, 0.040, 0.0)
            ),
            measured=measured,
            dt_s=0.1,
            dispatch=lambda action: dict(action),
        )

        self.assertEqual(decision.reason_code, ReasonCode.OK)
        self.assertIn("backoff", decision.message)
        self.assertGreater(controller.accepted_target.position_W_m[1], before_y)

    def test_elevated_physical_stall_pose_accepts_both_delayed_y_directions(self) -> None:
        """Regress the high-clearance pose that stalled in the stale server."""

        measured = {
            "shoulder_pan": -0.5274725274725275,
            "shoulder_lift": -34.37362637362637,
            "elbow_flex": -4.43956043956044,
            "wrist_flex": 86.98901098901099,
            "wrist_roll": -0.3956043956043956,
            "gripper": 21.467764060356654,
        }
        for direction in (-1.0, 1.0):
            with self.subTest(direction=direction):
                controller = InteractiveController(
                    self.resolver,
                    JointChordLimiter(
                        ARM_JOINT_NAMES,
                        max_speed=10.0,
                        max_acceleration=20.0,
                    ),
                    JawTargetIntegrator(
                        open_endpoint_units=100.0,
                        close_endpoint_units=0.0,
                        max_speed_units_s=20.0,
                        max_acceleration_units_s2=40.0,
                        initial_position=measured["gripper"],
                    ),
                )
                controller.initialize(measured)
                before_y = controller.accepted_target.position_W_m[1]

                decision = controller.step(
                    fresh_intent(
                        translation_velocity_W_m_s=(
                            0.0,
                            direction * 0.040,
                            0.0,
                        )
                    ),
                    measured=measured,
                    dt_s=0.25,
                    dispatch=lambda action: dict(action),
                )

                self.assertEqual(decision.reason_code, ReasonCode.OK)
                self.assertAlmostEqual(
                    decision.resolved_pose.joint_positions_deg["wrist_roll"],
                    measured["wrist_roll"],
                    places=9,
                )
                moved_y = controller.accepted_target.position_W_m[1] - before_y
                self.assertGreater(direction * moved_y, 0.0)
                self.assertEqual(
                    controller.pending_translation_W_m,
                    (0.0, 0.0, 0.0),
                )

    def test_extreme_orientation_accepts_maximum_positive_xy_with_deep_backoff(self) -> None:
        """A large maximum-profile tick must find the valid sub-mm step."""

        measured = {
            "shoulder_pan": 6.153846153846154,
            "shoulder_lift": -61.714285714285715,
            "elbow_flex": 57.18681318681319,
            "wrist_flex": 72.74725274725274,
            "wrist_roll": -152.04395604395606,
            "gripper": 21.467764060356654,
        }
        for axis in (0, 1):
            with self.subTest(axis=axis):
                controller = InteractiveController(
                    self.resolver,
                    JointChordLimiter(
                        ARM_JOINT_NAMES,
                        max_speed=10.0,
                        max_acceleration=20.0,
                    ),
                    JawTargetIntegrator(
                        open_endpoint_units=100.0,
                        close_endpoint_units=0.0,
                        max_speed_units_s=20.0,
                        max_acceleration_units_s2=40.0,
                        initial_position=measured["gripper"],
                    ),
                )
                controller.initialize(measured)
                before = controller.accepted_target.position_W_m[axis]
                velocity = [0.0, 0.0, 0.0]
                velocity[axis] = 0.080

                decision = controller.step(
                    fresh_intent(
                        translation_velocity_W_m_s=tuple(velocity),
                        profile=JogProfileName.MAXIMUM,
                    ),
                    measured=measured,
                    dt_s=0.25,
                    dispatch=lambda action: dict(action),
                )

                self.assertEqual(decision.reason_code, ReasonCode.OK)
                self.assertAlmostEqual(
                    decision.resolved_pose.joint_positions_deg["wrist_roll"],
                    measured["wrist_roll"],
                    places=9,
                )
                self.assertGreater(
                    controller.accepted_target.position_W_m[axis], before
                )
                self.assertEqual(
                    controller.pending_translation_W_m,
                    (0.0, 0.0, 0.0),
                )


class MuJoCoSessionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.scene = Path("SO-ARM100/Simulation/SO101/scene.xml").resolve()

    def test_sparse_dispatch_obeys_motion_epoch(self) -> None:
        if not self.scene.is_file():
            self.skipTest("official MuJoCo scene is unavailable")
        lease = MotionLease()
        session = PersistentMuJoCoSession(
            self.scene, motion_lease=lease, control_rate_hz=30.0
        )
        session.connect()
        try:
            session.reset_to_pose(
                {
                    "shoulder_pan": 0.0,
                    "shoulder_lift": -50.0,
                    "elbow_flex": 65.0,
                    "wrist_flex": 0.0,
                    "wrist_roll": 0.0,
                    "gripper": 3.36,
                }
            )
            active = lease.acquire("teleop")
            returned = session.dispatch_sparse(
                {"shoulder_pan.pos": 1.0},
                owner="teleop",
                motion_lease_epoch=active.epoch,
            )
            self.assertEqual(returned, {"shoulder_pan.pos": 1.0})
            lease.invalidate_and_release()
            with self.assertRaises(MotionLeaseError):
                session.dispatch_sparse(
                    {"shoulder_pan.pos": 2.0},
                    owner="teleop",
                    motion_lease_epoch=active.epoch,
                )
        finally:
            session.close()


@unittest.skipUnless(
    importlib.util.find_spec("fastapi")
    and importlib.util.find_spec("starlette.testclient"),
    "interactive UI optional dependencies are unavailable",
)
class InteractiveServerTests(unittest.TestCase):
    def test_loopback_websocket_and_single_control_lease(self) -> None:
        import asyncio
        import warnings

        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            from fastapi.testclient import TestClient

        from so101_motion.interactive.server import create_app

        class FakeRuntime:
            def __init__(self) -> None:
                self.control_client_id = None
                self.closed = False

            def register_client(self, client_id):
                if self.control_client_id is None:
                    self.control_client_id = client_id
                    return "control"
                return "observer"

            def release_client(self, client_id):
                if self.control_client_id == client_id:
                    self.control_client_id = None

            def handle_control_message(self, client_id, message):
                if client_id != self.control_client_id:
                    raise PermissionError("observer")
                if message.get("type") == "test_failure":
                    raise RuntimeError("simulated control failure")

            async def run(self, publish):
                while not self.closed:
                    await publish({"type": "session_snapshot", "armed": False})
                    await asyncio.sleep(0.01)

            def render_jpeg(self, role=None, *, expected_source=None):
                return b"fake-jpeg"

            def close(self):
                self.closed = True

        runtime = FakeRuntime()
        app = create_app(runtime, port=8765)
        origin = "http://127.0.0.1:8765"
        with TestClient(app, base_url=origin) as client:
            page = client.get("/")
            self.assertEqual(page.status_code, 200)
            self.assertIn('id="global-resolution-select"', page.text)
            self.assertIn('id="wrist-resolution-select"', page.text)
            self.assertNotIn('id="camera-catalog"', page.text)
            app_js = client.get("/app.js").text
            styles_css = client.get("/styles.css").text
            self.assertNotIn("window.confirm(", app_js)
            self.assertNotIn("Type ARM SO101", app_js)
            self.assertIn('latest?.armed ? "disarm" : "arm"', app_js)
            self.assertNotIn('id="disarm"', page.text)
            self.assertIn('id="move-home"', page.text)
            self.assertIn('id="move-partial-home"', page.text)
            self.assertIn('id="move-fold"', page.text)
            self.assertIn('id="control-source"', page.text)
            self.assertIn('id="gripper-clutch"', page.text)
            self.assertIn('id="pose-stage"', page.text)
            self.assertIn('id="pose-svg"', page.text)
            self.assertIn('id="pose-reset"', page.text)
            self.assertIn('id="move-to-leader"', page.text)
            self.assertIn('id="robot-action-bar"', page.text)
            action_start = page.text.index('id="robot-action-bar"')
            action_end = page.text.index('</section>', action_start)
            action_bar = page.text[action_start:action_end]
            self.assertIn('id="toggle-position"', action_bar)
            self.assertNotIn('id="move-to-leader"', action_bar)
            pose_start = page.text.index('id="pose-stage"')
            pose_end = page.text.index('</div>', page.text.index('class="pose-actions"', pose_start))
            pose_controls = page.text[pose_start:pose_end]
            self.assertIn('id="move-to-leader"', pose_controls)
            self.assertIn('id="pose-reset"', pose_controls)
            self.assertIn('<h2>Status</h2>', page.text)
            self.assertIn('id="status-control-source"', page.text)
            self.assertIn('id="remote-leader-status"', page.text)
            self.assertLess(page.text.index('id="robot-action-bar"'), page.text.index('class="status-grid"'))
            self.assertLess(page.text.index('id="robot-action-bar"'), page.text.index('class="panel workflow-panel"'))
            status_start = page.text.index('<article class="panel state-panel">')
            status_end = page.text.index('</article>', status_start)
            status_panel = page.text[status_start:status_end]
            self.assertNotIn('<button', status_panel)
            self.assertIn("Pose alignment", page.text)
            self.assertIn(">Control<", page.text)
            self.assertNotIn("Focused keyboard control", page.text)
            self.assertIn("keyboard / leader", page.text)
            self.assertIn('"KeyO", "KeyP"', app_js)
            self.assertIn('sequenced("toggle_control_source")', app_js)
            self.assertIn("control_challenge: controlChallenge", app_js)
            self.assertIn('role = "observer"', app_js)
            self.assertIn("controlChallenge = null", app_js)
            self.assertIn("reload the dashboard", app_js)
            self.assertIn('state.leader_polling?.transport === "udp-hmac-v1"', app_js)
            self.assertIn('sequenced("toggle_gripper_clutch")', app_js)
            self.assertIn('id="control-roll-card"', page.text)
            self.assertIn('id="keyboard-control-panel"', page.text)
            control_start = page.text.index('id="keyboard-control-panel"')
            control_end = page.text.index('</article>', control_start)
            self.assertNotIn('id="toggle-position"', page.text[control_start:control_end])
            self.assertNotIn('id="control-speed" class="key-span-4', page.text)
            self.assertIn('id="control-speed-card"', page.text)
            self.assertIn('id="control-speed-status"', page.text)
            self.assertIn('id="speed-slider"', page.text)
            self.assertIn('min="1" max="5" step="1" value="3"', page.text)
            self.assertNotIn('id="speed-levels"', page.text)
            self.assertIn("grid-template-columns: repeat(5", styles_css)
            self.assertIn('sequenced("key_down", { code: `Digit${level}` })', app_js)
            self.assertIn("R / E / T · −90° / +90° / 0° views", page.text)
            self.assertIn("J / K · −X / +X", page.text)
            self.assertIn("D / F · +Z / −Z", page.text)
            self.assertIn("[ / ] · close / open", page.text)
            self.assertNotIn("MOVE POINT DOWN", app_js)
            self.assertNotIn("MOVE CAMERA LEVEL", app_js)
            self.assertIn('id="roll-view-hint"', page.text)
            self.assertNotIn('id="wrist-roll-minus-card"', page.text)
            self.assertIn(".health-overloaded, .health-stalled", styles_css)
            self.assertIn("color: #fff7f7", styles_css)
            self.assertIn('event.code === "Space" || event.code === "KeyN"', app_js)
            self.assertIn('latest.control_source === "leader"', app_js)
            self.assertIn('event.code === "Enter"', app_js)
            self.assertIn('sequenced("heartbeat", { focus: visible, visible })', app_js)
            self.assertNotIn("document.hasFocus()", app_js)
            self.assertIn('{ capture: true }', app_js)
            self.assertIn('sequenced("request_transition"', app_js)
            self.assertIn('oneClickTransition, confirmed: true', app_js)
            self.assertNotIn("MOVE WRIST ROLL", app_js)
            self.assertNotIn('id="control-deadman"', page.text)
            self.assertNotIn("Left Shift = deadman", page.text)
            self.assertNotIn('setToggleCard("toggle-down"', app_js)
            self.assertIn("state.profile_boosted", app_js)
            self.assertIn("temporary maximum", app_js)
            self.assertIn('"Digit4", "Digit5"', app_js)
            self.assertIn("state.measured_joints?.wrist_roll", app_js)
            self.assertIn("wrist_roll_limits_deg", app_js)
            self.assertIn('" unavailable"', app_js)
            self.assertNotIn('CONNECTED · HEALTH UNVALIDATED', app_js)
            self.assertIn('effectiveState === "NORMAL" ? "CONNECTED"', app_js)
            self.assertIn('rawMetric("Position"', app_js)
            self.assertIn('textMetric("Torque"', app_js)
            self.assertIn('" mA"', app_js)
            self.assertIn('" V"', app_js)
            self.assertIn('message.type === "protocol_error"', app_js)
            self.assertIn('!state.input_fresh', app_js)
            self.assertIn('sequenced("reconfigure_camera"', app_js)
            self.assertIn('id="global-camera-controls"', page.text)
            self.assertIn('id="wrist-camera-controls"', page.text)
            self.assertNotIn("Named actuator status", page.text)
            self.assertNotIn('<dt>Mode</dt>', page.text)
            self.assertNotIn('id="xyz"', page.text)
            self.assertNotIn('id="jaw"', page.text)
            self.assertIn('id="toggle-position"', page.text)
            self.assertIn('el("toggle-position").addEventListener("click"', app_js)
            self.assertIn('.pose-actions button { min-height: 34px', styles_css)
            self.assertIn('id="health-strip"', page.text)
            self.assertIn('class="action-speed"', page.text)
            self.assertIn("justify-content: center", styles_css)
            self.assertEqual(page.text.count('class="secondary jog-button"'), 12)
            self.assertIn('data-jog-code="KeyJ"', page.text)
            self.assertIn('data-jog-code="BracketRight"', page.text)
            self.assertIn('button.addEventListener("pointerdown"', app_js)
            self.assertIn('sequenced("key_up", { code })', app_js)
            self.assertIn(' units`', app_js)
            self.assertIn("height: 52px", styles_css)
            self.assertIn("overflow-y: auto", styles_css)
            self.assertIn("scrollbar-gutter: stable", styles_css)
            self.assertIn("global_camera_resolution", app_js)
            self.assertIn("wrist_camera_resolution", app_js)
            self.assertIn("renderPoseAlignment(state)", app_js)
            self.assertIn("if (!isActuated && !helperPoints.has(name)) return", app_js)
            self.assertIn("options.opacity * .45", app_js)
            self.assertIn('"marker-end": "url(#pose-arrowhead)"', app_js)
            self.assertIn('event: "request_leader_pose"', app_js)
            self.assertIn('poseStage.addEventListener("pointermove"', app_js)
            self.assertIn('poseStage.addEventListener("wheel"', app_js)
            self.assertIn('poseStage.addEventListener("dblclick"', app_js)
            self.assertIn("grid-template-columns: minmax(440px, 1fr) minmax(320px, .72fr) minmax(540px, 1.18fr)", styles_css)
            self.assertEqual(client.get("/?ignored=1").status_code, 200)
            self.assertEqual(client.get("/sim-frame.jpg").status_code, 200)
            self.assertEqual(
                client.get(
                    "/sim-frame.jpg", params={"request_token": ""}
                ).status_code,
                200,
            )
            self.assertEqual(
                client.get("/camera-frame/global.jpg").status_code, 200
            )
            selected_frame = client.get(
                "/camera-frame/global.jpg",
                params={"source": "opencv-2"},
            )
            self.assertEqual(selected_frame.status_code, 200)
            self.assertEqual(
                selected_frame.headers["x-so101-camera-source"],
                "opencv-2",
            )
            self.assertEqual(
                client.get("/camera-frame/other.jpg").status_code, 404
            )
            self.assertEqual(
                client.get("/camera-preview/opencv-2.jpg").status_code,
                404,
            )
            with client.websocket_connect(
                "/ws", headers={"origin": origin}
            ) as control:
                self.assertEqual(control.receive_json()["role"], "control")
                with client.websocket_connect(
                    "/ws", headers={"origin": origin}
                ) as observer:
                    self.assertEqual(observer.receive_json()["role"], "observer")
                    observer.send_json({"type": "take_control"})
                    while True:
                        message = observer.receive_json()
                        if message.get("type") == "client_role":
                            break
                    self.assertEqual(message["role"], "control")
                    while True:
                        message = control.receive_json()
                        if message.get("type") == "client_role":
                            break
                    self.assertEqual(message["role"], "observer")
                    self.assertEqual(runtime.control_client_id is not None, True)
                    observer.send_json({"type": "test_failure"})
                    while True:
                        message = observer.receive_json()
                        if message.get("type") == "control_error":
                            break
                    observer.send_json({"type": "test_failure"})
                    while True:
                        message = observer.receive_json()
                        if message.get("type") == "control_error":
                            break
        self.assertTrue(runtime.closed)


if __name__ == "__main__":
    unittest.main()
