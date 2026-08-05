from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path


PACKAGE_SRC = Path(__file__).resolve().parents[1] / "src"
sys.path.insert(0, str(PACKAGE_SRC))

from so101_motion.models import (  # noqa: E402
    ARM_JOINT_NAMES,
    CartesianTarget,
    ExecutionReport,
    MotionLimitOverrides,
    MotionLimits,
    MotionPlan,
    WaypointResult,
)
from so101_motion.trajectory import (  # noqa: E402
    MINIMUM_JERK_MAX_NORMALIZED_ACCELERATION,
    MINIMUM_JERK_MAX_NORMALIZED_SPEED,
    generate_joint_trajectory,
    minimum_jerk_segment_duration_s,
)


def arm_pose(**overrides: float) -> dict[str, float]:
    result = {name: 0.0 for name in ARM_JOINT_NAMES}
    result.update(overrides)
    return result


def solved_waypoint(
    position_m: tuple[float, float, float],
    joint_positions_deg: dict[str, float],
    *,
    name: str = "target",
    gripper_position: float = 10.0,
    hold_s: float = 0.0,
    limits: MotionLimitOverrides | None = None,
) -> WaypointResult:
    target = CartesianTarget(
        name=name,
        position_m=position_m,
        gripper_position=gripper_position,
        hold_s=hold_s,
        limits=limits,
    )
    return WaypointResult(
        target=target,
        joint_positions_deg=joint_positions_deg,
        gripper_position=gripper_position,
        achieved_position_m=position_m,
        position_error_m=0.0,
        ik_iterations=4,
    )


class ModelTests(unittest.TestCase):
    def test_models_freeze_mutable_inputs(self) -> None:
        speed_limits = {name: 10.0 for name in ARM_JOINT_NAMES}
        metadata = {"tags": ["safe", "offline"]}
        limits = MotionLimits(max_joint_speed_deg_s=speed_limits)
        target = CartesianTarget(
            position_m=[0.2, 0.0, 0.15],
            metadata=metadata,
        )

        speed_limits["shoulder_pan"] = 999.0
        metadata["tags"].append("mutated")

        self.assertEqual(limits.joint_speed_deg_s("shoulder_pan"), 10.0)
        self.assertEqual(target.position_m, (0.2, 0.0, 0.15))
        self.assertEqual(target.metadata["tags"], ("safe", "offline"))
        with self.assertRaises(TypeError):
            limits.max_joint_speed_deg_s["shoulder_pan"] = 20.0  # type: ignore[index]

    def test_limit_mapping_requires_every_arm_joint(self) -> None:
        with self.assertRaisesRegex(ValueError, "missing"):
            MotionLimits(
                max_joint_speed_deg_s={"shoulder_pan": 10.0}
            )

    def test_units_and_ranges_are_validated(self) -> None:
        with self.assertRaisesRegex(ValueError, "exactly three"):
            CartesianTarget(position_m=(0.1, 0.2))  # type: ignore[arg-type]
        with self.assertRaisesRegex(ValueError, r"\[0, 100\]"):
            CartesianTarget(
                position_m=(0.1, 0.2, 0.3),
                gripper_position=101.0,
            )
        with self.assertRaisesRegex(ValueError, "positive"):
            MotionLimits(max_joint_acceleration_deg_s2=0.0)

    def test_execution_report_validation_and_alias(self) -> None:
        report = ExecutionReport(
            backend="offline-test",
            completed=True,
            planned_sample_count=5,
            samples_commanded=5,
            planned_duration_s=0.2,
            elapsed_s=0.21,
            final_joint_positions_deg=arm_pose(),
            final_gripper_position=10.0,
        )
        self.assertTrue(report.success)
        self.assertEqual(
            ExecutionReport.from_dict(report.to_dict()).to_dict(),
            report.to_dict(),
        )
        with self.assertRaisesRegex(ValueError, "cannot exceed"):
            ExecutionReport(
                backend="bad",
                completed=False,
                planned_sample_count=1,
                samples_commanded=2,
                planned_duration_s=0.0,
                elapsed_s=0.0,
            )


class TrajectoryTests(unittest.TestCase):
    def test_exact_minimum_jerk_duration_formula(self) -> None:
        limits = MotionLimits(
            control_rate_hz=20.0,
            max_joint_speed_deg_s=10.0,
            max_joint_acceleration_deg_s2=1_000_000.0,
            max_gripper_speed_units_s=1_000_000.0,
            max_gripper_acceleration_units_s2=1_000_000.0,
        )
        duration_s = minimum_jerk_segment_duration_s(
            arm_pose(),
            arm_pose(shoulder_pan=20.0),
            10.0,
            10.0,
            limits,
        )
        self.assertAlmostEqual(
            duration_s,
            MINIMUM_JERK_MAX_NORMALIZED_SPEED * 20.0 / 10.0,
        )

        acceleration_limits = MotionLimits(
            max_joint_speed_deg_s=1_000_000.0,
            max_joint_acceleration_deg_s2=5.0,
            max_gripper_speed_units_s=1_000_000.0,
            max_gripper_acceleration_units_s2=1_000_000.0,
        )
        duration_s = minimum_jerk_segment_duration_s(
            arm_pose(),
            arm_pose(elbow_flex=-20.0),
            10.0,
            10.0,
            acceleration_limits,
        )
        self.assertAlmostEqual(
            duration_s,
            math.sqrt(
                MINIMUM_JERK_MAX_NORMALIZED_ACCELERATION
                * 20.0
                / 5.0
            ),
        )

    def test_samples_respect_speed_and_acceleration_and_stop_smoothly(self) -> None:
        limits = MotionLimits(
            control_rate_hz=40.0,
            max_joint_speed_deg_s=8.0,
            max_joint_acceleration_deg_s2=12.0,
            max_gripper_speed_units_s=7.0,
            max_gripper_acceleration_units_s2=14.0,
        )
        waypoint = solved_waypoint(
            (0.25, 0.02, 0.16),
            arm_pose(
                shoulder_pan=18.0,
                shoulder_lift=-11.0,
                elbow_flex=7.0,
                wrist_flex=-5.0,
                wrist_roll=3.0,
            ),
            gripper_position=25.0,
            hold_s=0.12,
        )
        plan = generate_joint_trajectory(
            arm_pose(),
            10.0,
            [waypoint],
            limits,
        )

        for sample in plan.samples:
            for name in ARM_JOINT_NAMES:
                self.assertLessEqual(
                    abs(sample.joint_velocities_deg_s[name]),
                    limits.joint_speed_deg_s(name) + 1e-10,
                )
                self.assertLessEqual(
                    abs(sample.joint_accelerations_deg_s2[name]),
                    limits.joint_acceleration_deg_s2(name) + 1e-10,
                )
            self.assertLessEqual(
                abs(sample.gripper_velocity_units_s),
                limits.max_gripper_speed_units_s + 1e-10,
            )
            self.assertLessEqual(
                abs(sample.gripper_acceleration_units_s2),
                limits.max_gripper_acceleration_units_s2 + 1e-10,
            )

        arrival_index = plan.waypoints[0].arrival_sample_index
        self.assertIsNotNone(arrival_index)
        arrival = plan.samples[arrival_index]  # type: ignore[index]
        self.assertTrue(
            all(value == 0.0 for value in arrival.joint_velocities_deg_s.values())
        )
        self.assertTrue(
            all(
                value == 0.0
                for value in arrival.joint_accelerations_deg_s2.values()
            )
        )
        self.assertEqual(arrival.gripper_velocity_units_s, 0.0)
        self.assertEqual(arrival.gripper_acceleration_units_s2, 0.0)

        expected_hold_steps = math.ceil(0.12 * limits.control_rate_hz)
        self.assertEqual(
            len(plan.samples) - 1 - arrival_index,  # type: ignore[operator]
            expected_hold_steps,
        )
        self.assertTrue(plan.metadata["continuous_time_limits"])
        self.assertTrue(plan.metadata["smooth_stop_at_each_waypoint"])

    def test_segments_are_synchronized_and_stop_at_each_waypoint(self) -> None:
        limits = MotionLimits(
            control_rate_hz=30.0,
            max_joint_speed_deg_s=12.0,
            max_joint_acceleration_deg_s2=30.0,
        )
        waypoints = [
            solved_waypoint(
                (0.20, 0.00, 0.15),
                arm_pose(
                    shoulder_pan=10.0,
                    shoulder_lift=-20.0,
                    elbow_flex=15.0,
                    wrist_flex=8.0,
                    wrist_roll=-4.0,
                ),
                name="one",
            ),
            solved_waypoint(
                (0.22, 0.02, 0.18),
                arm_pose(
                    shoulder_pan=-5.0,
                    shoulder_lift=-10.0,
                    elbow_flex=20.0,
                    wrist_flex=-6.0,
                    wrist_roll=7.0,
                ),
                name="two",
            ),
        ]
        plan = generate_joint_trajectory(
            arm_pose(),
            10.0,
            waypoints,
            limits,
        )

        for result in plan.waypoints:
            sample = plan.samples[result.arrival_sample_index]  # type: ignore[index]
            self.assertEqual(
                dict(sample.joint_positions_deg),
                dict(result.joint_positions_deg),
            )
            self.assertTrue(
                all(
                    velocity == 0.0
                    for velocity in sample.joint_velocities_deg_s.values()
                )
            )
            self.assertTrue(
                all(
                    acceleration == 0.0
                    for acceleration in sample.joint_accelerations_deg_s2.values()
                )
            )

        sample_period_s = 1.0 / limits.control_rate_hz
        for left, right in zip(plan.samples, plan.samples[1:]):
            self.assertAlmostEqual(
                right.time_from_start_s - left.time_from_start_s,
                sample_period_s,
            )

    def test_per_target_mapping_limits_override_base_limits(self) -> None:
        base_limits = MotionLimits(
            control_rate_hz=20.0,
            max_joint_speed_deg_s=100.0,
            max_joint_acceleration_deg_s2=1_000.0,
        )
        mapped_speed = {name: 100.0 for name in ARM_JOINT_NAMES}
        mapped_speed["shoulder_pan"] = 2.0
        target_limits = MotionLimitOverrides(
            max_joint_speed_deg_s=mapped_speed,
        )
        waypoint = solved_waypoint(
            (0.2, 0.0, 0.15),
            arm_pose(shoulder_pan=10.0),
            limits=target_limits,
        )
        plan = generate_joint_trajectory(
            arm_pose(),
            10.0,
            [waypoint],
            base_limits,
        )
        self.assertGreaterEqual(
            plan.waypoints[0].arrival_time_from_start_s,  # type: ignore[arg-type]
            MINIMUM_JERK_MAX_NORMALIZED_SPEED * 10.0 / 2.0,
        )

    def test_partial_target_override_inherits_unspecified_limits(self) -> None:
        base_limits = MotionLimits(
            control_rate_hz=30.0,
            max_joint_speed_deg_s=10.0,
            max_joint_acceleration_deg_s2=2.0,
        )
        target_limits = MotionLimitOverrides(
            max_joint_speed_deg_s={"shoulder_pan": 5.0},
        )
        waypoint = solved_waypoint(
            (0.2, 0.0, 0.15),
            arm_pose(shoulder_pan=10.0),
            limits=target_limits,
        )
        plan = generate_joint_trajectory(
            arm_pose(),
            10.0,
            [waypoint],
            base_limits,
        )

        self.assertTrue(
            all(
                abs(sample.joint_accelerations_deg_s2["shoulder_pan"])
                <= 2.0 + 1e-9
                for sample in plan.samples
            )
        )

    def test_plan_json_round_trip_and_lerobot_actions(self) -> None:
        waypoint = solved_waypoint(
            (0.2, 0.0, 0.15),
            arm_pose(
                shoulder_pan=2.0,
                shoulder_lift=-3.0,
                elbow_flex=4.0,
                wrist_flex=-5.0,
                wrist_roll=6.0,
            ),
            gripper_position=20.0,
        )
        plan = generate_joint_trajectory(
            arm_pose(),
            10.0,
            [waypoint],
            MotionLimits(control_rate_hz=20.0),
            metadata={"source": "unit-test"},
        )
        restored = MotionPlan.from_json(plan.to_json())
        self.assertEqual(restored.to_dict(), plan.to_dict())
        self.assertEqual(
            set(restored.to_lerobot_actions()[-1]),
            {
                "shoulder_pan.pos",
                "shoulder_lift.pos",
                "elbow_flex.pos",
                "wrist_flex.pos",
                "wrist_roll.pos",
                "gripper.pos",
            },
        )
        self.assertEqual(
            restored.to_lerobot_actions()[-1]["gripper.pos"],
            20.0,
        )

    def test_unconverged_waypoint_is_not_actuatable(self) -> None:
        waypoint = solved_waypoint(
            (0.2, 0.0, 0.15),
            arm_pose(),
        )
        unconverged = WaypointResult(
            target=waypoint.target,
            joint_positions_deg=waypoint.joint_positions_deg,
            gripper_position=waypoint.gripper_position,
            achieved_position_m=(0.3, 0.0, 0.15),
            position_error_m=0.1,
            ik_iterations=40,
            converged=False,
        )
        with self.assertRaisesRegex(ValueError, "unconverged"):
            generate_joint_trajectory(
                arm_pose(),
                10.0,
                [unconverged],
                MotionLimits(),
            )


if __name__ == "__main__":
    unittest.main()
