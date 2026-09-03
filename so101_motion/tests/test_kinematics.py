from __future__ import annotations

import unittest
from pathlib import Path

import numpy as np

from so101_motion.kinematics import IKOptions, IKPlanningError, SO101MotionPlanner
from so101_motion.models import CartesianTarget, MotionLimits


WORKSPACE = Path(__file__).resolve().parents[2]
URDF = WORKSPACE / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf"
START_JOINTS = np.array([0.0, -50.0, 65.0, 0.0, 0.0])
START_GRIPPER = 3.0


class SO101MotionPlannerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.planner = SO101MotionPlanner(URDF)
        cls.start_pose = cls.planner.forward(
            np.concatenate([START_JOINTS, [START_GRIPPER]])
        )

    def test_forward_uses_expected_xyz_transform(self) -> None:
        pose = self.planner.forward(START_JOINTS)
        self.assertEqual(pose.shape, (4, 4))
        np.testing.assert_allclose(pose[3], [0.0, 0.0, 0.0, 1.0])
        self.assertTrue(np.all(np.isfinite(pose)))

    def test_multi_frame_fk_includes_normalized_gripper_joint(self) -> None:
        closed = {name: float(value) for name, value in zip(
            (*self.planner.joint_names, "gripper"),
            (*START_JOINTS, 0.0),
            strict=True,
        )}
        opened = {**closed, "gripper": 100.0}
        frames = ("base_link", "gripper_frame_link", "moving_jaw_so101_v1_link")

        closed_frames = self.planner.forward_frames_with_gripper(closed, frames)
        opened_frames = self.planner.forward_frames_with_gripper(opened, frames)

        self.assertEqual(set(closed_frames), set(frames))
        self.assertTrue(all(transform.shape == (4, 4) for transform in closed_frames.values()))
        np.testing.assert_allclose(closed_frames["base_link"], opened_frames["base_link"])
        self.assertFalse(np.allclose(
            closed_frames["moving_jaw_so101_v1_link"][:3, :3],
            opened_frames["moving_jaw_so101_v1_link"][:3, :3],
        ))

    def test_end_effector_pose_relative_to_rotating_base_joint_is_pan_invariant(
        self,
    ) -> None:
        first = START_JOINTS.copy()
        rotated = START_JOINTS.copy()
        rotated[0] = 45.0

        relative_first = self.planner.forward_relative_to(
            first,
            "shoulder_link",
        )
        relative_rotated = self.planner.forward_relative_to(
            rotated,
            "shoulder_link",
        )

        np.testing.assert_allclose(
            relative_rotated,
            relative_first,
            atol=1e-9,
        )
        self.assertFalse(
            np.allclose(
                self.planner.forward(rotated),
                self.planner.forward(first),
            )
        )

    def test_plan_to_returns_timed_lerobot_actions(self) -> None:
        target_xyz = self.start_pose[:3, 3] + np.array([0.005, 0.0, 0.0])
        plan = self.planner.plan_to(
            target_xyz,
            start_joint_positions_deg=START_JOINTS,
            start_gripper_position=START_GRIPPER,
            limits=MotionLimits(
                control_rate_hz=20.0,
                max_joint_speed_deg_s=15.0,
                max_joint_acceleration_deg_s2=30.0,
            ),
            ik_options=IKOptions(max_joint_travel_deg=15.0),
        )

        self.assertGreater(plan.duration_s, 0.0)
        self.assertLessEqual(plan.final_position_error_m, 0.0005)
        self.assertEqual(
            set(plan.final_sample.to_lerobot_action()),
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
            plan.metadata["kinematics_backend"],
            "lerobot.model.RobotKinematics",
        )

    def test_plan_path_solves_each_xyz_in_order(self) -> None:
        origin = self.start_pose[:3, 3]
        targets = [
            CartesianTarget(
                position_m=tuple(origin + np.array([0.004, 0.0, 0.0])),
                name="x",
            ),
            CartesianTarget(
                position_m=tuple(origin + np.array([0.004, 0.004, 0.0])),
                name="xy",
                hold_s=0.1,
            ),
        ]
        plan = self.planner.plan_path(
            targets,
            start_joint_positions_deg=START_JOINTS,
            start_gripper_position=START_GRIPPER,
            ik_options=IKOptions(max_joint_travel_deg=15.0),
        )

        self.assertEqual(
            [waypoint.target.name for waypoint in plan.waypoints],
            ["x", "xy"],
        )
        self.assertTrue(all(waypoint.converged for waypoint in plan.waypoints))
        self.assertTrue(
            all(
                waypoint.position_error_m <= 0.0005
                for waypoint in plan.waypoints
            )
        )

    def test_position_ik_can_project_a_locked_wrist_roll(self) -> None:
        seed = START_JOINTS.copy()
        seed[4] = 12.3
        start = self.planner.forward(
            np.concatenate([seed, [START_GRIPPER]])
        )
        target = CartesianTarget(
            position_m=tuple(start[:3, 3] + np.array([0.0, 0.002, 0.0])),
            name="locked_wrist_y_jog",
        )

        solved = self.planner.solve_target(
            target,
            seed_joint_positions_deg=seed,
            seed_gripper_position=START_GRIPPER,
            options=IKOptions(
                max_iterations=40,
                max_joint_travel_deg=20.0,
                locked_joint_positions_deg={"wrist_roll": 12.3},
            ),
        )

        self.assertAlmostEqual(
            solved.joint_positions_deg["wrist_roll"], 12.3, places=12
        )
        self.assertLessEqual(solved.position_error_m, 0.0005)

    def test_generated_target_margin_escape_only_moves_inward(self) -> None:
        seed = START_JOINTS.copy()
        wrist_index = self.planner.joint_names.index("wrist_flex")
        _, wrist_upper = self.planner.joint_limits_deg["wrist_flex"]
        seed[wrist_index] = wrist_upper - 1.2
        inward = seed.copy()
        inward[wrist_index] -= 0.1
        outward = seed.copy()
        outward[wrist_index] += 0.1
        options = IKOptions(
            joint_limit_margin_deg=5.0,
            allow_joint_margin_escape_from_seed=True,
        )

        self.planner._validate_generated_joints(
            inward, seed, options, "inward_margin_escape"
        )
        with self.assertRaisesRegex(IKPlanningError, "wrist_flex"):
            self.planner._validate_generated_joints(
                outward, seed, options, "outward_margin_entry"
            )
        with self.assertRaisesRegex(IKPlanningError, "wrist_flex"):
            self.planner._validate_generated_joints(
                inward, seed, IKOptions(joint_limit_margin_deg=5.0), "strict"
            )

    def test_cartesian_plan_rejects_out_of_model_start_by_default(self) -> None:
        folded = np.array([0.09, -105.23, 95.96, 73.98, 0.22])
        folded_pose = self.planner.forward(
            np.concatenate([folded, [START_GRIPPER]])
        )
        with self.assertRaisesRegex(
            IKPlanningError,
            "outside the URDF joint limits",
        ):
            self.planner.plan_to(
                folded_pose[:3, 3] + np.array([0.0, 0.0, 0.001]),
                start_joint_positions_deg=folded,
                start_gripper_position=START_GRIPPER,
            )

    def test_unreachable_target_raises(self) -> None:
        with self.assertRaisesRegex(IKPlanningError, "did not converge"):
            self.planner.plan_to(
                (5.0, 5.0, 5.0),
                start_joint_positions_deg=START_JOINTS,
                start_gripper_position=START_GRIPPER,
                ik_options=IKOptions(max_iterations=5),
            )

    def test_orientation_target_requires_nonzero_weight(self) -> None:
        with self.assertRaisesRegex(
            ValueError,
            "orientation_weight",
        ):
            self.planner.plan_to(
                self.start_pose[:3, 3],
                start_joint_positions_deg=START_JOINTS,
                start_gripper_position=START_GRIPPER,
                orientation_rotvec_rad=(0.0, 0.0, 0.0),
            )

    def test_named_hardware_observation_can_seed_planning_directly(self) -> None:
        observation = {
            name: float(value)
            for name, value in zip(
                (
                    "shoulder_pan",
                    "shoulder_lift",
                    "elbow_flex",
                    "wrist_flex",
                    "wrist_roll",
                ),
                START_JOINTS,
                strict=True,
            )
        }
        observation["gripper"] = START_GRIPPER
        plan = self.planner.plan_to(
            self.start_pose[:3, 3] + np.array([0.0, 0.001, 0.0]),
            start_joint_positions_deg=observation,
            ik_options=IKOptions(max_joint_travel_deg=5.0),
        )

        self.assertEqual(
            plan.samples[0].gripper_position,
            START_GRIPPER,
        )
        np.testing.assert_allclose(
            self.planner.forward(observation),
            self.start_pose,
        )


if __name__ == "__main__":
    unittest.main()
