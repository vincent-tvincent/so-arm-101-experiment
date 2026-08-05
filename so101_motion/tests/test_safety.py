from __future__ import annotations

import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

from so101_motion.safety import (
    AdaptiveSegmentCheckOptions,
    WristCameraSafetyBoundary,
)


class FakeKinematics:
    target_frame_name = "gripper_frame_link"

    def __init__(self, urdf_path: Path) -> None:
        self.urdf_path = urdf_path

    def _relative_transform(self, joints) -> np.ndarray:
        shoulder_lift = float(joints["shoulder_lift"])
        wrist_flex = float(joints["wrist_flex"])
        wrist_roll = math.radians(float(joints["wrist_roll"]))
        elevation = math.radians(30.0 + wrist_flex)

        tool = np.array(
            [
                math.cos(elevation) * math.cos(wrist_roll),
                math.cos(elevation) * math.sin(wrist_roll),
                -math.sin(elevation),
            ]
        )
        side = np.array([-tool[1], tool[0], 0.0])
        side /= np.linalg.norm(side)
        up = np.cross(tool, side)
        transform = np.eye(4)
        transform[:3, :3] = np.column_stack((side, up, tool))
        transform[:3, 3] = [shoulder_lift * 0.01, 0.0, 0.0]
        return transform

    def forward(self, joints) -> np.ndarray:
        return self._relative_transform(joints)

    def forward_frame(self, joints, frame_name: str) -> np.ndarray:
        if frame_name != "shoulder_link":
            raise ValueError(frame_name)
        return np.eye(4)

    def forward_relative_to(
        self,
        joints,
        reference_frame_name: str,
    ) -> np.ndarray:
        if reference_frame_name != "shoulder_link":
            raise ValueError(reference_frame_name)
        return self._relative_transform(joints)


def pose(
    *,
    shoulder_pan: float = 0.0,
    shoulder_lift: float = 0.0,
    wrist_flex: float = 0.0,
    wrist_roll: float = 0.0,
) -> dict[str, float]:
    return {
        "shoulder_pan": shoulder_pan,
        "shoulder_lift": shoulder_lift,
        "elbow_flex": 0.0,
        "wrist_flex": wrist_flex,
        "wrist_roll": wrist_roll,
    }


class WristCameraSafetyBoundaryTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temp = tempfile.TemporaryDirectory()
        self.urdf = Path(self.temp.name) / "robot.urdf"
        self.urdf.write_text("<robot name='fake'/>")
        self.calibration = Path(self.temp.name) / "calibration.json"
        self.calibration.write_text('{"calibration": "first"}')
        self.kinematics = FakeKinematics(self.urdf)
        self.boundary = WristCameraSafetyBoundary.from_contact_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(),
            position_radius_m=0.02,
            motor_calibration_path=self.calibration,
            segment_check=AdaptiveSegmentCheckOptions(
                max_joint_step_deg=0.25
            ),
        )

    def tearDown(self) -> None:
        self.temp.cleanup()

    def test_near_and_more_downward_is_hazardous(self) -> None:
        result = self.boundary.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_flex=1.0),
        )
        self.assertTrue(result.hazardous)
        self.assertTrue(result.inside_position_neighborhood)
        self.assertGreater(result.additional_downward_deg, 0.99)

    def test_far_or_less_downward_is_safe(self) -> None:
        far = self.boundary.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(shoulder_lift=3.0, wrist_flex=1.0),
        )
        up = self.boundary.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_flex=-1.0),
        )
        self.assertFalse(far.hazardous)
        self.assertFalse(far.inside_position_neighborhood)
        self.assertFalse(up.hazardous)
        self.assertFalse(up.more_downward_than_contact)

    def test_wrist_roll_does_not_change_downward_tilt(self) -> None:
        zero = self.boundary.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_roll=0.0),
        )
        rolled = self.boundary.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_roll=90.0),
        )
        self.assertAlmostEqual(
            zero.downward_elevation_deg,
            rolled.downward_elevation_deg,
        )
        self.assertFalse(rolled.hazardous)

    def test_symmetric_wrist_roll_gate_only_rejects_danger_zone(self) -> None:
        gated = WristCameraSafetyBoundary.from_contact_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_roll=90.0),
            position_radius_m=0.02,
            motor_calibration_path=self.calibration,
            safe_wrist_roll_center_deg=0.0,
            minimum_dangerous_wrist_roll_deviation_deg=45.0,
        )

        centered = gated.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_flex=1.0, wrist_roll=0.0),
        )
        danger_right = gated.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_flex=1.0, wrist_roll=50.0),
        )
        danger_left = gated.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_flex=1.0, wrist_roll=-50.0),
        )

        self.assertTrue(centered.inside_position_neighborhood)
        self.assertTrue(centered.more_downward_than_contact)
        self.assertFalse(centered.inside_dangerous_wrist_roll_zone)
        self.assertFalse(centered.hazardous)
        self.assertTrue(danger_right.inside_dangerous_wrist_roll_zone)
        self.assertTrue(danger_right.hazardous)
        self.assertTrue(danger_left.inside_dangerous_wrist_roll_zone)
        self.assertTrue(danger_left.hazardous)

    def test_measured_wrist_roll_arc_rejects_only_between_edges(self) -> None:
        gated = WristCameraSafetyBoundary.from_contact_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_roll=90.0),
            position_radius_m=0.02,
            motor_calibration_path=self.calibration,
            dangerous_wrist_roll_endpoint_a_deg=90.0,
            dangerous_wrist_roll_endpoint_b_deg=150.0,
        )

        below_arc = gated.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_flex=1.0, wrist_roll=35.0),
        )
        inside_arc = gated.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_flex=1.0, wrist_roll=120.0),
        )
        above_arc = gated.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_flex=1.0, wrist_roll=160.0),
        )

        self.assertFalse(below_arc.inside_dangerous_wrist_roll_zone)
        self.assertFalse(below_arc.hazardous)
        self.assertTrue(inside_arc.inside_dangerous_wrist_roll_zone)
        self.assertTrue(inside_arc.hazardous)
        self.assertFalse(above_arc.inside_dangerous_wrist_roll_zone)
        self.assertFalse(above_arc.hazardous)

    def test_measured_wrist_roll_arc_handles_angle_wraparound(self) -> None:
        gated = WristCameraSafetyBoundary.from_contact_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_roll=170.0),
            position_radius_m=0.02,
            dangerous_wrist_roll_endpoint_a_deg=170.0,
            dangerous_wrist_roll_endpoint_b_deg=-170.0,
        )
        wrapped_inside = gated.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_flex=1.0, wrist_roll=180.0),
        )
        outside = gated.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(wrist_flex=1.0, wrist_roll=0.0),
        )
        self.assertTrue(wrapped_inside.hazardous)
        self.assertFalse(outside.hazardous)

    def test_base_pan_does_not_change_relative_contact_assessment(self) -> None:
        original = self.boundary.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(shoulder_pan=0.0),
        )
        rotated = self.boundary.assess_joint_pose(
            self.kinematics,  # type: ignore[arg-type]
            pose(shoulder_pan=90.0),
        )
        self.assertAlmostEqual(
            original.distance_from_contact_m,
            rotated.distance_from_contact_m,
        )
        self.assertAlmostEqual(
            original.downward_elevation_deg,
            rotated.downward_elevation_deg,
        )

    def test_adaptive_segment_catches_unsafe_midpoint(self) -> None:
        result = self.boundary.assess_joint_segment(
            self.kinematics,  # type: ignore[arg-type]
            pose(shoulder_lift=-3.0, wrist_flex=1.0),
            pose(shoulder_lift=3.0, wrist_flex=1.0),
        )
        self.assertTrue(result.hazardous)
        self.assertIsNotNone(result.first_hazard)
        self.assertGreater(result.checked_pose_count, 2)

    def test_json_round_trip(self) -> None:
        restored = WristCameraSafetyBoundary.from_json(
            self.boundary.to_json()
        )
        self.assertEqual(restored.to_dict(), self.boundary.to_dict())

    def test_model_change_invalidates_boundary(self) -> None:
        self.urdf.write_text("<robot name='changed'/>")
        with self.assertRaisesRegex(ValueError, "hash mismatch"):
            self.boundary.assess_joint_pose(
                self.kinematics,  # type: ignore[arg-type]
                pose(),
            )

    def test_edited_contact_geometry_is_rejected(self) -> None:
        payload = self.boundary.to_dict()
        payload["contact_ee_position_in_reference_m"] = [
            1.0,
            2.0,
            3.0,
        ]
        edited = WristCameraSafetyBoundary.from_dict(payload)
        with self.assertRaisesRegex(
            ValueError,
            "does not match FK",
        ):
            edited.validate_kinematics(
                self.kinematics  # type: ignore[arg-type]
            )

    def test_motor_calibration_change_invalidates_boundary(self) -> None:
        self.boundary.validate_motor_calibration(self.calibration)
        self.calibration.write_text('{"calibration": "changed"}')
        with self.assertRaisesRegex(
            ValueError,
            "motor-calibration hash mismatch",
        ):
            self.boundary.validate_motor_calibration(self.calibration)

    def test_invalid_radius_and_axis_are_rejected(self) -> None:
        with self.assertRaisesRegex(ValueError, "greater than zero"):
            WristCameraSafetyBoundary.from_contact_pose(
                self.kinematics,  # type: ignore[arg-type]
                pose(),
                position_radius_m=0.0,
            )
        with self.assertRaisesRegex(ValueError, "non-zero length"):
            WristCameraSafetyBoundary(
                contact_joint_positions_deg=pose(),
                contact_ee_position_in_reference_m=(0.0, 0.0, 0.0),
                contact_tool_direction_in_reference=(0.0, 0.0, 0.0),
                position_radius_m=0.02,
                urdf_sha256=self.boundary.urdf_sha256,
            )
        with self.assertRaisesRegex(ValueError, "cannot exceed"):
            AdaptiveSegmentCheckOptions(max_joint_step_deg=0.251)
        with self.assertRaisesRegex(ValueError, "must both be set"):
            WristCameraSafetyBoundary.from_contact_pose(
                self.kinematics,  # type: ignore[arg-type]
                pose(wrist_roll=90.0),
                safe_wrist_roll_center_deg=0.0,
            )
        with self.assertRaisesRegex(
            ValueError,
            "contact wrist_roll must lie inside",
        ):
            WristCameraSafetyBoundary.from_contact_pose(
                self.kinematics,  # type: ignore[arg-type]
                pose(wrist_roll=20.0),
                safe_wrist_roll_center_deg=0.0,
                minimum_dangerous_wrist_roll_deviation_deg=45.0,
            )
        with self.assertRaisesRegex(ValueError, "must both be set"):
            WristCameraSafetyBoundary.from_contact_pose(
                self.kinematics,  # type: ignore[arg-type]
                pose(wrist_roll=90.0),
                dangerous_wrist_roll_endpoint_a_deg=90.0,
            )
        with self.assertRaisesRegex(ValueError, "less than 180"):
            WristCameraSafetyBoundary.from_contact_pose(
                self.kinematics,  # type: ignore[arg-type]
                pose(wrist_roll=90.0),
                dangerous_wrist_roll_endpoint_a_deg=0.0,
                dangerous_wrist_roll_endpoint_b_deg=180.0,
            )

    def test_json_schema_types_are_strict(self) -> None:
        payload = self.boundary.to_dict()
        payload["schema_version"] = True
        with self.assertRaisesRegex(ValueError, "integer 1"):
            WristCameraSafetyBoundary.from_dict(payload)

        payload = self.boundary.to_dict()
        payload["reference_frame_name"] = 123
        with self.assertRaisesRegex(ValueError, "must be a string"):
            WristCameraSafetyBoundary.from_dict(payload)

    def test_fixed_base_reference_frame_is_rejected(self) -> None:
        payload = self.boundary.to_dict()
        payload["reference_frame_name"] = "base_link"
        with self.assertRaisesRegex(
            ValueError,
            "rotating base-joint frame 'shoulder_link'",
        ):
            WristCameraSafetyBoundary.from_dict(payload)


if __name__ == "__main__":
    unittest.main()
