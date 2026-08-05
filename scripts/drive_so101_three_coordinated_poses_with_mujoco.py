#!/usr/bin/env python3
"""Move an SO-101 through three coordinated multi-joint Cartesian poses.

Each pose combines world X, Y, and Z displacement so position-only IK must
visibly move at least four arm joints by 2 degrees or more. The arm returns to
its ready pose between excursions. MuJoCo mirrors measured hardware positions.

The default mode is simulation-only preview. Physical motion requires
``--execute``, a serial port, matching calibration, and typed confirmation.
Use ``--check`` first and ``--stage-only`` before the full real run. A
successful physical run returns to the measured starting pose before torque is
disabled.
"""

from __future__ import annotations

import numpy as np

import drive_so101_waypoints_with_mujoco as controller


controller.DEMO_DESCRIPTION = __doc__
controller.DEFAULT_MAX_JOINT_TRAVEL_DEG = 35.0
controller.DEFAULT_MAX_SETTLING_OFFSET_DEG = 4.0
controller.MIN_VISIBLE_JOINTS_PER_WAYPOINT = 4
controller.VISIBLE_JOINT_DELTA_DEG = 2.0

controller.IK_READY_POSE.clear()
controller.IK_READY_POSE.update(
    {
        "shoulder_pan": 0.0,
        "shoulder_lift": -50.0,
        "elbow_flex": 65.0,
        "wrist_flex": 0.0,
        "wrist_roll": 0.0,
        "gripper": 50.0,
    }
)

center = np.zeros(3)
controller.CARTESIAN_OFFSETS_M.clear()
controller.CARTESIAN_OFFSETS_M.extend(
    [
        ("start", center.copy()),
        (
            "pose_1_forward_left_up",
            np.array([0.035, 0.030, 0.025]),
        ),
        ("return_to_start", center.copy()),
        (
            "pose_2_back_right_up",
            np.array([-0.030, -0.030, 0.020]),
        ),
        ("return_to_start", center.copy()),
        (
            "pose_3_forward_right_down",
            np.array([0.025, -0.035, -0.030]),
        ),
        ("return_to_start", center.copy()),
    ]
)


if __name__ == "__main__":
    raise SystemExit(controller.main())
