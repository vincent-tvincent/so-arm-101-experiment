#!/usr/bin/env python3
"""Move an SO-101 through six larger Cartesian excursions with MuJoCo mirroring.

This profile stages the arm at a more open pose, then moves the gripper 40 mm
in the positive and negative world X, Y, and Z directions. It returns to the
center pose between excursions so the robot never jumps directly between
opposite workspace extremes.

The default mode is simulation-only preview. Physical motion still requires
``--execute``, a serial port, matching calibration, and typed confirmation.
Use ``--check`` before preview and ``--stage-only`` before the full real run.
A successful physical run returns to the measured starting pose before torque
is disabled.
"""

from __future__ import annotations

import numpy as np

import drive_so101_waypoints_with_mujoco as controller


controller.DEMO_DESCRIPTION = __doc__
controller.DEFAULT_MAX_JOINT_TRAVEL_DEG = 40.0
controller.DEFAULT_MAX_SETTLING_OFFSET_DEG = 4.0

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
        ("forward_x_40mm", np.array([0.040, 0.0, 0.0])),
        ("return_to_start", center.copy()),
        ("back_x_40mm", np.array([-0.040, 0.0, 0.0])),
        ("return_to_start", center.copy()),
        ("left_y_40mm", np.array([0.0, 0.040, 0.0])),
        ("return_to_start", center.copy()),
        ("right_y_40mm", np.array([0.0, -0.040, 0.0])),
        ("return_to_start", center.copy()),
        ("up_z_40mm", np.array([0.0, 0.0, 0.040])),
        ("return_to_start", center.copy()),
        ("down_z_40mm", np.array([0.0, 0.0, -0.040])),
        ("return_to_start", center.copy()),
    ]
)


if __name__ == "__main__":
    raise SystemExit(controller.main())
