# SO-101 FK and IK README

This note records the local forward-kinematics and inverse-kinematics workflow
for the Waveshare SO-ARM101 setup in this workspace.

Verified on July 21, 2026, on macOS with:

- LeRobot `0.6.0`
- `placo`
- Pinocchio `3.4.0`
- Official SO-ARM model:
  `SO-ARM100/Simulation/SO101/so101_new_calib.urdf`

The FK/IK test described here is offline only. It does not open a serial port,
enable torque, read calibration from the physical arm, or move hardware.

## Environment

Start from the workspace root and activate the existing virtual environment:

```bash
cd "/Users/vincentpu/Library/CloudStorage/OneDrive-个人/so-arm"
source .venv/bin/activate
```

Check the installed LeRobot version:

```bash
python -c 'import importlib.metadata as m; print(m.version("lerobot"))'
```

Check that the kinematics dependencies import:

```bash
python - <<'PY'
import pinocchio
import placo
from lerobot.model.kinematics import RobotKinematics

print("pinocchio", pinocchio.__version__)
print("placo import ok")
print("RobotKinematics import ok")
PY
```

## Model Files

The offline FK/IK test uses the URDF:

```text
SO-ARM100/Simulation/SO101/so101_new_calib.urdf
```

This is separate from the MuJoCo visualization scene:

```text
SO-ARM100/Simulation/SO101/scene.xml
```

Use the URDF for `RobotKinematics`. Use the MJCF `scene.xml` for MuJoCo.

## Run the FK/IK Test

Run the checked-in validation script:

```bash
python scripts/test_so101_kinematics.py
```

The script performs this round trip:

1. Load the official SO-101 URDF.
2. Build a `RobotKinematics` instance targeting `gripper_frame_link`.
3. Compute FK from a known reachable joint vector.
4. Solve IK from a different seed joint vector.
5. Recompute FK from the IK result.
6. Fail if the recovered pose differs from the target beyond tolerance.

Expected high-level result:

```text
Result: PASS
```

The verified local run recovered the target with zero reported position and
orientation error.

## Joint Convention

The script gives LeRobot five arm joints:

```text
shoulder_pan
shoulder_lift
elbow_flex
wrist_flex
wrist_roll
```

The sixth value is the gripper. It is included in the test vector so the command
shape matches the SO-101 six-value convention, but it does not determine the
target end-effector frame pose. The test checks that the gripper value is passed
through unchanged.

Default FK target in degrees:

```text
[10, -20, 30, 15, 5, 25]
```

Default IK seed in degrees:

```text
[0, 0, 0, 0, 0, 25]
```

## FK Command

There is not a separate LeRobot CLI command for SO-101 FK in this environment.
Use the local script:

```bash
python scripts/test_so101_kinematics.py
```

The FK part is implemented by:

```python
target_pose = kinematics.forward_kinematics(TARGET_JOINTS_DEG)
```

The script prints:

- the URDF path;
- the arm joint names;
- the FK input joint vector in degrees;
- the FK end-effector position in meters;
- the full 4x4 end-effector transform.

## IK Command

There is not a separate LeRobot CLI command for SO-101 IK in this environment.
Use the same local script:

```bash
python scripts/test_so101_kinematics.py
```

The IK part is implemented by:

```python
ik_joints = kinematics.inverse_kinematics(
    current_joint_pos=ik_joints,
    desired_ee_pose=target_pose,
    position_weight=1.0,
    orientation_weight=0.01,
)
```

`RobotKinematics.inverse_kinematics()` performs one numerical update per call.
The local script repeats it 20 times by default because the test seed is
deliberately far from the target.

Change the iteration count with:

```bash
python scripts/test_so101_kinematics.py --iterations 40
```

## SO-101 Jacobian

For the five pose-controlling joints, use the world-aligned geometric Jacobian

```text
                    shoulder  shoulder  elbow   wrist   wrist
                    pan       lift      flex    flex    roll
                 [ -0.05156   0.02227  -0.09133 -0.07331 -0.00115 ]  vx
                 [ -0.28837  -0.00393   0.01611  0.01293 -0.00780 ]  vy
J(q) =           [ ~0        -0.26254  -0.27473 -0.14098  0.00047 ]  vz
                 [ ~0         0.17364   0.17364  0.17364 -0.89254 ]  wx
                 [ ~0         0.98481   0.98481  0.98481  0.15737 ]  wy
                 [ -1.00000  ~0         ~0        ~0       0.42261 ]  wz
```

This numerical matrix is for the default test pose
`[10, -20, 30, 15, 5]` degrees and the `gripper_frame_link` target. The first
three rows have units of meters per radian. The final three rows describe the
world-axis angular velocity per radian.

Every revolute joint has local URDF axis `[0, 0, 1]`. Forward kinematics rotates
that local axis into the world frame:

```text
z_i = R_world_joint_i [0, 0, 1]
```

For joint world position `p_i` and gripper position `p_ee`, its Jacobian column
is:

```text
J_i = [ z_i x (p_ee - p_i) ]
      [          z_i          ]
```

At the default test pose, the gripper position is approximately
`[0.327203, -0.051556, 0.139215]` meters. The world-space joint axes are:

```text
shoulder_pan:  [ 0.00000,  0.00000, -1.00000]
shoulder_lift: [ 0.17364,  0.98481,  0.00000]
elbow_flex:    [ 0.17364,  0.98481,  0.00000]
wrist_flex:    [ 0.17364,  0.98481,  0.00000]
wrist_roll:    [-0.89254,  0.15737,  0.42261]
```

The lift, elbow-flex, and wrist-flex axes are parallel pitch axes, which is why
their last three Jacobian entries match. The wrist-roll position entries are
small because the target frame lies close to the wrist-roll axis: rolling
primarily changes orientation rather than position.

The differential relationship is:

```text
[delta position    ]       [delta shoulder_pan ]
[delta orientation ] ~= J  [delta shoulder_lift]
                              [delta elbow_flex   ]
                              [delta wrist_flex   ]
                              [delta wrist_roll   ]
```

At this pose, the `6 x 5` Jacobian has rank 5 and its `3 x 5` position block has
rank 3. The arm can therefore make arbitrary infinitesimal position corrections
locally, but five joints cannot independently satisfy every possible
six-dimensional position-and-orientation change. The IK solver uses a weighted
soft task to find a best-fit joint update and then rebuilds the Jacobian at the
new pose.

## Tolerances

Default pass/fail thresholds:

```text
position error <= 0.1 mm
orientation error <= 0.1 deg
gripper value preserved
```

Override them when debugging numerical behavior:

```bash
python scripts/test_so101_kinematics.py \
  --position-tolerance-mm 0.5 \
  --rotation-tolerance-deg 0.5
```

## Use a Different URDF

Pass another URDF path explicitly:

```bash
python scripts/test_so101_kinematics.py \
  --urdf SO-ARM100/Simulation/SO101/so101_old_calib.urdf
```

Use this only when you intentionally want to compare model variants. The default
for this workspace is `so101_new_calib.urdf`.

## Visualization

For static URDF visualization:

```bash
rerun SO-ARM100/Simulation/SO101/so101_new_calib.urdf
```

For official MuJoCo MJCF visualization:

```bash
python -m mujoco.viewer \
  --mjcf="/Users/vincentpu/Library/CloudStorage/OneDrive-个人/so-arm/SO-ARM100/Simulation/SO101/scene.xml"
```

Do not load `scene.xml` in Rerun. It is MJCF, not URDF.

## Physical Waypoints Mirrored in MuJoCo

Added and checked offline on July 26, 2026:

```text
scripts/drive_so101_waypoints_with_mujoco.py
```

The folded storage/rest pose places some joints close to their limits, so the
example first stages slowly to a centered IK-ready pose:

```text
[shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll]
[0, -60, 85, 0, 0] degrees
```

The gripper remains at its measured value. From the measured IK-ready pose, the
script computes the gripper pose, creates 15 mm Cartesian targets in the world
`x`, `y`, and `z` directions, and solves each target with `RobotKinematics`.
During physical execution, every control update reads the latest measured pose,
builds a slow reference trajectory for all five arm joints, and sends every
joint together in one LeRobot action. The MuJoCo model is updated from the same
measured `Present_Position` values rather than merely showing commanded
targets.

The default Cartesian sequence is:

```text
measured folded/storage pose
→ centered IK-ready pose
→ ready + [15 mm, 0, 0]
→ ready + [0, 15 mm, 0]
→ ready + [0, 0, 15 mm]
→ centered IK-ready pose
→ exact measured folded/storage pose captured at startup
→ disable torque
```

This is position-only IK by default (`--orientation-weight=0`). The five-joint
arm is allowed to change gripper orientation while reaching each position.
Pass a small nonzero orientation weight only when that tradeoff is intentional.

Run the non-GUI dependency, model, joint-mapping, and limit check:

```bash
.venv/bin/python scripts/drive_so101_waypoints_with_mujoco.py --check
```

Preview the same waypoint pattern without connecting hardware:

```bash
.venv/bin/mjpython scripts/drive_so101_waypoints_with_mujoco.py
```

On macOS, `mjpython` is required for the passive MuJoCo viewer.

Physical execution requires all of the following:

- recheck the follower serial port;
- an existing matching calibration file;
- a clear workspace and access to power;
- the explicit `--execute` option;
- typing `MOVE SO101` at the safety prompt.

Example physical command after those checks:

```bash
.venv/bin/mjpython scripts/drive_so101_waypoints_with_mujoco.py \
  --execute \
  --port=/dev/cu.usbmodem5B610368921 \
  --robot-id=waveshare_follower
```

For a lower-risk staging diagnostic, stop after reaching the ready pose instead
of continuing into the Cartesian waypoints:

```bash
.venv/bin/mjpython scripts/drive_so101_waypoints_with_mujoco.py \
  --execute \
  --stage-only \
  --port=/dev/cu.usbmodem5B610368921 \
  --robot-id=waveshare_follower \
  --calibration-dir=calibration/so_follower
```

The example defaults to 40 IK updates per target, a 0.5 mm IK acceptance
tolerance, at most 25 degrees of IK travel from the measured ready pose, 10
degrees per second, 20 control updates per second, a 5-degree LeRobot
relative-target safety clip, a 0.8-degree maximum reference step, a
0.75-degree arrival tolerance, an 8-second no-progress cutoff, a 180-second
per-target timeout, and a 5-degree margin inside the MJCF joint limits. The
reference normally advances by 0.5 degrees per update at those defaults. If a
loaded joint lags, its bounded goal lead can grow to 5 degrees so the
position-controlled servo can produce more effort than it could with the old
0.8-degree measured-position lead. Joint positions print once per second. If
any required joint fails to reduce its error by at least 0.25 degrees for 8
seconds, the script aborts and disconnects with torque disabled.
The pre-staging pose is a calibrated hardware observation, so it is not
rejected against the narrower MuJoCo joint ranges or an arbitrary total-travel
cap. The script reports a warning if the observation lies outside the model,
then validates the generated ready pose and nominal Cartesian waypoints before
sending the first staging command. Each command remains rate-limited and
bounded relative to the latest measurement. After reaching the measured ready
pose, the script recomputes its waypoints from that pose.

It disconnects with torque disabled after completion, viewer closure, Ctrl-C,
or an error. On interruption it does not attempt an automatic return motion.
After a successful full or `--stage-only` run, it slowly returns all five arm
joints together to the exact measured pose captured immediately after
connection, then disables torque. Settling compensation is disabled for this
final fold so a starting pose outside or near a hard model limit cannot receive
an intentional target overshoot.

On July 26, the folded rest pose was read without motion as approximately:

```text
shoulder_pan   -5.36 deg
shoulder_lift -93.54 deg
elbow_flex     96.13 deg
wrist_flex      3.91 deg
wrist_roll     -9.10 deg
gripper         3.36 percent
```

Earlier revisions rejected measured storage poses against the MJCF soft or hard
limits. A July 27 run exposed why that is incorrect: the calibrated follower
reported `shoulder_lift=-105.23` degrees and `wrist_flex=73.98` degrees in a
real folded pose, while the MJCF shoulder range ends near `-99.7` degrees.
Current logic accepts any finite calibrated starting observation and applies
model-limit checks only to generated staging and IK targets.

An early physical staging attempt used a time-based trajectory. It already sent
all joints together, but the loaded elbow could not follow the scheduled
trajectory. LeRobot repeatedly clipped its target to one degree from the
measured elbow position; when the schedule ended, the elbow was still around
95.1 degrees instead of the 70-degree ready target. The resulting
`measured_ik_ready_pose` error meant staging had not converged, not that the
joints were being moved sequentially.

A second physical attempt built each command only 0.8 degrees ahead of the
newest measurement. After 180 seconds, `elbow_flex` had changed by only about
0.09 degrees (`95.08` to `94.99`) and `wrist_flex` had not changed from
`3.91` degrees. This confirmed that the small tracking error did not produce
enough position-control effort; it was not a sequential-joint scheduling
problem.

The current controller advances a slow reference trajectory instead. All
joints receive simultaneous updates, while a lagging joint can accumulate up
to 5 degrees of bounded tracking lead. The ready elbow target was also changed
from 70 to 85 degrees; offline IK validation still passed for every 15 mm
waypoint, while physical staging travel from the observed rest pose fell from
about 25 to about 10 degrees. All joints must finish within 0.75 degrees. A
joint that fails to make measurable progress for 8 seconds now produces a
stall report and the normal disconnect path disables torque.

A later physical run confirmed that this reference made substantial progress:
`elbow_flex` moved from `94.99` to `88.0` degrees and `wrist_flex` moved from
`4.09` to `1.36` degrees. Both then held short of the requested `85.0` and
`0.0` degree targets, and the 8-second detector stopped the run on
`wrist_flex`. Raising the reference speed reached the same region faster but
did not correct this steady-state position error. Loosening the
arrival tolerance is not sufficient for the original 15 mm demo: offline IK
from the observed 88-degree elbow pose placed at least one waypoint outside the
configured soft joint margin. Resolve the servo tracking/holding error or
choose and revalidate a smaller Cartesian test before full execution.

Teleoperation can appear successful under the same follower gain because it
has a different success condition. The installed teleoperation loop continually
copies absolute leader targets to the follower, normally at up to 60 Hz, and
the follower's `max_relative_target` default is `None`. The operator can keep
moving or overshoot the leader based on what the follower visibly does.
Teleoperation does not stop when the follower differs from the leader by
0.75 degrees and does not validate the resulting pose against the MuJoCo soft
limits. This autonomous demo instead runs at 20 Hz, bounds target lead, and
refuses to start Cartesian IK until every staging joint meets its explicit
arrival tolerance. Both paths call the same SO-101 follower configuration,
which sets the Feetech position P coefficient to 16.

The July 26 read-only, torque-off register check found a healthy 12.2 V supply,
25--28 degree C servo temperatures, zero status flags, full 1000 arm torque
limits, and `P_Coefficient=16` on every joint. A physical test at the Feetech
default `P=32` improved the final elbow error from about 3.0 to 1.11 degrees and
the wrist error from 1.36 to 0.70 degrees, but still missed the 0.75-degree
elbow tolerance. Its cleanup also encountered an intermittent status-packet
failure while restoring the gain. A subsequent torque-off read found a partial
restore, and all five arm joints were then successfully restored and verified
at `P=16`. The gain override was removed from this demo.

The current fix keeps LeRobot's normal servo settings and adds bounded software
integral settling compensation. Once a joint's slow reference reaches its
nominal target, persistent measured error gradually shifts the commanded goal
slightly past that target, like the visual overshoot an operator applies during
teleoperation. The offset is limited to 2.5 degrees, which remains within the
5-degree model margin already required for every target. Success is still
decided from the measured joint position, not the compensated command.
Settling offsets print beside the measured joints. Test staging before
permitting Cartesian waypoints:

```bash
.venv/bin/mjpython scripts/drive_so101_waypoints_with_mujoco.py \
  --execute \
  --stage-only \
  --port=/dev/cu.usbmodem5B610368921 \
  --robot-id=waveshare_follower \
  --calibration-dir=calibration/so_follower
```

Stop immediately with Ctrl-C if the arm oscillates instead of settling. The
normal cleanup path disables torque.

The first physical `--stage-only` run with this compensation succeeded on July
26. Starting from an elbow position of `95.08` degrees, the controller applied
a bounded elbow settling offset of about `-2.05` degrees and reported:

```text
Stage-only target reached:
shoulder_pan   -0.09 deg
shoulder_lift -59.87 deg
elbow_flex     85.58 deg
wrist_flex     -0.04 deg
wrist_roll     -0.13 deg
```

Every arm joint was within the 0.75-degree arrival tolerance. That historical
run then disconnected at the ready pose; the current script instead returns to
the measured starting/folded pose before disconnecting. Tracebacks visible
earlier in the same terminal buffer belong to the superseded gain tests, not
this successful integral-settling run.

### Larger 40 mm workspace demo

`scripts/drive_so101_large_workspace_with_mujoco.py` reuses the verified
measured-feedback, integral-settling, MuJoCo mirroring, calibration, and
disconnect logic with a larger profile. It stages at:

```text
[shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll]
[0, -50, 65, 0, 0] degrees
```

It then moves 40 mm in positive and negative world X, Y, and Z, returning to
the center between every excursion. The return steps keep the largest
model-solved consecutive joint segment below 40 degrees instead of commanding
an 80 mm direct Cartesian jump between opposite extremes. This is 2.67 times
the displacement of the original 15 mm example. It remains position-only IK,
and a model check is not collision certification for the physical workspace.

Run the offline check first:

```bash
.venv/bin/python scripts/drive_so101_large_workspace_with_mujoco.py --check
```

Preview without hardware:

```bash
.venv/bin/mjpython scripts/drive_so101_large_workspace_with_mujoco.py
```

Test only the more open staging pose:

```bash
.venv/bin/mjpython scripts/drive_so101_large_workspace_with_mujoco.py \
  --execute \
  --stage-only \
  --port=/dev/cu.usbmodem5B610368921 \
  --robot-id=waveshare_follower \
  --calibration-dir=calibration/so_follower
```

Only after the preview and staging test both succeed, clear a larger physical
workspace and run the full profile:

```bash
.venv/bin/mjpython scripts/drive_so101_large_workspace_with_mujoco.py \
  --execute \
  --port=/dev/cu.usbmodem5B610368921 \
  --robot-id=waveshare_follower \
  --calibration-dir=calibration/so_follower
```

### Three coordinated multi-joint poses

`scripts/drive_so101_three_coordinated_poses_with_mujoco.py` uses the same open
ready pose and controller but combines X, Y, and Z offsets in each target. This
prevents the position-only IK solution from satisfying a pose mostly with one
joint. Its offline contract requires at least four arm joints to change by 2
degrees or more for every target:

| Pose | Cartesian offset, mm | Approximate joint changes from ready, deg |
| --- | --- | --- |
| Forward-left-up | `[+35, +30, +25]` | pan `-6.1`, lift `+19.2`, elbow `-14.9`, wrist flex `-10.9` |
| Back-right-up | `[-30, -30, +20]` | pan `+7.9`, lift `-28.2`, elbow `+10.6`, wrist flex `+9.4` |
| Forward-right-down | `[+25, -35, -30]` | pan `+7.4`, lift `+25.0`, elbow `-10.1`, wrist flex `-8.2` |

Wrist roll changes by less than 2 degrees because these are position-only
targets; controlling roll requires an orientation target or explicit
joint-space poses.

Validate and preview:

```bash
.venv/bin/python \
  scripts/drive_so101_three_coordinated_poses_with_mujoco.py --check

.venv/bin/mjpython \
  scripts/drive_so101_three_coordinated_poses_with_mujoco.py
```

Test physical staging:

```bash
.venv/bin/mjpython \
  scripts/drive_so101_three_coordinated_poses_with_mujoco.py \
  --execute \
  --stage-only \
  --port=/dev/cu.usbmodem5B610368921 \
  --robot-id=waveshare_follower \
  --calibration-dir=calibration/so_follower
```

After staging succeeds, remove `--stage-only` for the full three-pose run.
Both modes return to the measured starting/folded pose before torque is
disabled when motion completes successfully.

The July 26 offline check found that the expected file was not currently
present:

```text
/Users/vincentpu/.cache/huggingface/lerobot/calibration/robots/so_follower/waveshare_follower.json
```

Further inspection found that the entire
`/Users/vincentpu/.cache/huggingface` directory was absent, rather than only
this JSON being stored under a different SO-101 directory name. Shell history
still records the earlier `lerobot-calibrate` command using
`--robot.id=waveshare_follower`, followed by teleoperation with the same ID.
This supports that calibration was previously performed and that the cache was
removed later. No matching file was found in the user cache, Application
Support, Trash, or Spotlight index, and no command deleting the Hugging Face
cache was found in the available shell history. The exact deletion mechanism
is therefore unverified.

### Calibration recovery

Recovered and verified on July 26, 2026. A direct read-only connection to the
documented follower port read the persistent `Homing_Offset`,
`Min_Position_Limit`, and `Max_Position_Limit` registers from servo IDs 1–6.
The recovery did not write motor registers, change torque state, or command
motion.

Recovered values:

| Motor | ID | Homing offset | Range min | Range max |
| --- | ---: | ---: | ---: | ---: |
| `shoulder_pan` | 1 | 462 | 751 | 3481 |
| `shoulder_lift` | 2 | -240 | 895 | 3325 |
| `elbow_flex` | 3 | 1548 | 905 | 3116 |
| `wrist_flex` | 4 | -1163 | 861 | 3220 |
| `wrist_roll` | 5 | -1072 | 0 | 4095 |
| `gripper` | 6 | -1945 | 1355 | 2813 |

The reconstructed calibration is backed up in this repository:

```text
calibration/so_follower/waveshare_follower.json
```

It was also restored to LeRobot's default location:

```text
/Users/vincentpu/.cache/huggingface/lerobot/calibration/robots/so_follower/waveshare_follower.json
```

Both files had SHA-256:

```text
c816f1bbaa8122bb40475699f5a74724fbe8cce65634f02d14b5e8e0e4265814
```

Offline verification confirmed that LeRobot loads all six records from the
default cache and that the Cartesian IK/MuJoCo check now reports
`Calibration present: True`. This validates file format and discovery, but no
physical motion test was run.

If the user cache is cleared again, use the repository backup explicitly:

```bash
.venv/bin/mjpython scripts/drive_so101_waypoints_with_mujoco.py \
  --execute \
  --port=/dev/cu.usbmodem5B610368921 \
  --robot-id=waveshare_follower \
  --calibration-dir=calibration/so_follower
```

## Safety Boundary

Passing the offline FK/IK test does not mean a physical command is safe. Before
using IK output on the real follower arm:

- verify the follower port;
- verify calibration ID and joint convention;
- clear the workspace;
- keep access to power;
- apply conservative motion limits;
- do not command autonomous motion unless that is the explicit task.

The local FK/IK script is a model and numerical-solver check, not a collision,
reachability, cable, torque, or hardware-safety check.

## Reusable Cartesian motion package

Implemented and verified offline on July 27, 2026. The installable package at
`so101_motion/` exposes:

- `SO101MotionPlanner.plan_to()` for one absolute XYZ target;
- `SO101MotionPlanner.plan_path()` for an ordered target series;
- `MotionLimits` for plan-wide limits and partial `MotionLimitOverrides` for
  individual waypoints;
- immutable JSON-serializable `MotionPlan` output;
- `LeRobotArmDriver` and `MuJoCoArmDriver` for the same plan.

It delegates FK/IK to official `lerobot.model.RobotKinematics`; the local
trajectory layer only iterates the official IK update to tolerance, validates
the result, and creates synchronized quintic minimum-jerk joint samples.

Install and run the verified headless simulation:

```bash
.venv/bin/python -m pip install --no-build-isolation --no-deps -e so101_motion
.venv/bin/python so101_motion/examples/plan_and_simulate.py
```

To watch the trajectory on macOS:

```bash
.venv/bin/mjpython so101_motion/examples/plan_and_simulate.py --viewer
```

Viewer mode runs in real time and holds the final pose until the window is
closed. Use `--hold-seconds 5` to close automatically after five seconds.

The simulation-only example makes five 50 mm diagonal XYZ excursions and
returns through center after each one. Every leg changes all three axes. The
ten requested Cartesian legs total exactly 500 mm and span 80 mm X, 64 mm Y,
and 80 mm Z.

Observed result: 682 commanded samples over 22.700 seconds, maximum Cartesian
IK residual 0.320 mm, and final simulated joint tracking within
0.75 degree/unit. The sampled FK path is 502 mm rather than exactly 500 mm
because the package uses smooth joint-space interpolation between Cartesian
waypoints, so the EE arcs slightly between them.

A separate simulation-only example sweeps five coarse latitude circles over a
30 mm-radius sphere:

```bash
.venv/bin/mjpython \
  so101_motion/examples/sweep_sphere_circles_mujoco.py --viewer
```

The verified default connects five 16-segment circles from pole to pole as one
87-target plan. It uses a continuous-velocity cubic joint spline so the
simulated arm passes through the intermediate circle points instead of
stopping at each one. Headless MuJoCo completed 1,755 samples over
58.467 seconds, with a 0.467 mm maximum IK residual, 1.112 mm maximum radial
deviation, and zero interior rest samples.

For the largest and fastest fully verified simulation profile:

```bash
.venv/bin/mjpython \
  so101_motion/examples/sweep_largest_fast_sphere_mujoco.py --viewer
```

This selects a 45 mm radius, a 15 mm outward center offset, and a 100 mm/s
Cartesian chord-speed target. Headless dynamic MuJoCo completed 1,003 samples
over 33.400 seconds with a 0.493 mm maximum IK residual and 1.442 mm maximum
radial deviation. The simulation-only launcher never opens a serial port.
The bounds are not physical-arm or wrist-camera safety certification.

For the largest verified circle confined to a positive-Z horizontal plane:

```bash
.venv/bin/mjpython \
  so101_motion/examples/sweep_largest_fast_horizontal_circle_mujoco.py \
  --viewer
```

This simulation-only profile uses a 160 mm radius and center
`(316.5, 0.0, 62.0)` mm. It evaluates several official LeRobot IK results per
point, selects the minimum-total-joint-motion closed cycle, and applies the
bounded 100 mm/s pass-through timing. Dynamic MuJoCo completed 844 samples
over 28.100 seconds. The maximum IK, radial, and plane deviations were
0.493 mm, 0.987 mm, and 3.647 mm respectively. A 160.5 mm-radius candidate
failed at the inner point under the five-degree joint margin.

The full offline suite is:

```bash
.venv/bin/python -m unittest discover -s so101_motion/tests -v
```

The package rejects Cartesian planning from the observed folded pose near
`[0, -105, 96, 74, 0]` degrees because it lies outside the URDF range and small
Cartesian offsets can cause several degrees of unmodeled shoulder/wrist
motion. The mounted camera geometry and cable are absent from both official
models, so a MuJoCo pass is not a physical camera-clearance certificate.

The July 28 empirical boundary refines the hardware adapter without adding a
global orientation restriction. It composes official FK transforms as:

```text
T_shoulder_ee =
    inverse(T_world_shoulder) @ T_world_ee
```

`shoulder_link` rotates with `shoulder_pan`, so base rotation alone leaves the
relative contact coordinates unchanged. Within 30 mm of the captured
camera/base-joint contact location, the gripper-frame `+Z` axis may not point
farther downward than the captured 38.593° elevation while wrist roll lies on
the measured shorter dangerous arc from `+35.033°` to `+151.604°`. Those two
manually positioned mechanical danger edges are separated by `116.571°`, less
than 180°. The original `+91.121°` contact angle lies inside this arc. See:

```text
calibration/wrist_camera/waveshare_follower_base_contact.json
so101_motion/examples/check_wrist_camera_boundary.py
```

## Known Warning

Placo may print apparent mesh self-collision warnings while loading the URDF
neutral pose. In the verified local run, those warnings did not prevent FK/IK
from passing. Treat them as a reason not to use this script as a collision
safety validator.
