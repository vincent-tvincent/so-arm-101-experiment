# SO101 Motion

For the current Mac-leader/Linux-follower deployment, see
[`doc/split-host-remote-control.md`](../doc/split-host-remote-control.md). The
remote transport carries authenticated latest leader state only. Linux retains
exclusive ownership of IK, safety, torque, cameras, recording, and dispatch.

`so101_motion` is an installable, backend-neutral motion-planning package for
the Waveshare SO-101. It accepts one XYZ target or an ordered series of XYZ
targets, returns a complete timestamped `MotionPlan`, and lets the same plan be
executed by either the official LeRobot follower API or MuJoCo.

The package does **not** implement another FK or IK solver.

| Capability | Implementation |
| --- | --- |
| Forward and inverse kinematics | Official `lerobot.model.RobotKinematics` |
| Rotation conversion | Official `lerobot.utils.rotation.Rotation` |
| Hardware connection/calibration/actions | Official `SOFollower` / version alias `SO101Follower` |
| Per-command target clipping | Official LeRobot `max_relative_target` |
| Hardware loop timing | Official LeRobot `precise_sleep` |
| Convergence checking and target validation | This package |
| Speed/acceleration-constrained trajectory | This package |
| Serializable `MotionPlan` | This package |
| SO-101 MuJoCo plan executor | This package |

LeRobot's `ActionInterpolator` only inserts linear policy-action samples. It
does not time-parameterize Cartesian waypoints or enforce speed and
acceleration, so it is not duplicated here.

## Install locally

From the parent `so-arm` workspace:

```bash
.venv/bin/python -m pip install --no-build-isolation --no-deps -e so101_motion
```

The package is tested against the locally installed LeRobot `0.6.0`, NumPy
`2.2.6`, and MuJoCo `3.10.0`.

### Interactive keyboard UI

Install the optional server dependencies:

```bash
.venv/bin/python -m pip install --no-build-isolation \
  -e "so101_motion[simulation,interactive-ui]"
```

On macOS, launch through `mjpython` so the browser's MuJoCo viewport can obtain
a graphics context:

```bash
.venv/bin/mjpython -m so101_motion.interactive.server
```

Open `http://127.0.0.1:8765/`. The server binds only to the loopback interface,
the WebSocket accepts only the matching loopback browser origin, and static
assets are served with `Cache-Control: no-store` so an old client is not reused
after a restart. There is no URL token or session-cookie bootstrap. One click
connects the selected camera pair; camera opening has no secondary
confirmation. Physical arming and named-preset buttons are explicit clicks.
Wrist-view transitions are direct one-shot keys in the armed visible control
session. Only autonomous physical trajectory
replay retains typed confirmation.
Click the torque toggle, keep the browser visible, and use Vim-style H/J/K/L
for world XY, D/F for world +Z/−Z, U/I for tool elevation,
S/G for wrist roll, and `[`/`]` for gradual jaw close/open. Keys 1/2/3/4/5 select
the jog profile; level 3 is the default. Holding Left Shift temporarily uses
level 5 (`80 mm/s`, `45 deg/s`, `80 jaw units/s`) and releasing it restores the
selected 1/2/3/4/5 profile. Tab toggles position-only IK. Focus loss, a hidden tab, heartbeat
loss, or closing the control client clears held keys and cancels an active
transition without disabling torque. Enter or the explicit torque toggle is
the deliberate enable/disable action.

Fine XYZ requests that do not yet produce a usable LeRobot IK step retain a
bounded Cartesian residual (maximum 2 mm) and retry it on the next XYZ key
tick. A successful dispatch, controller reinitialization, or orientation-mode
change clears the residual. Rate-limited elevation reversal allows a finite
deceleration interval, then continues in the requested direction without
stalling on a floating-point progress remainder. The gripper convention is
`100=open`, `0=closed`; `[` closes and `]` opens.

This command cannot connect to the follower and contains no hardware port or
robot configuration. X/Backspace mark/remove critical points, B generates
the finite candidate bundle, Up/Down select candidates, and V replays the
selected candidate in MuJoCo. Straight-down and camera-plane controls are no
longer operator features. The Home preset's `wrist_roll` is the fixed
camera-view reference: `R` moves to reference −90°, `E` moves to reference
+90°, and `T` restores the Home reference. These are absolute, one-shot,
non-locking targets; repeated presses never accumulate. S/G move wrist roll
continuously in the positive/negative directions; Space requests Partial Home,
N requests full Home, and M remains the separate Fold shortcut.

Only one browser tab owns the control lease. Additional tabs are visibly marked
`Observer only` and expose a **Take control** button. Taking control stops queued
motion and transfers the lease while preserving the current torque state; it
does not let a browser reload collapse the arm under gravity.

Verified August 5, 2026: 138 tests pass. The completed loopback UI,
uncached JPEG routes, origin-checked WebSocket input, single-control/observer split, workflow
state, camera-fault isolation, role-local replacement, and six named actuator
telemetry cards passed offline and browser smoke tests. Browser layout was
checked against the already-running disarmed physical feed; no torque or arm
motion was requested.

The Controller card keeps torque enable/disable, Home/Fold, six named actuator health cards, and
the latest decision; semantic mode and pose summaries are shown once in the
keyboard grid. Values there include `mm`, degrees, or gripper actuator `units`
where applicable. Group motor observations use LeRobot's public
`sync_read(..., num_retry=...)` option with the configured minimum retry count,
and rejected control requests remain visible without dropping the WebSocket.

The center Pose alignment card shows a simplified LeRobot-FK skeleton for the
measured follower (mint) and leader (amber), including normalized jaw opening.
Only the six actuated joints receive sphere markers; link/tool helper frames
are used for geometry but are not presented as joints.
Leader mode overlays both arms and highlights the joint that most needs manual
pickup correction. Every joint displays a leader-to-follower arrow, while
keyboard mode attaches the drawings because the leader is
not the active command source. Drag to rotate the virtual view, scroll to zoom,
and double-click or use Reset view to restore it. View changes do not move the
robot or alter either camera. Physical leader pickup defaults to ±15° for arm
joints and ±20 jaw units. Arm pickup is independent from jaw pickup, so the
five arm joints can follow while a mismatched jaw remains frozen. The
alignment card can also preflight and minimum-jerk the follower to one sampled
leader pose with a single button click. Both pickup tolerances remain
configurable from the physical-server CLI.

August 6 UI regression fix: removing an orientation-lock card must also remove
its JavaScript render call. A stale `setToggleCard("toggle-down", ...)` call
previously threw before camera setup rendering, which hid both source selectors
despite a valid `physical_setup` snapshot. The stale call is removed and the
loopback UI test now rejects its return.

The physical entry point is deliberately separate. Re-detect the serial port
and camera identities first. The official follower's connection sequence may
briefly restore torque before this runtime immediately requests torque-off, so
clear the workspace before launching:

```bash
.venv/bin/python -m so101_motion.interactive.physical_server \
  --serial-port=/dev/cu.usbmodem5B610368921 \
  --robot-id=waveshare_follower \
  --calibration-dir=calibration/so_follower \
  --leader-port=/dev/cu.usbmodem5B3D0428551 \
  --leader-id=waveshare_leader \
  --leader-calibration-dir=calibration/so_leader
```

The process prints the plain loopback URL without opening the follower or any
camera. Startup asks AVFoundation only for device metadata, excludes screen and
Desk View entries, and exposes the resulting count as neutral `OpenCV source
N` slots. It does not call LeRobot's probing `find_cameras()` or capture setup
previews. This deliberately does not pair FFmpeg AVFoundation names with
OpenCV indices: the two index orders were observed to disagree on this Mac.
Use `--camera-count=N` only when the metadata-derived slot count is wrong.

The leader arguments are optional. When supplied, the runtime connects the
official LeRobot `SOLeader` and exposes **P** to switch between Cartesian
keyboard control and leader teleoperation. Switching never resets or moves the
follower: returning to leader control waits for manual pose pickup first.
Leader input is sampled independently at a 260 Hz requested rate (with a
measured-rate warning below 240 Hz). A dedicated physical motion thread samples
both keyboard intents and leader input, then sends either source through the
same serialized follower dispatcher. It does not share the browser snapshot or
JPEG worker pool. Follower read/write runs at 60 Hz, while camera sampling and
browser publication run independently at 30 Hz. Use
`--leader-poll-rate`, `--robot-control-fps`, and `--camera-fps` to override
these best-effort targets. `--control-rate` remains an alias for
`--robot-control-fps`. A 1000 Hz target is accepted even when the hardware can
only sustain a lower achieved rate; the terminal reports measured rates.
During leader control, **O** independently freezes or resumes gripper following;
resume also waits for jaw pickup. A stall/overload replaces the unreachable
goal with the measured hold pose and retains torque, while reliable-control
faults such as an offline servo, servo error, or thermal/voltage fault still
disable torque.

The setup page independently selects a source and resolution for each of the
global and wrist panels. Both default to the verified common `640x480` mode so
an initially reversed role guess can still produce two identification frames;
available choices are native/default, `320x240`, `640x360`, `640x480`,
`1280x720`, `1920x1080`, and `2592x1944`. Unsupported requests fail
visibly during connection instead of silently changing the selected value.
Optional `--global-camera`, `--wrist-camera`, `--global-resolution`, and
`--wrist-resolution` values set the initial UI choices.

Changing a selector does not touch hardware. Before initial connection, either
camera card's **Connect both cameras** button opens the selected pair through
LeRobot and connects the follower; there is no second confirmation dialog. The
live panels are then the authoritative way to identify the sources. After
connection, each card has an **Apply global only** or **Apply wrist only**
button. A role-local Apply holds the commanded pose and purges queued motion
without changing torque, then transactionally replaces only that LeRobot camera
through the existing serialized hardware worker. A failed replacement retains
the previous camera when possible. It does not reconnect the follower or the peer camera. Global and
wrist must remain different sources. Each equal-width panel names its exact
source and resolution and preserves the complete frame without crop.
After the physical runtime is connected, stale or repeated `connect_hardware`
messages are rejected; they cannot close both cameras or rebuild the follower.

Normal physical startup no longer creates a MuJoCo session. Simulation replay
is optional and can be enabled explicitly with
`--scene=SO-ARM100/Simulation/SO101/scene.xml`. Keeping it out of the default
camera/follower connection path prevents an optional graphics/simulation load
from leaving the physical setup page indefinitely in `CONNECTING`. While the
runtime is being constructed, both the terminal and page now show its current
stage (model load, device open, initial observation, or optional MuJoCo load).

The physical snapshot converts its immutable observation mapping to an ordinary
JSON dictionary before WebSocket publication. Without that conversion, the
runtime reached `Physical runtime ready` but the first live snapshot failed
serialization, silently revoked the browser lease, and left the visible page
on its final `PHYSICAL_SETUP` / `Input stale` snapshot. Snapshot encoding is
now validated once before fanout; an encoding bug is logged without treating
the browser as disconnected.

Both roles request their selected UI resolution at the `--camera-fps` target
(default 30 FPS and `640x480`). Dataset sampling remains independently
controlled by `--dataset-fps=15`. If UVC/AVFoundation negotiates a different
capture rate, the local LeRobot camera wrapper keeps that achieved rate and
logs `camera_fps_negotiated` instead of rejecting the whole camera connection.

The SOFollower combined observation method raises if any camera read fails.
This runtime therefore composes LeRobot's public motor-bus and per-camera read
APIs inside the same serialized I/O owner. A stopped OpenCV read thread now
marks only that feed unavailable and reports its error in the matching camera
card; valid motor observations and arm control continue. Reapply that role's
source/resolution to recover the feed.

A single delayed motor-bus observation or write no longer becomes an immediate
`SOFTWARE_ABORT`. The runtime purges the expired motion epoch, cancels the
active transition, keeps torque enabled, and retries observation on the next
cycle. The Controller decision reports `IO_TIMEOUT` while this is happening;
an explicit servo status fault remains a hard fault.

The keyboard heartbeat uses visible-tab state and actual key activity instead
of the browser document-focus flag. The in-app browser was observed reporting
itself unfocused while still accepting Home/Fold clicks, which caused the
backend to show `INPUT_INACTIVE` and erase every held motion-key state.
The keyboard panel now takes focus when the control lease arrives or when it is
clicked, key handlers run in capture phase, and each key edge sends an immediate
active heartbeat. Continuous motion does not require Left Shift; hiding the tab
still clears all held keys.

Left Shift is a momentary speed boost, not an authorization key. While held,
the effective jog profile is `maximum`; releasing it restores the persistent
profile selected by 1/2/3/4/5. Changing the selected level while boosted updates the profile that
will be restored after Shift release.

After connection, click the **Torque disabled** toggle once. This never moves the arm. Click
**Move to home** to enter the centered IK-ready pose before Cartesian jogging,
or **Partial home (keep wrist/jaw)** to home only base rotation, shoulder lift,
elbow, and wrist pitch while retaining the measured wrist-roll and jaw values,
or **Move to fold** to enter the fixed operator-captured storage pose
`[-0.7033, -104.7912, 95.2527, 74.8571, -0.9231]°` for
pan/lift/elbow/wrist-flex/wrist-roll while preserving the live jaw opening.
The capture verified every servo torque register was zero before and after and
made no motor writes. Reviewed `--home-preset` and
`--fold-preset` artifacts
override these session defaults. Both motions are preflighted against the
wrist-camera boundary and use the maximum live joint profile (`30°/s`,
`120°/s²`). The UI streams the selected sources simultaneously as
semantic `global` and `wrist` observations and never substitutes one role for
the other. Physical wrist-view transitions use direct one-click authorization
without a typed passphrase. Home/Fold use their explicit button click as
confirmation. Straight-down and camera-plane alignment/locking have been
removed from the interactive operator controls.

The physical and simulation runtimes read the wrist-roll reference from the
loaded Home preset, never from the arbitrary measured startup pose. The
`R` / `E` / `T` view shortcuts always target Home minus 90°, Home plus 90°,
or Home itself;
they never add an offset to the current angle. Their faster 90°/s, 300°/s²
minimum-jerk joint-space
plans hold the other four arm joints and jaw constant, enforce the URDF
wrist-roll limit, and preflight the wrist-camera segment boundary. Physical
view shortcuts require an armed, visible control session and one key press,
without Shift or a typed passphrase. No view shortcut enables an
orientation lock.

During pure Cartesian translation and U/I elevation jogging, the controller keeps the measured
`wrist_roll` servo angle fixed as an explicit projected IK constraint. The
remaining joints are still solved by LeRobot's official numerical solver; the
local wrapper only restores the locked joint before each convergence check.
Straight-down and camera-plane alignment/locking have been removed from the
operator UI, keyboard router, and session transition coordinators.

The fixed-rate input router preserves a quick movement tap for exactly one
control tick. This prevents a tap whose browser key-down and key-up both arrive
between robot ticks from being ignored, without extending motion after key
release. Named transitions stream every
precomputed sample and then hold the endpoint until measured arrival; a `4 deg`
settling band accommodates the measured loaded-servo error at Home.

Direction changes also advance the joint limiter toward zero velocity on every
tick that emits no arm setpoint. This prevents a previous positive chord from
remaining latched forever and rejecting every later negative chord. One
control tick may intentionally hold position while braking; keeping the key
held then continues in the requested direction. The semantic IK orientation
objective uses a `0.02` soft weight, while the independent `2 deg` semantic
tolerance remains the hard orientation requirement. This combination was
verified for all six XYZ directions at the measured camera-mounted pose
`[-0.4, -49.9, 68.7, 1.7, -111.0] deg`.

Runtime logs now identify control-client connection/lease changes, transition
start and endpoint residuals, jogs suppressed by an active transition, and
throttled IK/rate/safety rejection diagnostics including held keys, requested
Cartesian velocity, accepted/desired XYZ, measured joints, and limiter
velocity. The dashboard's latest-decision block has a fixed `52 px` height and
scrolls internally, so repeated messages do not resize the page.

Without a `--telemetry-profile`, a healthy actuator card simply says
`CONNECTED`. Temperature, voltage, and current remain visible, while the
official STS3215 `Status` register provides immediately actionable voltage,
sensor, temperature, current, angle, and overload protection alarms. Voltage
is displayed in volts and the servo's address-69 current feedback is converted
from 6.5 mA units to milliamps. A custom profile remains optional for inferred
load/current warnings and stall detection.

With a validated profile, a sustained critical tracking stall is reported as
`STALLED`, while the servo's documented current/overload protection bit is
reported as `OVERLOADED` with or without a profile. Either state keeps that named actuator card on a dark-red,
high-contrast alarm background until the classifier's configured clear dwell
has elapsed. The controller also treats both states as hard faults. This is
telemetry-driven; only a documented hardware protection flag or a
profile-backed inferred condition receives an alarm color.

The physical launcher leaves LeRobot's official `max_relative_target` default
at `None`. The removed local `2.0` override was too small to move the loaded
elbow reliably even though official teleoperation worked. Pass
`--max-relative-target=VALUE` only if an additional supervised per-command
clamp is desired; trajectory rate limits and the independent safety gates
remain active.

Physical startup applies a minimum of three additional retries through
LeRobot's existing `num_retry` parameter for single-motor configuration reads
and writes. Override this with `--motor-io-retries`, but treat repeated
`There is no status packet` errors from one motor as a power, connector, or
three-wire daisy-chain fault rather than increasing retries indefinitely. A
failed partial connection now attempts torque-off with five retries, closes the
serial port, and releases every camera before returning the original error.

LeRobot 0.6 compatibility note: `Cv2Backends` is imported from
`lerobot.cameras`, while `OpenCVCameraConfig` is imported from
`lerobot.cameras.opencv`. Importing both from the OpenCV subpackage fails before
the physical server can open either camera.

Verified August 4, 2026 on the physical follower: startup completed with the
30 FPS request, torque remained off, the authenticated `global` endpoint
returned a distinct 1280x720 JPEG, and `wrist` returned a distinct 640x480
JPEG. A post-shutdown read-only bus check found `Torque_Enable=0` for all six
joints before and after the position read, with zero goal, configuration, or
torque writes. AVFoundation did not accept the requested `MJPG` FOURCC for
either camera, but LeRobot intentionally continued with the default format and
both streams operated.

To record a local LeRobot-compatible episode while controlling:

```bash
# Add these flags to the physical command above:
--dataset-repo-id=local/so101_keyboard_task \
--dataset-root=recordings/so101_keyboard_task \
--dataset-fps=15 \
--task='Pick up the object and place it in the target'
```

Right Arrow saves through official `LeRobotDataset.save_episode()` and starts
the next episode; Left Arrow clears and restarts the current buffer. Standard
image/state/action/task data stays LeRobot-compatible. Requested Cartesian
state, effective post-clip target, measured state, write/observation/camera
sequences, critical points, health, and artifact hashes are stored in the
episode sidecar. LeRobot 0.6 does not expose an atomic public source timestamp
or sequence for its latest camera frame, so those fields are marked `UNKNOWN`
instead of invented.

## Coordinate and unit contract

- `position_m`: absolute XYZ in meters in the URDF world/base frame.
- `orientation_rotvec_rad`: optional rotation vector in radians.
- arm joint positions: degrees, ordered/named as
  `shoulder_pan`, `shoulder_lift`, `elbow_flex`, `wrist_flex`,
  `wrist_roll`.
- gripper: separate calibrated `0..100` units.
- `control_rate_hz`: trajectory sample rate.
- speed/acceleration: degrees/s and degrees/s² for arm joints.

XYZ alone does not select a unique five-joint IK solution. The current or
intended starting joint pose is therefore required and is used as the
sequential IK seed.

## Plan one XYZ point

```python
from pathlib import Path

from so101_motion import (
    IKOptions,
    MotionLimits,
    SO101MotionPlanner,
)

planner = SO101MotionPlanner(
    Path("SO-ARM100/Simulation/SO101/so101_new_calib.urdf")
)

start_joints = (0.0, -50.0, 65.0, 0.0, 0.0)
start_gripper = 3.36
start_pose = planner.forward((*start_joints, start_gripper))
start_xyz = start_pose[:3, 3]

plan = planner.plan_to(
    position_m=(
        start_xyz[0] + 0.005,
        start_xyz[1],
        start_xyz[2],
    ),
    start_joint_positions_deg=start_joints,
    start_gripper_position=start_gripper,
    limits=MotionLimits(
        control_rate_hz=30,
        max_joint_speed_deg_s=10.0,
        max_joint_acceleration_deg_s2=20.0,
    ),
    ik_options=IKOptions(
        max_iterations=40,
        position_tolerance_m=0.0005,
        orientation_weight=0.0,
        max_joint_travel_deg=15.0,
    ),
)

print("duration:", plan.duration_s)
print("IK error:", plan.final_position_error_m)
print("first LeRobot action:", plan.samples[0].to_lerobot_action())
```

No hardware moves while a plan is created.

## Plan a series of XYZ coordinates

Simple triples use the global options:

```python
plan = planner.plan_path(
    targets=[
        (start_xyz[0] + 0.005, start_xyz[1], start_xyz[2]),
        (
            start_xyz[0] + 0.005,
            start_xyz[1] + 0.004,
            start_xyz[2] + 0.003,
        ),
        tuple(start_xyz),
    ],
    start_joint_positions_deg=start_joints,
    start_gripper_position=start_gripper,
    limits=MotionLimits(
        control_rate_hz=30,
        max_joint_speed_deg_s=10.0,
        max_joint_acceleration_deg_s2=20.0,
    ),
)
```

Use `CartesianTarget` for per-waypoint orientation, gripper, hold time,
metadata, or motion-limit overrides:

```python
from so101_motion import CartesianTarget, MotionLimitOverrides

targets = [
    CartesianTarget(
        name="observe",
        position_m=(
            start_xyz[0] + 0.005,
            start_xyz[1],
            start_xyz[2],
        ),
        hold_s=0.5,
        limits=MotionLimitOverrides(
            max_joint_speed_deg_s=5.0,
        ),
    ),
    CartesianTarget(
        name="return",
        position_m=tuple(start_xyz),
        gripper_position=20.0,
    ),
]

plan = planner.plan_path(
    targets,
    start_joint_positions_deg=start_joints,
    start_gripper_position=start_gripper,
)
```

`MotionLimitOverrides` is partial: omitted fields and joints inherit the
plan-wide `MotionLimits`.

For an orientation target, give IK a positive orientation weight. This example
preserves the starting orientation during a small Z move:

```python
from lerobot.utils.rotation import Rotation

start_rotvec = tuple(
    Rotation.from_matrix(start_pose[:3, :3]).as_rotvec()
)
oriented_plan = planner.plan_to(
    (
        start_xyz[0],
        start_xyz[1],
        start_xyz[2] + 0.001,
    ),
    start_joint_positions_deg=start_joints,
    start_gripper_position=start_gripper,
    orientation_rotvec_rad=start_rotvec,
    ik_options=IKOptions(
        orientation_weight=0.01,
        orientation_tolerance_rad=0.02,
    ),
)
```

The planner raises if an orientation is supplied with zero weight rather than
silently letting LeRobot ignore the requested rotation. Set
`orientation_tolerance_rad` whenever orientation is a hard acceptance
criterion; otherwise the weight is only a soft IK preference.

Every segment uses a synchronized quintic minimum-jerk profile. Velocity and
acceleration are zero at every supplied waypoint. Segment duration is chosen
from the exact continuous-time maximum speed and acceleration factors, then
rounded upward to the control clock.

These are limits on the commanded joint reference. The current LeRobot
follower API does not expose measured velocity/acceleration feedback in this
loop, so the package cannot certify the physical motor's realized dynamics.

The path passes through each supplied XYZ endpoint, but joint interpolation is
not guaranteed to produce a straight Cartesian line between endpoints.

## MotionPlan data

`MotionPlan` is immutable and JSON serializable:

```python
payload = plan.to_json()
restored = type(plan).from_json(payload)

for sample in plan.samples:
    print(
        sample.time_from_start_s,
        sample.joint_positions_deg,
        sample.joint_velocities_deg_s,
        sample.joint_accelerations_deg_s2,
        sample.gripper_position,
    )

actions = plan.to_lerobot_actions()
```

Waypoint results include the requested Cartesian target, solved joints,
achieved XYZ, residual, IK iteration count, and trajectory arrival
sample/time.

## Execute the plan in MuJoCo

```python
from so101_motion import MuJoCoArmDriver

simulation = MuJoCoArmDriver(
    scene_path="SO-ARM100/Simulation/SO101/scene.xml"
)

report = simulation.execute(
    plan,
    realtime=False,
    viewer=False,
)

print(report.to_dict())
```

The driver initializes the simulation at the plan's first sample, then drives
the official MJCF position actuators through `data.ctrl` and advances physics
with `mujoco.mj_step`. It does not teleport between trajectory samples.

On macOS, run viewer mode with `mjpython`:

```bash
.venv/bin/mjpython so101_motion/examples/plan_and_simulate.py --viewer
```

Viewer mode plays the trajectory in real time and keeps the final pose visible
until you close the MuJoCo window. To close it automatically after five
seconds, add `--hold-seconds 5`. To execute the simulation as fast as possible
but still leave the final pose visible, add `--no-realtime`.

The example was also verified headlessly against the real SO-101 scene. It
uses five 50 mm diagonal excursions, returning through center after each one,
so every leg changes X, Y, and Z. The ten requested Cartesian legs total
exactly 500 mm and span 80 mm X, 64 mm Y, and 80 mm Z. It planned 682 samples
over 22.700 seconds with a maximum IK residual of 0.320 mm and passed the final
simulated-joint tracking check. The sampled FK path is 502 mm because
minimum-jerk interpolation is performed in joint space and the EE therefore
follows slightly curved paths between Cartesian waypoints.

### Sweep coarse circles over a sphere

This second simulation-only example draws closed latitude circles from one
pole of a sphere to the other:

```bash
.venv/bin/mjpython \
  so101_motion/examples/sweep_sphere_circles_mujoco.py --viewer
```

The verified default uses a 30 mm radius, five latitude rings, and 16
pass-through segments per circle. Consecutive rings alternate direction and
connect along one meridian in a single 87-target plan. The script first reuses
the package's LeRobot-based IK results, then samples a simulation-only cubic
Hermite joint spline. It preserves velocity through intermediate points
instead of using the package's stop-at-every-waypoint minimum-jerk timing.

The headless MuJoCo run completed all 1,755 samples over 58.467 seconds with a
maximum IK residual of 0.467 mm. The requested surface polyline is 0.792 m and
the sampled FK surface path is 0.801 m. Maximum sampled radial deviation is
1.112 mm. Maximum joint speed is 11.457 deg/s, maximum joint acceleration is
46.799 deg/s^2, and there are zero interior rest samples.

You can make another bounded simulation-only profile with `--radius-mm`,
`--center-x-offset-mm`, `--cartesian-speed-mm-s`,
`--max-joint-speed-deg-s`, `--max-joint-acceleration-deg-s2`, `--rings`, and
`--points-per-circle`; run `--help` for their accepted ranges. Nondefault
combinations still undergo IK, joint-limit, sampled-speed, and
sampled-acceleration validation at runtime.

Run the largest and fastest fully executed profile with:

```bash
.venv/bin/mjpython \
  so101_motion/examples/sweep_largest_fast_sphere_mujoco.py --viewer
```

This simulation-only launcher fixes the radius at 45 mm, shifts the sphere
center 15 mm outward from the initial gripper pose, targets 100 mm/s Cartesian
chord speed, and bounds sampled joints to 70 deg/s and 250 deg/s^2. Its
headless dynamic MuJoCo run completed all 1,003 samples over 33.400 seconds.
The 1.188 m requested surface polyline produced a 1.203 m sampled FK surface
path, with 1.442 mm maximum radial deviation, 0.493 mm maximum IK residual,
35.252 deg/s observed maximum joint speed, 232.296 deg/s^2 observed maximum
joint acceleration, and zero interior rest samples.

“Largest” and “fastest” refer only to this script's fully tested bounds.
A 50 mm trial crossed the generated-target elbow margin. These values are not
certified physical-arm speed or camera-clearance limits, and this launcher
cannot connect to hardware.

### Largest fast horizontal circle

A trajectory constrained to one plane is a circle rather than a 3D sphere.
This simulation-only example draws the largest horizontal circle found by the
bounded search, in a plane perpendicular to world Z and positively offset from
the world XY plane:

```bash
.venv/bin/mjpython \
  so101_motion/examples/sweep_largest_fast_horizontal_circle_mujoco.py \
  --viewer
```

The fixed verified profile has a 160 mm radius, center
`(316.5, 0.0, 62.0)` mm in the URDF world frame, 32 pass-through segments, a
100 mm/s Cartesian chord-speed target, and sampled joint bounds of 70 deg/s
and 250 deg/s^2. Because position-only IK is redundant, the script calls the
official LeRobot solver from several seeds at every point, then uses dynamic
programming to choose the closed IK branch with minimum total joint motion.
It does not implement another IK solver.

The headless dynamic MuJoCo run completed all 844 samples over 28.100 seconds.
The requested 1.004 m circle produced a 1.008 m sampled FK path with
0.493 mm maximum IK residual, 0.987 mm maximum radial deviation, 3.647 mm
maximum world-Z plane deviation, 36.070 deg/s observed maximum joint speed,
241.588 deg/s^2 observed maximum joint acceleration, and zero interior rest
samples. A 160.5 mm-radius trial had no valid inner-point IK candidate under
the five-degree joint-limit margin. “Largest” is therefore the result of this
specific model, plane, seed set, 0.5 mm radius search, and safety margin—not a
proof of the arm's global Cartesian workspace or a physical camera-clearance
certificate.

## Execute on the physical arm

The earlier examples are planning/simulation examples; their plans are not
automatically camera-safe for hardware. A physical flow must start from a
fresh measured pose after the arm has been manually placed in a visibly open,
in-model configuration:

```python
from so101_motion import (
    IKOptions,
    LeRobotArmDriver,
    MotionLimits,
    WristCameraSafetyBoundary,
)

camera_boundary = WristCameraSafetyBoundary.load(
    "calibration/wrist_camera/"
    "waveshare_follower_base_contact.json"
)

driver = LeRobotArmDriver.from_port(
    port="/dev/cu.usbmodem5B610368921",
    robot_id="waveshare_follower",
    calibration_dir="calibration/so_follower",
    max_relative_target_deg=1.0,
    camera_safety_boundary=camera_boundary,
    camera_kinematics=planner,
)

typed = input("Type ENABLE SO101 TORQUE after checking camera clearance: ")
if typed != "ENABLE SO101 TORQUE":
    raise RuntimeError("Cancelled before connecting")

driver.connect(
    confirmed=True,
    camera_clearance_confirmed=True,
)  # Physical: official LeRobot connect() enables torque.
try:
    measured = driver.read_joint_positions()
    measured_xyz = planner.forward(measured)[:3, 3]
    hardware_plan = planner.plan_to(
        (
            measured_xyz[0],
            measured_xyz[1],
            measured_xyz[2] + 0.001,
        ),
        start_joint_positions_deg=measured,
        limits=MotionLimits(
            control_rate_hz=20.0,
            max_joint_speed_deg_s=1.0,
            max_joint_acceleration_deg_s2=2.0,
        ),
        ik_options=IKOptions(max_joint_travel_deg=1.0),
    )
    report = driver.execute(
        hardware_plan,
        confirmed=True,
        camera_clearance_confirmed=True,
    )
finally:
    driver.disconnect()
```

The hardware adapter delegates connection, calibration loading,
`get_observation()`, `send_action()`, relative clipping, and disconnect to
LeRobot. It checks the measured start before the first command and disconnects
with torque disabled after completion or a fault. The normalized six-key
mapping returned by `read_joint_positions()` can be passed directly into
`planner.forward()`, `plan_to()`, or `plan_path()`; the gripper value is
inferred. Before each target write, the adapter uses a fresh observation to
reject a command already outside LeRobot's configured `max_relative_target`;
it also checks LeRobot's returned action after the write as a second defense.
LeRobot reads the servo position again inside `send_action()`, so this
preflight reduces avoidable clipping but cannot eliminate the small read/write
race. Keep planned command increments deliberately below the configured cap.
If a serial read/write cycle runs late, the driver shifts all remaining
deadlines instead of compressing later samples to catch up.

The smallest supplied hardware-adapter check is an explicitly supervised
torque/hold test:

```bash
# Static path/calibration preflight only: no serial connection.
.venv/bin/python so101_motion/examples/hardware_hold_test.py

# Enable torque, read the calibrated pose, and validate a hold plan.
.venv/bin/python so101_motion/examples/hardware_hold_test.py --execute
```

The second command requires a typed confirmation and may move: LeRobot's
official follower `connect()` configures the servos with torque temporarily
disabled and then re-enables torque before the current pose can be read. The
driver sends zero targets when the measured pose already satisfies the plan.
Do not run it from the folded pose unless the complete arm/camera/cable
envelope is physically clear.

## Official LeRobot calls versus this package

LeRobot's follower API accepts calibrated joint actions, not XYZ:

The following is an API comparison, not authorization to move the mounted
camera; the same physical clearance and measured-start checks still apply.

```python
# Official LeRobot: one already-computed, physically reviewed joint target.
# Its API has no built-in typed confirmation; the caller must gate this first.
robot.connect(calibrate=False)
sent_action = robot.send_action(reviewed_joint_action)

# Official LeRobot trajectory: the application must create and schedule every
# joint sample itself.
for action in precomputed_actions:
    robot.send_action(action)
    precise_sleep(period_s)
```

This package adds the missing XYZ-to-timestamped-action layer while still
using those official calls underneath:

```python
# One XYZ target.
plan = planner.plan_to(
    (
        start_xyz[0],
        start_xyz[1],
        start_xyz[2] + 0.001,
    ),
    start_joint_positions_deg=start_joints,
    start_gripper_position=start_gripper,
    limits=MotionLimits(
        max_joint_speed_deg_s=5.0,
        max_joint_acceleration_deg_s2=10.0,
    ),
)
report = driver.execute(
    plan,
    confirmed=True,
    camera_clearance_confirmed=True,
)

# An XYZ series uses the same driver and returns the same MotionPlan type.
plan = planner.plan_path(
    [
        (start_xyz[0], start_xyz[1], start_xyz[2] + 0.001),
        tuple(start_xyz),
    ],
    start_joint_positions_deg=start_joints,
    start_gripper_position=start_gripper,
)
```

## Wrist-camera safety boundary

The official SO-101 URDF and MJCF contain only the stock wrist/gripper. They do
not contain the mounted camera bracket, PCB, lens, USB connector, or cable.
Consequently:

- MuJoCo success is **not** a wrist-camera clearance certificate.
- Cartesian planning rejects a start outside the URDF joint ranges by default.
- Every physical connection requires a separate camera-clearance confirmation,
  because official LeRobot connection itself re-enables torque.
- With no empirical boundary, the fallback hardware gate allows at most one
  degree of excursion for the shoulder, elbow, and wrist-flex joints and locks
  wrist roll and gripper.
- Supplying `camera_safety_boundary` and `camera_kinematics` replaces that
  blanket fallback with the localized rule below. Set
  `use_legacy_camera_joint_gate=True` only when both gates are desired.

### Recorded camera/base-joint contact boundary

Recorded read-only on July 28, 2026:

```text
calibration/wrist_camera/waveshare_follower_base_contact.json
```

All six `Torque_Enable` registers were `0` before and after the pose read. The
capture opened only LeRobot's low-level bus, read the official calibrated
positions, and closed the port without sending a torque, configuration, or
`Goal_Position` write:

```text
shoulder_pan   =   -2.549°
shoulder_lift  = -105.319°
elbow_flex     =   95.780°
wrist_flex     =   48.132°
wrist_roll     =   91.121°
gripper        =    3.361
```

The camera was touching the rotating base-joint assembly at that pose. The
boundary is therefore expressed in `shoulder_link`, the rotating frame
immediately after `shoulder_pan`, rather than in the fixed world frame. The
SO-101 boundary schema rejects any other reference frame, including fixed
`base_link`:

```text
T_shoulder_ee =
    inverse(T_world_shoulder) @ T_world_ee
```

Here `T_world_shoulder` and `T_world_ee` are the shoulder and end-effector
poses expressed in the world frame; the result is the end-effector pose
expressed in the rotating shoulder/base-joint frame.

In that frame, the recorded gripper position is approximately
`(-171.05, -8.08, 20.39) mm`. The `gripper_frame_link` local `+Z` approach axis
has a recorded downward elevation of `38.593°`.

A second torque-off, read-only capture recorded a left/right-symmetric
non-interfering pose with wrist roll `+35.560°`. After the wrist joint's
mechanical limiter was identified, a third torque-off, zero-write capture
measured one danger edge at `+151.604°`. The operator then rotated back toward
the previous danger edge; a fourth torque-off, zero-write capture measured
`+35.033°`, a signed change of `-116.571°`. The two measured danger edges are
therefore `+35.033°` and `+151.604°`. The original `+91.121°` contact sample
lies inside this shorter arc rather than defining one endpoint.

A candidate is rejected only when all three conditions hold:

1. its relative gripper position is within `30 mm` of the recorded position;
2. its approach axis has a downward elevation greater than `38.593°`;
3. its wrist roll lies on the inclusive shorter arc from `+35.033°` to
   `+151.604°`.

Thus the localized position/downward limit is inactive outside that measured
dangerous roll arc. Rotating `shoulder_pan` alone does not change the relative
pose or the result. The driver checks every trajectory sample, subdivides
joint interpolation to at most `0.25°` per check, and rechecks fresh measured
poses and measured-to-command transitions during execution.
The saved boundary is bound to both the URDF SHA-256 and follower motor
calibration SHA-256; changing either invalidates it and requires recapture.

Inspect the saved boundary without opening the serial port:

```bash
.venv/bin/python \
  so101_motion/examples/check_wrist_camera_boundary.py
```

The verified self-check accepts the recorded boundary pose, gives the same
result after `shoulder_pan +90°`, rejects `wrist_flex +1°`, and accepts
`wrist_flex -1°`.

To read a future torque-disabled pose without using LeRobot's torque-enabling
high-level connection:

```bash
.venv/bin/python \
  so101_motion/examples/read_hardware_pose_torque_off.py
```

To recapture after deliberately placing a torque-disabled arm at a newly
reviewed contact boundary, add:

```bash
.venv/bin/python \
  so101_motion/examples/read_hardware_pose_torque_off.py \
  --save-boundary=calibration/wrist_camera/new_boundary.json
```

The utility refuses to overwrite an existing boundary unless
`--overwrite-boundary` is also supplied.

Do not autonomously move from the observed folded pose near
`[0, -105, 96, 74, 0]` degrees. Although that pose can be read and restored by
joint-space code, it is outside the model and a 1–2 mm Cartesian request can
produce several degrees of shoulder/wrist movement.

For a first physical test:

1. Manually/teleoperatively place the arm in a visibly open, in-model pose.
2. Verify at least 50 mm physical clearance around the camera, lens, connector,
   and cable.
3. Run the supervised torque/hold test first, accounting for possible motion
   when LeRobot connects.
4. Only then consider `+1 mm` world Z and return, with every joint delta under
   one degree, wrist roll/gripper locked, 1°/s speed, and 2°/s² acceleration.

No planner in this package or LeRobot provides collision certification.

## Test

All automated tests are offline:

```bash
PYTHONPATH=so101_motion/src \
  .venv/bin/python -m unittest discover -s so101_motion/tests -v
```

As of August 5, 2026, the suite contains 120 offline tests covering models,
serialization, limit-respecting trajectory generation, LeRobot adapter safety
gates, base-joint-relative camera-boundary transforms, real LeRobot FK/IK,
interactive key/visibility routing, semantic frame math, transactional jaw and
joint limiting, camera-fault isolation, role-local camera replacement, IK
generations, motion epochs, and MuJoCo execution behavior.
