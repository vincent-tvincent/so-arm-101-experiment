# LeRobot Basic Commands for the Waveshare SO-ARM101

> Current deployment note (September 3, 2026): the Mac now owns only the
> leader, while Linux owns the follower, cameras, runtime, datasets, and UI.
> Use `doc/split-host-remote-control.md` for the authenticated two-host launch
> and non-motion preflight. The older one-host commands below remain useful for
> local diagnostics but are not the active topology.

This is a local quick reference for the Waveshare SO-ARM101 leader, follower,
global Arducam, and wrist camera used with this Mac. It matches the installed
LeRobot `0.6.0` command-line interface.

September 5 control update: see [camera-loss hold and clearance recovery](camera-hold-and-clearance-recovery.md)
for the offline-verified changes to camera faults and recovery from a flagged
starting pose. Activation of the running Linux controller is a separate step.

## Known hardware mapping

| Device | Local identity |
| --- | --- |
| Leader arm | `/dev/cu.usbmodem5B3D0428551` |
| Follower arm | `/dev/cu.usbmodem5B610368921` |
| Global camera | `Arducam-5648-5MP-S-HDR`, USB serial `SN0001` |
| Wrist camera | `USB Camera`, USB serial `CN02KX4NLG0004ABK00`, USB `1e45:0209` |
| Leader calibration ID | `waveshare_leader` |
| Follower calibration ID | `waveshare_follower` |

USB port names can change after reconnecting hardware. Recheck them before motor setup, calibration, recording, or replay if the commands stop connecting.

## Environment setup

Activate the existing environment:

```bash
cd "/Users/vincentpu/Library/CloudStorage/OneDrive-个人/so-arm"
source .venv/bin/activate
```

Install only SO-ARM motor-control support:

```bash
python -m pip install "lerobot[feetech]"
```

Install the complete command set needed for recording, replay, and dataset visualization:

```bash
python -m pip install "lerobot[core_scripts,feetech]"
```

The current environment has `lerobot[feetech]`, but `lerobot-record`, `lerobot-replay`, and `lerobot-dataset-viz` will require the `core_scripts` installation above.

Check the installed version:

```bash
python -c 'import importlib.metadata as m; print(m.version("lerobot"))'
```

## Offline FK/IK validation

Verified on July 21, 2026, with LeRobot `0.6.0`, Placo, Pinocchio, and the
official `SO-ARM100/Simulation/SO101/so101_new_calib.urdf` model. This test does
not open a serial port, enable torque, or move either arm.

```bash
source .venv/bin/activate
python scripts/test_so101_kinematics.py
```

See `doc/so101-fk-ik-readme.md` for the dedicated FK/IK command reference,
joint convention, tolerances, model paths, and safety boundary.

The same reference documents
`scripts/drive_so101_large_workspace_with_mujoco.py`, a simulation-first
40 mm Cartesian excursion profile that returns to center between positive and
negative world-axis moves, and
`scripts/drive_so101_three_coordinated_poses_with_mujoco.py`, whose diagonal
Cartesian targets visibly move four arm joints together.

All three physical demos capture the follower's measured pose immediately
after connection. After a successful full or `--stage-only` run, they move all
five arm joints back to that exact starting/folded pose before disconnecting
with torque disabled. A fault, Ctrl-C, or viewer closure skips the automatic
return and disables torque immediately. A calibrated measured starting pose is
accepted even when it lies outside the narrower MuJoCo joint ranges; model
limits still apply to the generated staging and Cartesian IK targets.

The script computes forward kinematics for a known six-value joint vector,
solves inverse kinematics from a different seed, and then checks the recovered
end-effector pose. Only the five arm joints participate in IK; the sixth
gripper value is carried through unchanged. The verified run converged to zero
reported position and orientation error and printed `Result: PASS`.

LeRobot's `RobotKinematics.inverse_kinematics()` performs one numerical solver
update per call. The offline test repeats that update (20 iterations by
default) because its seed is deliberately far from the target. Small real-time
Cartesian commands normally converge across successive control-loop updates.

Placo reported apparent mesh self-collisions in the URDF neutral pose during
model loading. The warning did not prevent the FK/IK test from passing, but the
script is not a collision-safety validator and its result does not authorize
physical motion.

## Installable Cartesian motion package

Implemented and verified offline on July 27, 2026:

```bash
.venv/bin/python -m pip install --no-build-isolation --no-deps -e so101_motion
.venv/bin/python so101_motion/examples/plan_and_simulate.py
```

For a visible real-time run on macOS:

```bash
.venv/bin/mjpython so101_motion/examples/plan_and_simulate.py --viewer
```

As of July 28, 2026, `--viewer` defaults to real-time playback and keeps the
final pose visible until the MuJoCo window is closed. Add `--hold-seconds 5`
for an automatic five-second close, or `--no-realtime` for fast playback while
still holding the final frame. The example makes five 50 mm diagonal
excursions and returns through center after each one. Every leg changes X, Y,
and Z; the ten requested Cartesian legs total exactly 500 mm and span 80 mm X,
64 mm Y, and 80 mm Z.

Run the separate coarse sphere-coverage trajectory with:

```bash
.venv/bin/mjpython \
  so101_motion/examples/sweep_sphere_circles_mujoco.py --viewer
```

Its verified default is simulation-only: a 30 mm radius, five latitude
circles, and 16 pass-through segments per circle. The circles alternate
direction and connect along one meridian as a single 87-target pole-to-pole
plan. The script reuses the package's LeRobot-based IK solutions and replaces
only the stop-at-waypoint timing with a continuous-velocity cubic joint
spline.

Headless MuJoCo completed all 1,755 samples over 58.467 seconds with a
0.467 mm maximum IK residual. The requested surface polyline is 0.792 m, the
sampled FK surface path is 0.801 m, and the maximum radial deviation is
1.112 mm. The plan has zero interior rest samples and remains below
11.457 deg/s and 46.799 deg/s^2. Optional `--radius-mm`, `--rings`, and
`--points-per-circle` arguments are bounded to a coarse workspace. Only the
defaults above were fully executed; every nondefault combination must pass the
script's IK, model-limit, sampled-speed, and sampled-acceleration checks at
runtime.

Run the largest and fastest fully verified simulation profile with:

```bash
.venv/bin/mjpython \
  so101_motion/examples/sweep_largest_fast_sphere_mujoco.py --viewer
```

Verified July 28, 2026: this launcher uses a 45 mm radius, a sphere-center
offset of 15 mm outward from the initial gripper pose, and a 100 mm/s
Cartesian chord-speed target. Dynamic MuJoCo completed all 1,003 samples over
33.400 seconds. The sampled FK path covered 1.203 m of the sphere surface with
1.442 mm maximum radial deviation, a 0.493 mm maximum IK residual, and zero
interior rest samples. A 50 mm trial crossed the generated-target elbow
margin. “Largest” and “fastest” are the tested bounds of this simulation
script, not certified limits for the physical arm or mounted wrist camera.

For the largest verified circle in one positive-Z horizontal plane:

```bash
.venv/bin/mjpython \
  so101_motion/examples/sweep_largest_fast_horizontal_circle_mujoco.py \
  --viewer
```

Verified July 28, 2026: the circle radius is 160 mm, its world-frame center is
`(316.5, 0.0, 62.0)` mm, and its plane is therefore perpendicular to world Z
and 62 mm above the world XY plane. The script uses several official LeRobot
IK seeds per point and selects a continuous closed branch before applying the
100 mm/s maximum bounded chord-speed profile. Dynamic MuJoCo completed 844
samples over 28.100 seconds, with a 0.493 mm maximum IK residual, 0.987 mm
maximum radial deviation, 3.647 mm maximum plane deviation, and zero interior
rest samples. A 160.5 mm trial had no valid inner-point candidate under the
five-degree joint margin. This is a simulation search result, not a global
workspace proof or physical wrist-camera clearance certificate.

`so101_motion.SO101MotionPlanner.plan_to()` accepts one absolute XYZ target;
`plan_path()` accepts a series. Both return a serializable, timestamped
`MotionPlan` with optional speed, acceleration, orientation, gripper, and hold
parameters. Per-waypoint `MotionLimitOverrides` inherit unspecified values
from the plan-wide limits. `LeRobotArmDriver` and `MuJoCoArmDriver` consume
that same plan.

The package reuses official LeRobot `RobotKinematics`, follower/config classes,
`send_action()`, relative-target clipping, and `precise_sleep`; it does not
copy the official FK/IK or serial-control implementations. See
`so101_motion/README.md` for the API and comparison examples.

### Interactive keyboard UI and VLA trajectory workflow

Implemented August 3, 2026. Install the optional local web dependencies and
launch the simulation interface through `mjpython`:

```bash
.venv/bin/python -m pip install --no-build-isolation \
  -e "so101_motion[simulation,interactive-ui]"

.venv/bin/mjpython -m so101_motion.interactive.server
```

Open the printed `http://127.0.0.1:8765/` loopback URL. This command has no follower
port, cannot enable physical torque, and uses the official LeRobot-backed
planner only against the URDF plus a persistent MuJoCo session. It implements
the direct Cartesian/orientation/jaw key mapping, visible-tab heartbeat motion stop,
position-only mode, transactional rejection, motion epochs, the saved
wrist-camera boundary, preflighted multi-sample orientation transitions,
critical points, finite candidate generation, C2 quintic pass-through paths,
and simulation replay. The current offline suite passes 138 tests. A loopback
smoke verified the uncached HTTP/JPEG routes, loopback-origin WebSocket,
workflow snapshot, and six semantic health cards.

The local UI no longer uses a URL token or session cookie. Both simulation and
physical servers bind only to `127.0.0.1`; the WebSocket accepts only the exact
`127.0.0.1` or `localhost` origin for the configured port. HTML, JavaScript,
CSS, and frames use `Cache-Control: no-store`, so reloading the plain URL obtains
the current client after a server restart. Camera connection and reassignment
are direct button actions without a second confirmation dialog. Torque uses one
explicit toggle; Home/Fold remain separate buttons. Physical dataset replay
retains its typed confirmation.

The first open tab receives the single control lease. A second or reloaded tab
is marked `Observer only` and cannot arm, connect, or send keys until the user
presses **Take control**. Lease transfer stops queued motion while preserving
the current torque state; camera reassignment does the same. Physical replay
alone retains its typed confirmation.
The old tab remains connected as an observer. This prevents an abandoned
background tab from making the visible page appear unresponsive.

The separately confirmed physical entry point reuses official LeRobot follower
connection, calibration, `get_observation()`, cameras, `send_action()`, feature
packing, and `LeRobotDataset`. It does not open a second camera or serial bus.
It now starts in a hardware-disconnected setup state. Startup uses the
AVFoundation device list only as metadata to estimate the number of neutral
OpenCV slots; it does not call `OpenCVCamera.find_cameras()` or capture a frame
from every source. Screen-capture and Desk View entries are excluded. Because
FFmpeg and OpenCV index order was observed to disagree on this Mac, the setup
page intentionally labels sources only as `OpenCV source N`.

The control user selects two different source slots plus an independent
resolution for each role. One Connect click opens only those two cameras and
the follower, with no secondary camera-confirmation dialog. The two live panels
then identify which source is which. Source and resolution selectors remain
editable while connected; applying a change first disarms and closes the active
camera/follower runtime, then reconnects the selected pair with torque off.
Frame requests remain bound to the exact selected source. Use
`--camera-count=N` only if the metadata-derived neutral slot count is wrong.

As of August 4, 2026, the physical server does **not** load MuJoCo during the
default connection path. A previous default `--scene` value caused the page to
remain in `CONNECTING` after both cameras and the follower had opened, with a
second set of model collision warnings visible in the terminal. The scene is
now opt-in with
`--scene=SO-ARM100/Simulation/SO101/scene.xml`; omit it for live keyboard
control and camera streaming. The page and terminal also report each connection
stage so a future block is localized. This repair is covered by the 107-test
offline suite; physical restart verification is still required.

The following hardware retry reached terminal stage `Physical runtime ready;
torque remains off`, while the browser stayed on `PHYSICAL_SETUP`, displayed
the previous `Reading the initial joint pose and both camera frames` message,
and showed `Input stale`. The first physical snapshot was passing
`ObservationEnvelope.joint_positions` directly; that value is intentionally a
Python `MappingProxyType`, which the WebSocket JSON encoder rejects. The old
broadcaster caught the encoder exception as if the browser had disconnected,
removed its control lease, and did not log the failure. The runtime now copies
the joint mapping to a JSON dictionary, validates the complete snapshot before
fanout, and preserves the control lease if server-side encoding fails. A
regression test serializes the physical snapshot, and all 107 offline tests
pass. Physical restart verification of this repair is still required.

Camera capture defaults to the verified 30 FPS request for both devices. The
default 15 FPS dataset rate is an independent synchronized sampling rate and
must not be passed to the Arducam as its hardware capture request; LeRobot 0.6
will reject requested 15 FPS when AVFoundation reports the actual 30 FPS mode.

The installed LeRobot 0.6 API exports `Cv2Backends` from `lerobot.cameras` and
`OpenCVCameraConfig` from `lerobot.cameras.opencv`; the interactive runtime uses
those public import locations.

An early August 4 check completed startup using name-derived global and wrist
selectors with a 30 FPS capture request. Authenticated HTTP
checks returned a 1280x720 global JPEG and a distinct 640x480 wrist JPEG. The
server was stopped without arming browser motion. The existing read-only bus
checker then reported `Torque_Enable=0` for all six joints both before and after
the pose read, and reported zero goal-position, configuration, and torque
writes. The LeRobot warnings that AVFoundation retained its default format
instead of `MJPG` were non-fatal; both feeds delivered successfully.

An older browser tab may still execute the pre-August-4 simulation client and
request `/sim-frame.jpg?request_token=`. The physical setup server now treats
that obsolete request as an empty `204` response instead of an authorization or
rendering failure, and per-frame HTTP access logging is disabled. Reload the
plain URL to replace the stale client; the current client requests
`/camera-frame/global.jpg` and `/camera-frame/wrist.jpg` after connection.

An August 4 retry exposed one transient follower-bus failure while official
LeRobot `configure()` was restoring torque: wrist-roll servo ID 5 did not return
the acknowledgement for its `Lock=1` write. A subsequent read-only check read
all six motors and found every `Torque_Enable` register at zero, confirming the
port and wrist servo were present. The runtime now supplies three additional
retries through LeRobot's own single-register `num_retry` API and performs
best-effort torque-off, serial close, and camera release after any partial
connect failure. If ID 5 still fails after four total attempts, power down
before reseating its three-wire connectors and inspect the wrist cable path and
power supply.

The guarded retry was then physically verified: the same follower and both
named cameras completed startup, the server reached `Application startup
complete`, and no browser motion was armed. After shutdown, the read-only bus
checker again reported `Torque_Enable=0` on all six joints before and after the
pose read.

```bash
.venv/bin/python -m so101_motion.interactive.physical_server \
  --serial-port=/dev/cu.usbmodem5B610368921 \
  --robot-id=waveshare_follower \
  --calibration-dir=calibration/so_follower \
  --leader-port=/dev/cu.usbmodem5B3D0428551 \
  --leader-id=waveshare_leader \
  --leader-calibration-dir=calibration/so_leader \
  --robot-control-fps=60 \
  --camera-fps=30 \
  --dataset-repo-id=local/so101_keyboard_task \
  --dataset-root=recordings/so101_keyboard_task \
  --dataset-fps=15 \
  --task='Pick up the object and place it in the target'
```

Open the printed plain loopback URL. Each live-view card owns its source,
resolution, and Apply control. Before the first connection, choose both cards'
settings and press either **Connect both cameras** button; only those two
sources open. After connection, each button becomes **Apply global only** or
**Apply wrist only**. A role-local Apply holds the current pose, purges queued
motion without changing torque, and transactionally replaces only that LeRobot
camera through the serialized hardware-I/O worker. The other camera and follower
remain connected, and a failed replacement retains the prior camera when possible.
Once connected, a stale/repeated whole-hardware Connect request is rejected so
it cannot close both cameras or rebuild the follower runtime.

Both setup selectors default to the verified common `640x480` at 30 FPS so a
reversed initial role guess can still show two identification frames. The UI
also offers native/default, `320x240`, `640x360`, `640x480`,
`1280x720`, `1920x1080`, and `2592x1944`. A camera may reject an unsupported
mode, in which case connection fails visibly and no arm motion is enabled.
Optional `--global-camera=OPENCV_INDEX`, `--wrist-camera=OPENCV_INDEX`,
`--global-resolution=CHOICE`, and `--wrist-resolution=CHOICE` arguments set
initial UI choices; `CHOICE` must be one of the options listed above.
The global and wrist cards are equal width on a desktop layout and use `contain`
sizing, so the complete 16:9 and 4:3 frames remain visible without crop. Each
card also displays the exact selected OpenCV source.

Clear the workspace before starting: official follower connection configures
the motors and may briefly restore torque before the runtime requests
torque-off. The Controller card uses a single **Enable torque** button click;
that action does not move the arm. Focus/heartbeat loss or leaving the page
clears held keys, cancels the active transition, and stops setpoint advancement
without disabling torque. **Disable torque**, Escape, a hardware fault, or
server shutdown requests torque-off. Real replay has no keyboard shortcut and requires a prior
simulation pass plus exact `REPLAY candidate_ID` confirmation.

August 9 leader/keyboard handoff: the optional `--leader-port` path uses
LeRobot's official `SOLeader.connect(calibrate=False)` and `get_action()` APIs.
Press **P** (or the Controller button) to switch sources without moving,
homing, resetting, or changing follower torque. Keyboard to leader enters a
pickup wait: manually match the leader to the follower's measured pose before
following resumes, so switching cannot command a step jump. Leader to keyboard
immediately holds the current follower pose and accepts Cartesian keyboard
input from there. Press **O** in leader mode to freeze/unfreeze only the
gripper. Re-enabling jaw follow likewise waits until leader and follower jaw
positions match. Camera selection/reconnection does not change either source
or torque state.

August 11 near-limit handoff fix: a reproduced leader-to-keyboard pose had
`wrist_flex=93.8 deg` inside the former five-degree soft margin of the URDF
`95 deg` upper limit. The old generated-target validator rejected every IK
result from that seed, including a +Y solution that reduced wrist flex to
`93.77 deg`, so the follower appeared stalled despite healthy actuators. An
interactive solve may now remain level with or move inward from a soft-margin
seed, but it may not move farther toward either mechanical limit. The
interactive soft margin is now one degree; generic offline trajectory planning
retains its conservative five-degree default. Absolute URDF limits, the
wrist-camera segment boundary, speed/acceleration limiter, and wrist-roll
preservation remain enforced. Each leader-to-keyboard switch is logged as
`control_source_handoff`; rejected held motion is logged as
`interactive_motion_diagnostic` with the concrete joint/range detail.

August 11 pose-alignment display: the center **Pose alignment** panel renders a
lightweight FK skeleton from the same LeRobot `RobotKinematics` model used by
the controller. Mint is the measured follower; amber is the live leader. In
leader mode they are overlaid and a leader-to-follower arrow is drawn for each
of the five arm joints plus the gripper jaw. The largest gated mismatch is
highlighted and reported with a direct correction such as
`Move leader Elbow -12.0°`. In keyboard mode
the leader drawing is attached to the follower so the panel does not imply a
stale leader target. Large filled spheres mark the six actuated joints;
existing helper frames and jaw endpoints use smaller, low-opacity outlined
markers so they remain visible without looking like additional servos. The
gripper now has two distinct FK-derived branches: its fixed jaw ends at the
URDF `gripper_frame_link`, while the moving jaw starts at the real revolute
hinge and reflects the normalized jaw position. This restores the fixed finger
without reviving the earlier incorrect mirrored/helper line.
Drag the panel to rotate its virtual viewpoint, use the wheel/trackpad to zoom,
and double-click or press **Reset view** to restore the default. These view
controls never move either arm or change a physical camera.

The default leader pickup window is now `±15°` for arm joints and `±20`
normalized units for the jaw. Arm and jaw pickup are independent: once all
five arm joints are aligned, they can follow even while jaw opening remains
frozen and waits for its own match. Override either window with
`--leader-pickup-tolerance-deg` and
`--leader-gripper-pickup-tolerance-units` when a particular calibration needs
a different window.

The upper-right corner of the 3D alignment view provides **Move follower to
leader** beside a full-size **Reset view** button.
This one-click action latches the current leader sample, checks every URDF
joint limit and the wrist-camera segment boundary, and executes the same
bounded minimum-jerk transition machinery used by Home/Fold. It does not skip
preflight and does not continuously chase a moving leader during the
transition. In leader-control mode, Space invokes this same sampled-pose
transition; in keyboard-control mode, Space remains Partial Home.

August 11 dashboard layout: the actuator telemetry card is named **Status**
and contains no command buttons. Its header continuously reports both torque
state and whether the follower is under keyboard or leader control. Torque,
keyboard/leader source, gripper clutch, Position only, partial Home, full Home,
and Fold are grouped in one thin **Robot actions** bar immediately below
the two camera panels and above Status/Pose/Control. Camera Apply controls, VLA replay, control-lease
acquisition, move-to-leader, and 3D view reset remain with their respective panels because they
do not actuate the arm in the same way.
The Robot actions bar presents speed as a labeled five-step slider. The Control
grid retains a non-interactive speed status card and the `1`–`5`/Shift keyboard
hint, but does not duplicate the slider. Both displays use the same
profile-selection state; level 3 remains the startup default, and holding left
Shift temporarily selects level 5 without changing the slider's stored
selection.
The five numeric labels use a fixed five-column scale with a tick directly
above each number; endpoint labels are inset to the range thumb centers rather
than stretched beyond the visible track.
The remaining bar space contains compact press-and-hold negative/positive pairs
for X, Y, Z, elevation, wrist roll, and jaw opening. These controls emit the
same sequenced key-down/key-up messages as their displayed keyboard bindings;
release, pointer cancellation, focus loss, or the normal input-freshness gate
stops the jog. Unusable pairs are disabled from live state, including all jogs
in leader mode and orientation jogs while independent orientation control is
off.

August 11 live lag observation: an eight-second read-only observer measured
159 physical snapshots with 50.7 ms median, 54.6 ms p95, and 72.2 ms maximum
spacing. That exposed a 20 Hz default plus an avoidable scheduling coupling:
leader reads, follower reads/writes, camera snapshots, telemetry, and browser
publication all shared one control tick. The runtime now polls the official
leader serial API in an independent background owner requested at 260 Hz (to
retain at least 240 Hz after normal host scheduling overhead), runs follower
observation/command at 60 Hz by default, samples cached camera frames at 30 Hz,
collects servo telemetry asynchronously, and publishes the browser snapshot in
a separate 30 Hz task. The physical motion loop has its own thread and samples
keyboard intents as well as leader input; both sources therefore use the same
serialized follower dispatch path without sharing browser snapshot/JPEG
workers. Every five seconds the terminal reports measured values
as `control_rates follower_hz=... leader_hz=...`; these achieved rates are the
evidence to use, rather than the configured targets alone. Override them with
`--robot-control-fps` (`--control-rate` is an alias), `--camera-fps`, and
`--leader-poll-rate` (the latter rejects values below 240).
The follower loop is deliberately not advertised as 240 Hz: its synchronous
position-read plus command-write share the 1 Mbps servo bus and require a live
timing measurement before increasing that bus load.

The robot and camera FPS arguments are best-effort targets, not required
achieved rates. A request such as `--robot-control-fps=1000` is valid even if
serial round trips sustain only about 300 Hz. `--camera-fps` controls the
camera-device capture request, cached-frame sampling cadence, and browser
delivery target; unsupported hardware rates may negotiate lower. The verified
wrist-camera 1920x1080 mode retains its protective 25 FPS cap. Terminal
`control_rates ...` and `camera_rate ...` lines report measured loop and
publication rates every five seconds.

Live leader-only verification on August 11 used the documented
`/dev/cu.usbmodem5B3D0428551` leader port for five seconds with no follower,
camera, torque, or motion connection. The 260 Hz requested sampler measured
259.96 Hz over its latest 512 samples with a 0.27 ms final sample age and no
read error. This confirms the independent leader input path exceeds 240 Hz on
this host; the terminal's periodic rate line remains the check during a full
teleoperation session.

The same observation had shown repeated wrist-camera AVFoundation reopen
cycles. Their retry delay backs off exponentially from 0.5 s to 8 s until a
valid frame resets it, reducing avoidable capture-thread load without changing
torque. Camera selection/recovery and browser throughput no longer set the
leader polling cadence.

For an actuator classified as `STALLED` or `OVERLOADED`, live control purges
the unreachable command and writes the measured follower pose as the new hold
target. Torque remains enabled and the named actuator card stays in its alarm
state. In leader mode, resumption requires manual leader pickup at that held
pose; a gripper stall also freezes the gripper clutch. Confirmed offline,
servo-register, thermal, or voltage faults still request torque-off because a
position hold cannot safely recover loss of reliable actuator control.

August 4 camera/control fault fix: official LeRobot `SOFollower.get_observation()`
reads motor state and all cameras as one operation, so a dead OpenCV background
thread previously raised before the valid motor state could reach the
controller. The hardware executor now composes LeRobot's public
`bus.sync_read("Present_Position")` and per-camera `read_latest()` APIs under the
same single I/O owner. Each camera failure is reported independently in the UI
and that feed is hidden, while valid joint state and arm control continue. The
dashboard now places named actuator temperature, voltage, and current (when
available), warnings, torque enable/disable, Home, and Fold in Controller. The separate actuator
strip was removed. The Controller card no longer repeats mode, profile, XYZ,
elevation, tool roll, or jaw position; those values live only in the semantic
keyboard cards. Cartesian values are labeled in `mm`, orientation values in
degrees, and the calibrated gripper feature in actuator `units`. M/R/T lock
states are shown as ON/OFF and incompatible orientation controls are visibly
disabled.

August 4 arm-read recovery: a live failure showed
`Failed to sync read 'Present_Position' ... after 1 tries` followed by
`There is no status packet`. LeRobot's public `sync_read(..., num_retry=...)`
supports retrying this group read, but the local minimum-retry adapter had only
covered single-motor `read` and `write`. It now also applies the configured
`--motor-io-retries` value to `sync_read` (default: three additional attempts).
An Enable torque request is rejected until its controlling tab reports `Input fresh`,
and any torque/control exception is returned visibly without closing the browser
WebSocket. A failed enable transaction also requests torque-off before reporting
the error. This recovery path passed offline tests; if all four group-read
attempts still report no status packet, treat that as a real follower power,
cable, USB, or servo-bus fault rather than bypassing it.

August 5 control-loop timeout fix: the interactive loop previously allowed only
`0.4 s` for a complete observed-position read and `0.25 s` for a dispatch. A
single STS3215 retry could exceed either caller timeout and was incorrectly
reported as `SOFTWARE_ABORT: physical control fault: TimeoutError`. Observation
and dispatch now have bounded `1.0 s` and `0.8 s` caller waits, respectively.
If one still expires, the current transition and expired motion epoch are
discarded, setpoint advancement pauses, and observation retries without
turning torque off. The page reports `IO_TIMEOUT`; explicit servo status faults
remain hard faults.

August 5 embedded-browser keyboard fix: live inspection showed the follower
armed and all six actuator cards healthy, but the controller decision remained
`INPUT_INACTIVE`. The embedded browser's document-focus query was false even
while the visible dashboard accepted Home/Fold clicks, so its 100 ms heartbeat
continuously cleared all held motion keys. The browser now treats the visible control
tab plus real key events as active input, focuses the keyboard panel on lease
or click, and sends an immediate heartbeat on every captured key edge. Left
Shift is not required for continuous movement; a hidden tab still clears keys and
stops setpoint advancement without turning torque off.

Left Shift now provides only a momentary maximum-speed override. Holding it
selects level 5 (`160 mm/s` Cartesian, `100 deg/s` orientation, and `120 jaw
units/s`) without changing the persistent 1/2/3/4/5 selection; releasing Shift
restores that selection immediately. Level 3 is the startup default. The
dashboard speed card shows `maximum (Shift level 5)` while the override is active.

August 5 responsive-jog update: the five requested profiles are now `15`, `40`,
`80`, `120`, and `160 mm/s`; the live coordinated joint limiter is `30 deg/s`
and `120 deg/s^2`. Home and Fold now deliberately use that level-5 joint limit,
including when a supplied preset artifact contains a slower default. Fixed
wrist-view transitions, replay, and generated trajectories retain their
separately preflighted limits. The
interactive elevation/roll solver first reuses the currently latched free-angle
branch and searches the other bounded branches only if it fails. Failed
orientation ticks now use the same bounded step backoff as Cartesian ticks.
This prevents twelve full IK branches from blocking every ordinary jog and
prevents a large elevation tick from being rejected when a smaller safe tick is
solvable. The jaw binding is `[` close and `]` open; the calibrated endpoints
remain closed=`0`, open=`100`.

On August 6 the straight-down and camera-plane alignment/lock controls were
removed from the dashboard, keyboard router, and session transition
coordinators. Their lower-level schemas remain only for backward-compatible
loading and offline experimentation.

August 5 fixed-fold and planar wrist constraint: after the operator placed the
arm at the desired Fold pose, the low-level read-only tool captured
`shoulder_pan=-0.7033`, `shoulder_lift=-104.7912`,
`elbow_flex=95.2527`, `wrist_flex=74.8571`, and
`wrist_roll=-0.9231` degrees. Every `Torque_Enable` register was `0` before and
after; the capture made zero goal, configuration, or torque writes. This is now
the fixed built-in Fold target instead of a server-startup-dependent pose, and
Fold preserves the live jaw opening. Pure Cartesian translation in normal and
position-only modes now projects the measured `wrist_roll`
joint as an exact IK constraint on every official LeRobot solver update. An
offline 2 mm X/Y check held `wrist_roll` exactly while remaining within the
existing 0.5 mm Cartesian tolerance. Elevation jogging uses the same projected
constraint, so Q/E no longer changes the numeric wrist-roll joint; H/L remains
the continuous wrist-roll control.

The keyboard panel now requests the single local control lease when clicked.
If a key is pressed while another tab owns the lease, the page requests control
and explicitly asks for the key again instead of silently dropping it.

Orientation-mode changes now re-anchor both the semantic pose and the virtual
joint-rate state at the latest measured joints. This fixes Position-only's
first Cartesian command being rejected indefinitely as `joint limiter is
braking` after motion in the previous mode.

August 5 live physical verification: a server process that was already running
continued using its imported Python input-router code even though a newly loaded
page showed the edited JavaScript and labels. Reloading the page was therefore
not a runtime update; torque was explicitly disabled and the physical server was
fully restarted. With the restarted runtime, the follower was moved through the
preflighted Home transition, a `0.4 s` fine-speed inward WebSocket command moved
the measured end effector from `X=279.0 mm` to `273.9 mm`, and browser-generated
`S` input moved it onward to `268.5 mm`. The browser, WebSocket, IK, dispatcher,
and servo path were thus all observed working together. The arm was returned to
Home afterward with torque left enabled at the operator's request. The current
`NO_CHANGE` decision text describes the latest idle control tick and can replace
an accepted-motion message immediately; use changing measured XYZ and actuator
positions as the authoritative motion readback until that status presentation
is revised.

Physical camera-level/lock and overload classification remain artifact-gated.
Supply `--camera-extrinsic`, an approved `--camera-motion-envelope`, and a
validated `--telemetry-profile` after supervised calibration when inferred
load/current thresholds are needed. Without one, healthy cards report the
neutral `CONNECTED` state and still decode the official STS3215 `Status`
register's voltage, sensor, temperature, current, angle, and overload bits.
The address-69 current feedback is displayed in mA using the documented 6.5 mA
unit. See the [Waveshare ST3215 documentation](https://www.waveshare.com/wiki/ST3215_Servo).

With a validated profile, critical load/current plus tracking error and
near-zero motion latches `STALLED`. The servo's own current/overload protection
bits latch `OVERLOADED` without a custom profile. Either condition turns the
affected named actuator card dark red
with white text and remains alarm-colored through the configured clear dwell.
Both are hard controller faults. A raw load/current reading alone does not
trigger a confirmed alarm color without a profile.

Home/Fold accept reviewed `--home-preset`/`--fold-preset` artifacts when
provided. If omitted, the physical runtime exposes a centered
`[0, -50, 65, 0, 0]` degree IK-ready Home. The fallback Fold retains the
torque-off startup values for base, elbow, wrist pitch, and wrist roll, but
explicitly sends `shoulder_lift` to the operator-verified folded-back target of
`-104.7°`; this prevents launching the server at Home from silently redefining
Home as the shoulder fold target. Both use synchronized, preflighted joint
trajectories and the wrist-camera contact boundary. Enable torque first, then
click **Move to home** before Cartesian jogging when the startup pose is outside
the IK-drivable region. Torque enable by itself never moves the arm.

The current shortcut contract takes its fixed `wrist_roll` reference from the
loaded Home preset, not from the arbitrary pose measured at server startup.
`R` targets Home minus 90 degrees, `E` targets Home plus 90 degrees, and `T` restores Home
degrees. These are absolute minimum-jerk wrist-only transitions using a 90°/s
speed and 300°/s² acceleration bound: all other arm
joints and the jaw are held at their transition-start values, existing
orientation locks must be released, the wrist-camera segment gate still runs,
and an out-of-URDF target is rejected rather than wrapped or accumulated.
Space is Partial Home (base/shoulder/elbow/wrist-flex only) in keyboard mode and
Move follower to sampled leader pose in leader mode; `N` is full Home; `M`
remains separate Fold. Enter and the Controller-panel toggle explicitly enable
or disable torque.

Verified August 5, 2026 on the connected follower: Home moved the measured
elbow from about `95 deg` to `68 deg` for the `65 deg` target, released the
controls using a `4 deg` physical settling tolerance, and Fold returned it to
about `95 deg` before torque-off. A short movement-key tap is retained as one
control tick, so it is not lost when browser key-down/key-up messages both land
between fixed-rate robot ticks. Releasing the movement key stops continuous
motion.

August 5 elevation and fine-Cartesian fix: the controller previously allowed
only three IK/rate-limit re-solves and treated a numerically converged
`99.9999972%` joint chord as a new braking cycle. At the observed camera-mounted
pose this made negative elevation remain on `joint limiter is braking` even
after the remembered velocity reached zero. The controller now permits four
bounded re-solves and accepts only a part-per-billion progress remainder as
numerical convergence; joint-position validation, the 10 deg/s speed bound,
the 20 deg/s² acceleration bound, and the wrist-camera segment check remain in
force. A real-URDF regression reverses elevation at that pose and verifies that
motion resumes after the finite deceleration interval.

Pure XYZ requests that LeRobot IK cannot yet resolve are now accumulated as a
Cartesian residual, capped at 2 mm. The residual is retried only while an XYZ
key is active and is cleared after a successful dispatch, controller
reinitialization, or orientation-mode change. This lets repeated fine Y input
cross the numerical resolution threshold without an unbounded delayed jump;
orientation, joint-limit, camera-boundary, mixed jaw/orientation, and dispatch
failures are not accumulated.

The current direction contract is `J/K = -Z/+Z` and `[/] = open/close`.
For this follower's normalized LeRobot gripper feature, `100` is the open
endpoint and `0` is the closed endpoint. The physical and simulation jaw
integrators use those endpoint semantics, so the dashboard label, keyboard
intent, and actuator command all agree.

August 5 Edge-specific fix: the actual Edge tab was observed with `Control
lease`, `Input fresh`, torque on, and healthy servos, but a Partial Home target
of `elbow=65 deg` settled at `68.4 deg`. The former `3 deg` endpoint tolerance
therefore kept the transition active indefinitely; preset buttons stayed
disabled and the runtime intentionally ignored Cartesian jogging. The final
settling tolerance is now `4 deg`, which remains much narrower than the URDF
range and only affects transition completion, not trajectory preflight or
joint limits. After restart, Edge `H` completed and re-enabled the controls
within one second; Edge-generated `S` input then moved measured X from `278.2
mm` to `274.2 mm`, and the arm was returned to Home with torque left enabled.

August 5 reversal/IK diagnosis: the online joint limiter retained the velocity
of the last accepted chord but did not decay it when a tick produced no arm
setpoint. A command in the opposite direction could therefore remain at zero
progress and repeatedly report `RATE_LIMIT`, even though the pose was well
inside the workspace. Every no-write tick now brakes that virtual velocity;
holding the reverse key yields at most a brief position-hold tick and then
continues in the requested direction. At the observed camera-mounted pose
`shoulder_pan=-0.4`, `shoulder_lift=-49.9`, `elbow_flex=68.7`,
`wrist_flex=1.7`, `wrist_roll=-111.0 deg`, the former IK orientation weight
`0.05` also failed both lateral 1.3 mm jogs while leaving position error just
outside tolerance. The soft weight is now `0.02`; the separate hard semantic
orientation tolerance remains `2 deg`. Offline checks passed `+X/-X`,
`+Y/-Y`, and `+Z/-Z` from that measured pose.

For recurring input failures, look for `interactive_motion_diagnostic`,
`interactive_jog_suppressed`, `transition_endpoint_wait`,
`transition_complete`, and `control_lease_transferred` in the server terminal.
Motion diagnostics are throttled and include the held keys, requested world
velocity, accepted and desired XYZ, measured named joints, and remembered
limiter velocity. The dashboard decision/log area is fixed at `52 px` high and
scrolls internally rather than pushing the rest of the page up and down.

The dashboard follows the installed LeRobot follower default
`max_relative_target=None`, matching official teleoperation. A previous local
hard-coded value of `2.0` repeatedly left the gravity-loaded elbow at the edge
of the requested target and made Home/Cartesian motion appear stalled. Use the
optional `--max-relative-target=VALUE` only when a supervised test shows that
extra LeRobot clamp is needed; the interactive controller still applies its
own joint speed/acceleration limits, camera boundary, motion lease, heartbeat,
and measured-arrival checks.

The known two-camera runtime and
retry/cleanup path have been exercised against the follower, but newly selected
or native-mode sources still need a visual check before recording. Complete the
staged acceptance checklist in `doc/interactive-vla-teleoperation-design.md`
before normal use.

The real SO-101 MuJoCo scene passed a headless dynamic execution: 682 samples,
22.700 seconds planned duration, 0.320 mm maximum IK residual, and successful
final joint tracking. The requested Cartesian waypoint polyline is exactly
500 mm. Because execution interpolates minimum-jerk joint positions rather
than Cartesian straight lines, sampled FK follows a slightly curved 502 mm
path. This is a robot-model test only. The official URDF/MJCF does not include
the mounted wrist camera, lens, connector, or cable.

The hardware adapter provides a static preflight and a separate supervised
torque/hold test:

```bash
# No serial connection:
.venv/bin/python so101_motion/examples/hardware_hold_test.py

# Physically supervised torque enable and measured-pose hold validation:
.venv/bin/python so101_motion/examples/hardware_hold_test.py --execute
```

The physical form is intentionally interactive. LeRobot's official follower
connect sequence re-enables torque before the current pose can be read, so the
arm may snap or settle toward a stale servo goal. If the measured pose already
satisfies the generated hold plan, the package sends zero target actions.
During the July 27 package validation, only the static form was run; the serial
port was deliberately left unopened because the exact mounted-camera envelope
was not yet represented in the model.

On July 28, the known camera/base-joint contact pose was captured without
actuation through LeRobot's low-level bus. The saved
`waveshare_follower_base_contact.json` boundary evaluates
`gripper_frame_link` relative to the rotating `shoulder_link` frame. It rejects
only the conjunction of:

- relative gripper position within 30 mm of the captured contact location;
- gripper approach axis farther downward than the captured 38.593° elevation;
- wrist roll on the inclusive shorter arc between the two manually measured
  mechanical danger edges at `+35.033°` and `+151.604°`.

The measured change from the second edge back to the first was `-116.571°`;
the original `+91.121°` contact sample lies inside that shorter arc. Both edge
captures had every torque register zero and no target, configuration, or
torque writes. Base rotation by itself is invariant, and orientation away
from that localized three-condition conjunction is not blanket-restricted.
Run the offline self-check with:

```bash
.venv/bin/python \
  so101_motion/examples/check_wrist_camera_boundary.py
```

Read a future torque-disabled pose without invoking the high-level
torque-enabling connection:

```bash
.venv/bin/python \
  so101_motion/examples/read_hardware_pose_torque_off.py
```

### Loaded-object pan and camera validation

Verified August 2, 2026 with the orange object visibly held in the gripper.
The motion used the package's `generate_joint_trajectory()` 20 Hz synchronized
minimum-jerk profile and the saved wrist-camera boundary. Only
`shoulder_pan` was energized; lift, elbow, wrist, and gripper torque were
verified as `0` at every control sample. The commanded path was a bounded
`-6 deg -> +6 deg -> center` pan sweep relative to the measured start:

| Pan speed limit | Plan duration | Result | Max tracking error | Center-return error |
| ---: | ---: | --- | ---: | ---: |
| `5 deg/s` | `10.00 s` | completed | `0.888 deg` | `0.352 deg` |
| `10 deg/s` | `5.95 s` | completed | `1.416 deg` | `0.176 deg` |
| `12 deg/s` | `5.60 s` planned | aborted by the sustained `1.5 deg` tracking guard | `1.615 deg` | not attempted after fault |

Both completed runs measured zero change in the other five joint readings.
The `12 deg/s` run disabled torque immediately rather than commanding a return.
Independent reads after every run confirmed all six torque registers were `0`,
and fresh global-camera snapshots confirmed that the orange object remained
between the gripper tips. Treat `10 deg/s`, not `12 deg/s`, as the current
verified fast bound for this loaded, pan-only test; this is not a general arm
speed certification.

This test also exposed a device-specific actuation hazard. With every torque
register initially `0`, one acknowledged `shoulder_pan` `Goal_Position` write
whose value exactly matched `Present_Position` changed that motor's
`Torque_Enable` from `0` to `1`. The pose did not change; an immediate cleanup
restored and verified all six at `0`. An earlier all-joint synchronized goal
seed likewise produced unexpected torque and was stopped before motion.
Therefore, on this follower, treat every goal-position write as potentially
enabling the addressed motor even when torque was read as off. Do not seed
arbitrary all-joint goals under a torque-off assumption. Check goal-versus-
present error first, restrict torque and goals to the intended motor, and
always disable and read back torque after a test.

### Folded-pose grasp approach check

Verified August 2, 2026 from an operator-confirmed safe folding pose. The
measured shoulder lift was `-104.703 deg`, outside the URDF's narrower
`-100 deg` generated-target limit, but this did not trigger the saved
wrist-camera contact boundary. The boundary requires all three contact
conditions above; the measured wrist roll was `-93.231 deg`, outside its
`+35.033..+151.604 deg` danger arc. Treat the URDF warning as a model/start-
pose mismatch, not evidence that this known physical fold or the localized
camera boundary is wrong.

A guarded wrist-flex-only curl from `+45.758 deg` to `+49.538 deg` completed
with maximum tracking error `0.744 deg`; the other five motors stayed
torque-off with no measured drift. It was mechanically safe but visually moved
the orange object farther from the jaw tips, so positive wrist curl is the
wrong approach direction from this pose.

A planned `2.073 mm` coordinated forward/down correction was then attempted at
`0.5 deg/s` with synchronized lift, elbow, and wrist goals, a nine-point FK
envelope, and exact torque checks. Both attempts aborted before useful motion
when the loaded shoulder's command lead reached `0.303 deg` and `0.359 deg`.
Do not widen that cancellation-sensitive lead limit: small joint errors in this
folded geometry can produce a much larger Cartesian error.

The safer wrist-only forward/up recovery was stopped first when live wrist lag
reached `0.361 deg` against its `0.35 deg` guard. One final quantization-bounded
retry used a `0.45 deg` cap, enough for one additional encoder step but not the
next; it also stopped at `0.455 deg`. Do not raise this cap again. Inspect the
wrist servo's dead zone, minimum startup force, operating mode, P coefficient,
and current/velocity response before another recovery attempt. The final
read-only pose remained unchanged at wrist flex `+49.538 deg`; its stale goal
was `0.527 deg` lower and must not be treated as a measured pose.

The final wrist image placed the orange object about `35--40` pixels ahead of,
rather than between, the jaw tips, so no gripper close or loaded pan test was
attempted. A read-only final health check confirmed all six torque registers
`0`, status `0`, current/load `0`, and temperatures `24--27 C`. Continue
autonomous grasp work only after establishing a camera-to-robot/table transform
and jaw/TCP geometry, or after a supervised visual alignment that clearly
places the object between the fingers.

## Official SO-ARM visualization files

Verified on July 21, 2026: `rerun-sdk 0.34.1` and `mujoco 3.10.0` are installed
in `.venv`. The official SO-ARM checkout provides two different model formats,
and they should be opened with different tools.

Use Rerun for the URDF model:

```bash
source .venv/bin/activate
rerun SO-ARM100/Simulation/SO101/so101_new_calib.urdf
```

Use MuJoCo for the MJCF scene:

```bash
source .venv/bin/activate
python -m mujoco.viewer --mjcf=SO-ARM100/Simulation/SO101/scene.xml
```

Do not try to open `scene.xml` in Rerun; it is a MuJoCo MJCF scene, not a URDF.
The scene includes `so101_new_calib.xml`, which in turn loads meshes from the
relative `assets/` directory. If the viewer reports that it cannot find the
scene, launch it from this workspace root or pass the full absolute path to
`SO-ARM100/Simulation/SO101/scene.xml`. A non-GUI MuJoCo load check from this
workspace succeeded with `6` positions, `6` velocities, `6` actuators, and `31`
geometries.

## Command order for a new kit

```text
find ports
→ assign motor IDs
→ assemble and wire arms
→ calibrate follower and leader
→ test teleoperation
→ find and test camera
→ record demonstrations
→ visualize/replay dataset
→ train and evaluate a policy
```

## Common SO-ARM parameters

These parameters appear in several commands.

| Parameter | Meaning |
| --- | --- |
| `--robot.type=so101_follower` | Select the SO-101 follower implementation. Use this for the powered arm that executes motion. |
| `--robot.port=PATH` | Serial port for the follower controller. |
| `--robot.id=NAME` | Stable logical name used to find the follower calibration file. Use the same value during calibration, teleoperation, recording, and replay. |
| `--robot.calibration_dir=PATH` | Optional custom calibration directory. Omit it to use the LeRobot/Hugging Face cache. |
| `--robot.disable_torque_on_disconnect=true\|false` | Whether LeRobot disables follower torque when disconnecting. The normal safe default is `true`. |
| `--robot.max_relative_target=VALUE` | Optional safety limit on how far a target may change in one command, in degrees. It can be one number for all motors or a dictionary of motor-specific limits. The default is no relative limit. |
| `--robot.use_degrees=true\|false` | Represent joint positions in degrees. SO-101 defaults to `true`; keep it consistent across calibration, datasets, and policies. |
| `--robot.cameras=DICT` | Dictionary of cameras attached to the follower observation. See the camera section below. |
| `--teleop.type=so101_leader` | Select the SO-101 leader as the teleoperator. |
| `--teleop.port=PATH` | Serial port for the leader controller. |
| `--teleop.id=NAME` | Stable logical name used to find the leader calibration file. |
| `--teleop.calibration_dir=PATH` | Optional custom leader calibration directory. |
| `--teleop.use_degrees=true\|false` | Represent leader positions in degrees. Keep it `true` for this setup. |
| `--config_path=PATH` | Load parameters from a Draccus configuration file instead of specifying everything on the command line. |

Boolean values are written explicitly, such as `--display_data=true` or `--dataset.push_to_hub=false`.

## 1. Find an arm's serial port

```bash
lerobot-find-port
```

The command has no useful configuration parameters. It lists serial ports, asks you to unplug one controller, compares the new list, and reports the removed port. Reconnect the controller afterward.

On this Mac, prefer `/dev/cu.usbmodem...` for outgoing serial communication. The matching `/dev/tty.usbmodem...` device is the dial-in form.

## 2. Assign motor IDs and baud rate

Only perform initial motor setup when IDs have not been assigned. Each factory-default servo has ID 1, so connect exactly one servo to the controller at each prompt.

Follower:

```bash
lerobot-setup-motors \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921
```

Leader:

```bash
lerobot-setup-motors \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.usbmodem5B3D0428551
```

Relevant parameters:

| Parameter | Required? | Meaning |
| --- | --- | --- |
| `--robot.type` or `--teleop.type` | Yes | Choose whether the connected controller belongs to the follower or leader. Supply exactly one side, not both. |
| `--robot.port` or `--teleop.port` | Yes | Controller serial device. |
| `--robot.id` or `--teleop.id` | No | Not needed for ID assignment; it only supplies a logical device name. |
| `--config_path` | No | Alternative configuration-file input. |

SO-ARM joint IDs:

| Joint | ID |
| --- | ---: |
| `shoulder_pan` / base | 1 |
| `shoulder_lift` | 2 |
| `elbow_flex` | 3 |
| `wrist_flex` | 4 |
| `wrist_roll` | 5 |
| `gripper` | 6 |

Power off before connecting or disconnecting any three-wire servo cable.

## 3. Calibrate the arms

Follower:

```bash
lerobot-calibrate \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921 \
  --robot.id=waveshare_follower
```

Leader:

```bash
lerobot-calibrate \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.usbmodem5B3D0428551 \
  --teleop.id=waveshare_leader
```

Relevant parameters:

| Parameter | Meaning |
| --- | --- |
| `--robot.type`, `--robot.port`, `--robot.id` | Calibrate the follower. |
| `--teleop.type`, `--teleop.port`, `--teleop.id` | Calibrate the leader. |
| `--*.calibration_dir=PATH` | Store/read calibration somewhere other than the default cache. |
| `--*.use_degrees=true` | Keep SO-101 position units in degrees. |

Choose exactly one device: `robot` or `teleop`. First place every joint near the midpoint of its safe mechanical range. After pressing Enter, move every requested joint through its entire safe range without forcing a hard stop.

Default calibration files are stored under:

```text
~/.cache/huggingface/lerobot/calibration/robots/
~/.cache/huggingface/lerobot/calibration/teleoperators/
```

The follower calibration was recovered from the servo registers on July 26,
2026, after the user cache disappeared. A durable project-local backup is:

```text
calibration/so_follower/waveshare_follower.json
```

Commands that accept `--robot.calibration_dir` can use the containing directory:

```bash
--robot.calibration_dir=calibration/so_follower
```

The restored default-cache copy and project backup were verified byte-for-byte
identical. Do not replace this file with another arm's calibration.

### Recovering a missing leader calibration file

Verified July 28, 2026 after `lerobot-teleoperate` reported a calibration
mismatch and entered the leader calibration prompt. The expected directory

```text
~/.cache/huggingface/lerobot/calibration/teleoperators/so_leader/
```

existed but contained no `waveshare_leader.json`. This is the missing-file
branch; `--fps=1000` did not cause the prompt because calibration is checked
before the teleoperation loop starts.

A low-level read-only bus connection recovered the complete calibration still
stored in the leader servos:

| Motor | ID | Homing offset | Range min | Range max |
| --- | ---: | ---: | ---: | ---: |
| `shoulder_pan` | 1 | -172 | 744 | 3436 |
| `shoulder_lift` | 2 | -1694 | 820 | 3260 |
| `elbow_flex` | 3 | -892 | 832 | 3033 |
| `wrist_flex` | 4 | -1678 | 938 | 3244 |
| `wrist_roll` | 5 | -1697 | 0 | 4095 |
| `gripper` | 6 | 1204 | 1280 | 2453 |

All six `Torque_Enable` registers were `0` before and after the read. The
diagnostic sent no calibration, target, configuration, or torque writes and
disconnected without changing torque state. These values were used to restore
the project-local leader calibration without repeating the physical
midpoint/range sweep:

```text
calibration/so_leader/waveshare_leader.json
```

The same verified file was restored to the default user cache so older commands
that omit `--teleop.calibration_dir` continue to work:

```text
~/.cache/huggingface/lerobot/calibration/teleoperators/so_leader/waveshare_leader.json
```

Both copies have SHA-256
`f33ebf0fa57ba65325c4761674799c324a461479c7fdcd2e61d65e2516ed39f4`,
and LeRobot loaded all six motors from the default path without opening a
serial connection.

Keep it separate from
`calibration/so_follower/waveshare_follower.json`. The leader file converts
leader servo registers into teleoperation actions. The follower file converts
follower registers into measured/commanded joint coordinates and is the only
motor-calibration file used by `so101_motion` and the hardware kinematics
scripts. Restoring the leader file therefore does not change the follower
joint convention, URDF, FK/IK results, or the follower-calibration hash bound
to the wrist-camera safety rule.

## 4. Teleoperate the follower with the leader

```bash
lerobot-teleoperate \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921 \
  --robot.id=waveshare_follower \
  --robot.calibration_dir=calibration/so_follower \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.usbmodem5B3D0428551 \
  --teleop.id=waveshare_leader \
  --teleop.calibration_dir=calibration/so_leader \
  --fps=60 \
  --display_data=false
```

Stop safely with `Ctrl+C`.

Teleoperation parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--fps=N` | `60` | Maximum control-loop frequency. It does not guarantee the requested rate if servo communication takes longer. |
| `--teleop_time_s=SECONDS` | unlimited | Stop automatically after this duration. Omit it to run until `Ctrl+C`. |
| `--display_data=true\|false` | `false` | Show camera images, joint observations, and actions in a visualization backend. Displaying data adds load. |
| `--display_mode=rerun\|foxglove` | `rerun` | Visualization backend used when display is enabled. |
| `--display_ip=ADDRESS` | local/default | Remote Rerun target, or Foxglove bind interface. Use `127.0.0.1` for local-only and `0.0.0.0` only when other machines must connect. |
| `--display_port=PORT` | backend default | Remote Rerun or Foxglove WebSocket port. |
| `--display_compressed_images=true\|false` | `false` | Send JPEG-compressed images to the viewer to reduce network bandwidth and increase encoding work. |
| Common `--robot.*` parameters | varies | Follower identity, port, safety, calibration, and camera configuration. |
| Common `--teleop.*` parameters | varies | Leader identity, port, and calibration configuration. |

To test a higher control frequency, raise it gradually:

```bash
--fps=75
```

Stability is more important than the requested value. `Incorrect status packet` and `There is no status packet` indicate a servo-bus/USB/power communication problem and may become more frequent at higher rates.

## 5. Discover cameras

```bash
lerobot-find-cameras opencv \
  --record-time-s 6 \
  --output-dir outputs/captured_images
```

Parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| positional `opencv` | all supported types | Search OpenCV/USB cameras. `realsense` selects RealSense cameras. Omitting the value checks every supported type. |
| `--record-time-s=SECONDS` | `6` | How long to attempt capturing frames from each detected camera. |
| `--output-dir=PATH` | `outputs/captured_images` | Directory where test images are saved. |

macOS must grant Camera access to the Terminal application under **System
Settings > Privacy & Security > Camera**. Identify the global camera as
`Arducam-5648-5MP-S-HDR` (`SN0001`) and the wrist camera as `USB Camera`
(`CN02KX4NLG0004ABK00`). Camera indices can change after rebooting or
reconnecting devices and must not be saved as hardware identities.

## 6. Configure the wrist camera in LeRobot

After `lerobot-find-cameras opencv` reports the current index associated with
the named wrist device `USB Camera` (`CN02KX4NLG0004ABK00`), use a camera
dictionary. Replace `<WRIST_CAMERA_INDEX>` only for that run:

```bash
--robot.cameras='{wrist: {type: opencv, index_or_path: <WRIST_CAMERA_INDEX>, width: 640, height: 480, fps: 30, fourcc: MJPG, backend: 1200}}'
```

OpenCV camera parameters:

| Key | Meaning |
| --- | --- |
| dictionary key `wrist` | Name stored in observations and datasets. Keep it consistent between recording and policy use. |
| `type: opencv` | Use LeRobot's OpenCV camera implementation. |
| `index_or_path` | Integer camera index, or a video-file path. |
| `width` | Requested image width. The camera may fall back if unsupported. |
| `height` | Requested image height. |
| `fps` | Requested camera frame rate. This is separate from teleoperation/dataset FPS. |
| `color_mode` | `rgb` or `bgr`; default is `rgb`. |
| `rotation` | `0`, `90`, `180`, or `-90` degrees. Default is `0`. |
| `warmup_s` | Seconds to read/discard frames while the camera stabilizes; default is `1`. |
| `fourcc` | Optional four-character capture format such as `MJPG` or `YUYV`. `MJPG` can reduce USB bandwidth at high resolution. |
| `backend` | OpenCV backend number. `1200` is AVFoundation on macOS; `0` lets OpenCV choose. |

Teleoperate with the wrist camera:

```bash
lerobot-teleoperate \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921 \
  --robot.id=waveshare_follower \
  --robot.cameras='{wrist: {type: opencv, index_or_path: <WRIST_CAMERA_INDEX>, width: 640, height: 480, fps: 30, fourcc: MJPG, backend: 1200}}' \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.usbmodem5B3D0428551 \
  --teleop.id=waveshare_leader \
  --fps=30 \
  --display_data=true
```

## 7. Local browser camera streams

Updated July 28, 2026: `stream_camera.py` identifies both USB cameras by their
AVFoundation device names on every launch and shows them side by side. It does
not save or assume a numeric index mapping. The global camera uses `1280x720`;
the wrist camera uses `640x480`, which is its verified near-30-fps profile:

```bash
.venv/bin/python stream_camera.py \
  --camera "Arducam-5648-5MP-S-HDR" "USB Camera" \
  --resolution 1280x720 640x480 \
  --fps 30 \
  --quality 70 \
  --port 8000
```

Open <http://127.0.0.1:8000> and stop with `Ctrl+C`.

The same `--camera` option accepts both forms:

```bash
# Stable name form (recommended):
python stream_camera.py \
  --camera "Arducam-5648-5MP-S-HDR" "USB Camera"

# Temporary index form (manual fallback; these numbers can change):
python stream_camera.py \
  --camera 1 0 \
  --label "Global camera — Arducam-5648-5MP-S-HDR" \
  --label "Wrist camera — USB Camera"
```

Parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--camera DEVICE ...` | `Arducam-5648-5MP-S-HDR USB Camera` | One or more quoted AVFoundation device names, temporary numeric OpenCV indices, or a mixture of both. `USB Camera` and its observed Chinese AVFoundation name `USB相机` are aliases for the wrist device. Named devices receive stable role labels; bare indices do not. |
| `--ffmpeg=PATH` | `ffmpeg` | FFmpeg executable used to enumerate and capture name-selected AVFoundation devices. |
| `--label=TEXT` | automatic | Optional display label. Repeat exactly once per selected camera. |
| `--resolution WIDTHxHEIGHT ...` | role-based | One resolution applies to every camera; one value per selected camera applies profiles in selector order. Named defaults are global `1280x720` and wrist `640x480`; numeric/unknown devices default to `1280x720`. |
| `--width=N`, `--height=N` | unset | Backward-compatible shared resolution. Supply both; they apply to every selected camera and cannot be combined with `--resolution`. |
| `--fps=N` | `30` | Requested capture frame rate. |
| `--quality=20..95` | `70` | JPEG quality for browser streaming. Lower values reduce encoding/network load without changing resolution. |
| `--port=N` | `8000` | Local HTTP port. |

In the default name-based mode, FFmpeg opens the AVFoundation device names
directly; it does not pass FFmpeg's indices into OpenCV. The combined page is
`/`, slot `0` is the named global Arducam, and slot `1` is the named wrist
camera. Individual streams are `/stream/0.mjpg` and `/stream/1.mjpg`;
snapshots are `/snapshot/0.jpg` and `/snapshot/1.jpg`. The original
`/stream.mjpg` and `/snapshot.jpg` URLs still point to the first camera.
Numeric selectors use the separate OpenCV fallback. Do not open either camera
simultaneously in this script and LeRobot unless the macOS camera backend
supports sharing it.

This separation fixes a July 28 failure where FFmpeg successfully resolved the
names but the resulting numbers were opened through OpenCV: the HTTP server
listened on port `8000`, yet both request threads failed with `Camera opened
but did not return a frame`. FFmpeg and OpenCV camera indices must not be
treated as interchangeable. The current script waits up to eight seconds for
the first frame from each camera before starting the HTTP server and reports
the specific device and FFmpeg error if startup fails.

### Wrist-camera delay diagnosis

A live July 28 check measured the two simultaneous `1280x720`, requested-30-fps
browser streams. The global Arducam delivered approximately 17 frames/s, while
the wrist `USB Camera` delivered approximately 10 frames/s. Both snapshot URLs
returned the latest buffered frame in approximately 1 ms, and the two capture
processes used only about 12% and 9% CPU. This makes HTTP response time and CPU
saturation unlikely to be the primary cause of the wrist-specific delay.

The wrist camera negotiated USB 2.0 high speed (480 Mb/s). A high-resolution
raw or inefficiently negotiated capture profile can approach that link's
practical bandwidth, especially while two cameras are active. Long automatic
exposure in the darker wrist view can also lower the camera's effective frame
rate. AVFoundation/browser buffering may add latency, but this server keeps
only the newest completed JPEG and does not maintain an application-level
frame queue.

A follow-up restarted both cameras at `640x480`, a practical capture resolution
for robotics/AI pipelines before model-specific resizing. In a 150-frame wall
clock measurement, the wrist stream completed in `5.04 s`, or approximately
`29.8` frames/s. This is nearly three times its `1280x720` rate and effectively
meets the requested 30 fps. The global stream remained around 17 frames/s
(`150` frames in `8.84 s`). The resolution-dependent wrist improvement strongly
implicates its high-resolution USB/capture profile rather than the HTTP server,
CPU, teleoperation, calibration, or kinematics.

The per-camera-resolution update was then verified with the global camera at
`1280x720` and the wrist camera at `640x480`. Snapshot dimensions matched those
profiles exactly. The global stream delivered 60 frames in `3.56 s`
(approximately `16.9` fps), while the wrist stream delivered 90 frames in
`3.04 s` (approximately `29.6` fps). This mixed profile is now the named-camera
default and the recommended direct-run configuration.

The global-camera limit was isolated separately. Running the Arducam alone at
`640x480` still took `8.83 s` for 150 served frames, so the wrist camera and
dual-stream resource sharing were not responsible. A direct FFmpeg capture
that bypassed `stream_camera.py`, JPEG encoding, HTTP, and the browser reported
the AVFoundation input itself as exactly `17.08 fps`. AVFoundation rejected its
default `yuv420p` request and selected the camera's supported raw `UYVY422`
format. Explicitly selecting the lower-bandwidth supported `NV12` format still
reported exactly `17.08 fps`.

Therefore changing server code or output resolution cannot make this current
Arducam/AVFoundation mode produce 30 unique frames per second. The remaining
source-side explanation is its automatic HDR/exposure timing, which is not
exposed through FFmpeg. macOS reports this Arducam as a USB 2.0 device at high
speed (`480 Mb/s`), and its USB descriptor is version 2.00. A USB 3 host port
can avoid hub contention but cannot make this camera enumerate as SuperSpeed.

To improve the Arducam rate, change the camera's source mode rather than the
MJPEG server:

1. Increase scene lighting, then remeasure. For a true 30 fps source, exposure
   must fit comfortably inside the 33.3 ms frame period.
2. Query the camera's standard UVC controls before changing them. A shorter
   manual exposure can force 30 fps, but it must be paired with enough physical
   lighting and a visually verified gain setting; digital brightness/gamma is
   not a substitute for captured signal.
3. If AVFoundation still reports approximately `17 fps` in a usable image,
   request the correct non-HDR
   30-fps UVC profile or firmware from the camera vendor. The local FFmpeg
   backend cannot force frames the device does not expose.

#### Apply the indoor 30-fps UVC profile

The project-local `uvc-util/` checkout exposes the Arducam's UVC controls on
macOS. Its built executable is `uvc-util/src/uvc-util`. For the tested indoor
near-30-fps profile, stop the browser stream, apply the controls, then restart
the stream:

```bash
uvc-util/src/uvc-util \
  -V 0x0c40:0x0454 \
  -s auto-exposure-mode=1 \
  -s exposure-time-abs=1500 \
  -s gain=100
```

The profile was tested at `640x480`. `exposure-time-abs=2000` is a brighter
static-scene alternative, but it was not motion validated and can add blur.
After a camera reconnect, read back and reapply these controls because UVC
state is not a durable firmware setting.

On the current Linux follower host, use the installed `cameractrls` script
outside snap confinement so it can open the stable by-id path. The Linux V4L2
names corresponding to the same profile are:

```bash
python3 /snap/cameractrls/current/usr/bin/cameractrls.py \
  -d /dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam-5648-5MP-S-HDR_SN0001-video-index0 \
  -c auto_exposure=manual_mode,exposure_time_absolute=1500,exposure_dynamic_framerate=0,gain=100
```

Verified September 3, 2026: readback returned manual exposure, raw exposure
`1500`, dynamic frame rate `0`, and gain `100`. With both cameras requested as
640x480 MJPEG at 30 FPS, each delivered `149` frames in `5.00 s` concurrently.
The captured global frame had mean grayscale `34.21`, `62.53%` of pixels below
16, and `2.97%` above 245: the illuminated task region was visible, but the
unlit background remained dark and the direct lamp created a clipped hotspot.
This is the documented low-light/high-rate profile, not a general image-quality
claim. Reapply and visually check it after reconnecting the camera.

A later September 3 live recheck under the then-current scene lighting retained
this profile rather than switching back to daylight automatic mode. A fresh
640x480 frame had mean grayscale `71.64`, center-region mean `78.36`, `20.62%`
of full-frame pixels below 16, and only `0.02%` above 245. The work surface and
task objects were visible without meaningful highlight clipping; the remaining
deep shadows were primarily outside the task area. Readback still matched
manual exposure, raw exposure `1500`, dynamic frame rate `0`, gain `100`,
brightness `0`, contrast `32`, saturation `64`, gamma `100`, automatic white
balance, autofocus, and backlight compensation `1`.

Later that day, at the operator's request, the global camera was restored to
automatic/daylight exposure. Current verified readback is aperture-priority
automatic exposure, dynamic frame rate `1`, gain `0`, backlight compensation
`1`, automatic white balance, autofocus, brightness `0`, contrast `32`,
saturation `64`, and gamma `100`. The inactive manual-exposure register still
reports `1500`; it is not the active exposure target while automatic mode is
selected. At 640x480 MJPEG, the automatic stream delivered `86` frames in
`5.00 s` (about 17 FPS). A fresh frame had mean grayscale `104.07`, center mean
`103.36`, `1.76%` of pixels below 16, and none above 245. This automatic
profile is the current live state and provides the better-balanced image; use
the manual low-light profile above only when near-30-FPS capture is more
important than shadow detail.

The Linux `exposure_dynamic_framerate=0` constant-rate request was then tested
while retaining automatic exposure and gain `0`. The camera accepted and read
back the control, but still delivered `86` frames in `5.00 s` (about 17 FPS) at
640x480 MJPEG. The test frame had mean grayscale `107.03`, `6.02%` below 16,
and no pixels above 245, so it also crushed more shadows than the dynamic-auto
profile. Dynamic frame rate `1` was restored. On this firmware there is no
verified automatic-exposure setting that delivers 30 unique FPS; use the
manual profile, add substantially more diffuse light and remeasure, or replace
the camera/firmware when both automatic exposure and 30 FPS are mandatory.

After the scene was changed to use a bright, concentrated task light, the
operator requested manual exposure again. The former low-light `1500/100`
exposure/gain profile still delivered 30 FPS but clipped `53.92%` of the center
region. Successive bright-scene trials at `1250/50`, `1000/25`, and `750/0`
also clipped `34.29%`, `23.64%`, and `6.21%` of the center, respectively. The
current selected manual profile is raw exposure `500`, gain `0`, dynamic frame
rate `0`, with the existing backlight/color/white-balance/focus controls left
unchanged. It delivered `149` frames in `5.00 s` at 640x480 MJPEG. The frame
had mean grayscale `39.53`, center mean `75.75`, `54.44%` below 16, `0.62%`
above 245, and `2.47%` center highlight clipping. This preserves the lit task
objects and 30 FPS but leaves the background dark; use diffuse lighting or
return to automatic exposure when full-scene visibility matters more.

After the concentrated task light was removed or substantially reduced, the
`500/0` bright-scene profile became unusably dark (mean grayscale `9.89`,
`73.41%` below 16). At the operator's request, the current global-camera state
was restored to the manual low-light profile: raw exposure `1500`, gain `100`,
and dynamic frame rate `0`. Readback matched, and 640x480 MJPEG delivered `149`
frames in `5.00 s`. The fresh frame had mean grayscale `105.59`, center mean
`123.77`, `12.89%` below 16, `5.31%` above 245, and `5.86%` center highlight
clipping. The task objects are clearly visible; some white-surface detail is
clipped. This `1500/100` profile is the current live setting.

#### Restore global-camera automatic exposure

Verified August 4, 2026: the global Arducam is UVC `0x0c40:0x0454`.
`auto-exposure-mode` was read as manual value `1`, set to the device's default
automatic value `8`, and read back as `8`:

```bash
uvc-util/src/uvc-util \
  -V 0x0c40:0x0454 \
  -s auto-exposure-mode=8

uvc-util/src/uvc-util \
  -V 0x0c40:0x0454 \
  -g auto-exposure-mode
```

The verified readback was `auto-exposure-mode = 8`.

To restore the complete sunlight/cross-camera profile rather than exposure
mode alone, stop any process that has the Arducam open and apply:

```bash
uvc-util/src/uvc-util \
  -V 0x0c40:0x0454 \
  -s auto-exposure-mode=8 \
  -s auto-exposure-priority=1 \
  -s gain=0 \
  -s saturation=64 \
  -s contrast=32 \
  -s brightness=0 \
  -s gamma=100 \
  -s backlight-compensation=1 \
  -s auto-white-balance-temp=1 \
  -s auto-focus=1
```

An August 4 restore read back those exact static values. Its instantaneous
automatic values were exposure `2000`, white balance `4600 K`, and focus
`570`. Do not force those three values to the older sunlight sample values:
automatic exposure, white balance, and focus are expected to adapt to the live
scene. Gain remained fixed at `0`.

Lower resolution, JPEG quality, or browser changes cannot increase unique
global-camera frames in the currently negotiated mode. Until its source mode
is changed, use a 15 fps synchronized AI/dataset rate when both camera streams
must provide a new image every sample, or allow the 30 fps wrist stream and
resample the approximately 17 fps global stream explicitly.

An additional native AVFoundation experiment confirmed the limit. The camera
advertises fixed 30-fps formats from `96x96` through `2592x1944`, and its active
frame-duration properties report 30 fps. FFmpeg opens it with exposure mode
locked; switching that device to supported continuous automatic exposure was
immediately reset by FFmpeg and did not change the served rate. A separate
native capture session then bypassed FFmpeg entirely, selected the exact
advertised frame duration, enabled continuous exposure, and discarded late
frames:

| Native mode | Advertised | Measured unique-frame rate |
| --- | ---: | ---: |
| `640x480` NV12 | 30 fps | `16.991` fps |
| `320x240` YUYV | 30 fps | `16.991` fps |

This rules out the local server, browser, FFmpeg setup, resolution, pixel
format, dual-camera sharing, and standard AVFoundation automatic exposure mode
as ways to reach 30 unique global frames. Do not claim 30 fps merely from the
advertised format table; verify delivered sample timestamps.

### August 1 live FPS and UVC-control recheck

Both SO-ARM cameras were present under their stable USB identities. Direct
AVFoundation measurements at requested 30 fps delivered `297` wrist frames in
`10.00 s` at `640x480` (approximately `29.7 fps`) and `171` Arducam frames in
`10.01 s` at `640x480` (approximately `17.1 fps`). Explicit Arducam `NV12`
delivered `169` frames in `10.01 s`, so lower transport bandwidth did not fix
automatic mode. With both named streams active at global `1280x720` and wrist
`640x480`, the HTTP routes delivered `180` global frames in `10.72 s`
(approximately `16.8 fps`) and `300` wrist frames in `10.28 s`
(approximately `29.2 fps`, including connection startup).

A read-only UVC audit of Arducam USB `0c40:0454` found standard exposure,
gain, brightness, gamma, and backlight controls. The original usable state was
recorded as backlight `1`, automatic exposure mode `8`, exposure priority `1`,
exposure time `157`, gain `0`, brightness `0`, and gamma `100`.

- Backlight `0` and constant-frame-rate exposure priority `0` each remained at
  approximately 17 fps.
- Manual exposure mode `1` with exposure `100` (10 ms) produced a true
  approximately 30-fps source: `294` frames in `9.99 s`, with FFmpeg reporting
  `29.92 tbr`.
- That 10 ms image was nearly black under the observed room lighting (mean
  grayscale `0.14`, versus `98.81` in the usable automatic image). Even the
  33 ms frame-period limit with maximum reported gain reached mean `4.88`.
  Digital brightness/gamma could raise the mean but produced flat or severely
  posterized images unsuitable for training data.

A follow-up `640x480` sweep under the same room lighting kept brightness and
gamma at their defaults and used the maximum reported UVC gain of `100` for
each manual profile:

| Exposure profile | Delivered rate | Mean grayscale | Pixels below grayscale 16 |
| --- | ---: | ---: | ---: |
| Automatic mode `8` | `17.00 fps` | `101.40` | `2.77%` |
| Manual `20 ms` | `29.83 fps` | `2.66` | `100.00%` |
| Manual `25 ms` | `29.67 fps` | `5.89` | `95.99%` |
| Manual `30 ms` | `29.83 fps` | `5.64` | `96.93%` |
| Manual `33 ms` | `29.17 fps` | `5.70` | `96.49%` |

This narrow sweep initially showed that manual values conventionally
corresponding to 20 through 33 ms could sustain nearly 30 fps but produced an
effectively black image. A later extended sweep, documented below, found that
this camera's UVC exposure control behaves nonlinearly and cannot safely be
interpreted as a calibrated physical shutter time.

An August 2 gain-response sweep checked whether the manual-mode failure was
simply an ISO/gain setting problem. At fixed `640x480`, 30 ms exposure,
default brightness/gamma, and unchanged scene lighting, every requested UVC
gain value was accepted and read back correctly:

| Manual UVC gain | Mean grayscale | Pixels below grayscale 16 |
| ---: | ---: | ---: |
| `0` | `2.51` | `100.00%` |
| `25` | `3.56` | `99.95%` |
| `50` | `4.46` | `98.54%` |
| `75` | `5.58` | `89.70%` |
| `100` (reported maximum) | `6.51` | `80.59%` |
| Automatic baseline | `90.99` | `7.29%` |

The monotonic response proves that the exposed UVC gain control works, but its
full range is insufficient to reproduce the usable automatic image inside a
30 ms exposure. macOS AVFoundation does not expose calibrated ISO or exposure
duration properties for this external camera; the available control is the
device-specific UVC gain value, not a comparable photographic ISO number.

An extended August 2 sweep then tested higher values at `640x480`, manual mode
`1`, maximum gain `100`, and default brightness/gamma. Each sustained rate
used 120 source timestamps; all 120 frame buffers had distinct hashes. Image
statistics came from a representative final frame under unchanged lighting:

| `exposure-time-abs` | Conventional label | Delivered | Mean gray | Pixels below 16 |
| ---: | ---: | ---: | ---: | ---: |
| automatic baseline | not exposed | `17.08 fps` | `96.15` | `3.89%` |
| `1000` | 100 ms | `29.92 fps` | `49.31` | `32.05%` |
| `1250` | 125 ms | `29.58 fps` | `61.44` | `23.90%` |
| `1500` | 150 ms | `29.34 fps` | `77.79` | `21.60%` |
| `1750` | 175 ms | `29.58 fps` | `86.65` | `16.59%` |
| `2000` | 200 ms | `29.75 fps` | `98.74` | `12.84%` |
| `2500` | 250 ms | `29.75 fps` | `116.12` | `9.04%` |
| `3000` | 300 ms | `17.08 fps` | `132.80` | `7.32%` |

Control value `1500` is the shortest visually usable tested setting and keeps
the image below clipping; `1750` is a brighter static-scene alternative, while
`2000` most closely matches the automatic baseline's mean brightness. Prefer
`1500` as the current balance because unnecessary integration can increase
motion blur.

The August 2 loaded-object pan test then validated value `1500` with deliberate
motion. The profile remained `640x480`, manual mode `1`, gain `100`, brightness
`0`, and gamma `100`. Frame counts use decoded MJPEG frames and container
duration. Duplicate checks compared every adjacent decoded frame; a near
duplicate means mean absolute grayscale difference below `0.10`. Motion
sharpness compares the median local Laplacian score around the tracked orange
object with the same score in static frames:

| Pan test | Global frames / duration | Counted rate | Exact or near-duplicate pairs | Orange detected | Moving/static sharpness |
| --- | ---: | ---: | ---: | ---: | ---: |
| completed `5 deg/s` | `564 / 19.073 s` | `29.57 fps` | `0 / 0` | `100%` | `0.914` |
| completed `10 deg/s` | `441 / 14.891 s` | `29.61 fps` | `0 / 0` | `100%` | `0.874` |
| aborted `12 deg/s` | `313 / 10.492 s` | `29.83 fps` | `0 / 0` | `100%` | `0.738` |

Orange-boundary gradient ratios were `0.995`, `0.975`, and `0.914`,
respectively. The `5` and `10 deg/s` runs therefore delivered fresh near-30-fps
motion with modest blur under the observed lighting; the object stayed held
and trackable throughout. At `12 deg/s`, the camera still delivered fresh
frames, but blur was substantially larger and the arm's tracking guard stopped
the motion. Values `1750` and `2000` remain brighter static-scene alternatives,
not motion-validated defaults, and may blur more.

The apparently impossible combination of a conventional 100--250 ms exposure
label and approximately 30 delivered fps shows that this firmware does not map
the standard UVC value cleanly to physical integration time. Reproduce the raw
control value, not an assumed shutter duration. The rate transition at `3000`
is also non-monotonic relative to the earlier 33 ms check and should be treated
as firmware behavior, not camera-exposure physics.

All controls from all four test rounds were restored and read back at their
original values. The practical choices are now global automatic exposure at
approximately 17 fps, or the motion-validated manual profile
`auto-exposure-mode=1`, `exposure-time-abs=1500`, and `gain=100` at
approximately 29.6 fps for the tested `5` and `10 deg/s` pan motions. For
motions outside this tested envelope, repeat the moving-target check. Otherwise
use a 15-fps synchronized dataset rate, explicitly resample the global stream,
obtain a supported non-HDR firmware/profile, add more diffuse lighting, or
replace the global camera.

### August 3 manual high-resolution stream check

With the indoor manual profile still applied (`auto-exposure-mode=1`,
`exposure-time-abs=1500`, `gain=100`), the named browser stream delivered
`300` global frames at `1280x720` in `10.041 s` (`29.778 fps`). There were
`298/300` exact-distinct decoded frames. This is a delivered-stream check, not
a moving-target sharpness validation; the existing motion validation remains
the `640x480` manual profile above. The stream was then restored to
`640x480`, and the UVC control readback remained `1`, `1500`, and `100`.

### August 2 color-profile comparison

A later motion-free color sweep queried the Arducam controls before changing
them. Saturation spans `0..128` with default `64`; contrast spans `0..64` with
default `32`; white-balance temperature spans `2800..6500 K` with automatic
white balance enabled. A first screening round was excluded from matched image
ranking because a hand entered the view and the orange object was moved. Its
control readbacks and source-rate checks remained usable. Later comparisons
used the unchanged tabletop scene and rejected visibly disturbed captures.

Raising contrast to `36` or `40` made the manual image look punchier but
increased hard shadow loss, so keep contrast at `32`. Fixed white-balance tests
from `3800` through `6200 K` introduced progressively stronger green casts;
leave automatic white balance enabled. The most useful verified profiles were:

| Profile | Fresh source rate | Full-frame luma / saturation | Hard shadow clipping | Result |
| --- | ---: | ---: | ---: | --- |
| Automatic, saturation `80`, contrast `32` | `17.11 fps` | luma about `95--98`, saturation about `66--71` | `0.19--0.71%` | Best overall image quality; selected balance |
| Manual raw exposure `1750`, gain `100`, saturation `96` | `29.55 fps` in one 120-frame run | luma `97.0`, saturation `55.6` | `4.87%` | Brighter than the old manual profile, but still muted and not motion validated |
| Manual raw exposure `1750`, gain `100`, saturation `112`, auto WB | `29.21`, `29.21`, `29.70 fps` in three 300-frame runs | luma `94.7--97.5`, saturation `66.0--66.6` | `4.81--5.11%` | Best manual color, but median rate misses the `29.5 fps` gate and hue remains shifted |
| Automatic, saturation `96`, contrast `32` | `17.11 fps` | luma `98.2`, saturation `76.5` | `0.24%` | Vivid display option; green reference reached saturation `224/255`, so not the training default |

All decoded frames in the listed runs were unique with no exact or
near-duplicate pairs. Manual raw exposure `2000` with saturation `96` fell to
`29.06 fps`; saturation `128` also produced only `28.21 fps` in its screening
run and did not correct the hue. Therefore color controls can improve the
near-30 profile, but they do not make it image-quality equivalent to automatic
mode under the observed lighting. Prefer automatic saturation `80` for
training data when approximately `17 fps` is acceptable. Retain the earlier
raw-`1500` manual profile as the only motion-validated near-30 option; the
newer raw-`1750` color candidates still need a supervised moving-target test.

After that profile comparison, the camera was left at automatic mode `8`,
exposure readback `157`, gain `0`, saturation `80`, contrast `32`, brightness
`0`, gamma `100`, and automatic white balance enabled. A 180-frame capture
delivered `17.108 fps`, and opening the stream did not reset those readbacks.
Recheck and reapply the profile after reconnecting the camera because UVC state
is not a durable firmware setting.

### Global-to-wrist color match

A later August 2 sweep kept the wrist camera unchanged and compared the same
orange target plus neutral tabletop regions in both views. For the global
Arducam, saturation `64` and gamma `100` gave the closest tested match; keep
automatic exposure mode `8`, exposure readback `157`, gain `0`, contrast `32`,
brightness `0`, automatic white balance enabled, and white-balance readback
`4600 K`. This supersedes saturation `80` when cross-camera color consistency
is more important than a more vivid global-only image.

The selected validation contained `120/120` unique global frames and `60/60`
unique wrist frames. Global receipt rate was `18.66 fps` with a `58.89 ms`
median source interval; wrist median interval was `34.34 ms`, approximately
`29.1 fps`. On the selected regions, orange `Delta E76` was `4.12`, neutral
chroma difference was `2.83`, and neutral luma difference was `23`. These are
scene-specific matching measurements, not a calibrated color transform. The
global saturation reduction from `80` to `64` is therefore an intentional
match to the wrist camera; use the earlier saturation-`80` automatic profile
when a slightly richer standalone global image is preferred.

### Direct-flashlight high-FPS check

Verified August 2, 2026 with a bright handheld flashlight aimed at the task
field. The wrist camera was not reconfigured. In two simultaneous 240-frame
runs it delivered `29.64` and `29.76 fps`; every frame hash was unique, median
source interval was `33 ms`, median highlight clipping was `0%`, and the image
was bright and detailed. The wrist camera therefore remains suitable for
near-30-fps capture under this light.

The global Arducam's automatic mode remained `16.83--17.11 fps` despite the
extra light. Manual raw exposure `1250`, gain `50`, saturation `64`, gamma
`100`, contrast `32`, and automatic white balance delivered `240/240` unique
frames at `29.184 fps` while both cameras ran. Its median source interval was
`33.567 ms`, p95 was `34.237 ms`, and two intervals exceeded `66.7 ms`. The
task-region mean luma was `110.94` and highlight clipping was only `0.0016%`,
but `10.92%` of that region remained below luma `16` because the direct beam
created hard shadows. Fixed-patch luma varied by `14.19` levels between p05 and
p95.

Raw exposure `1500`, gain `50` produced a brighter task region with mean luma
`123.52` and only `8.24%` below luma `16`, but sustained just `28.829 fps` in
the simultaneous run. It also retained `240/240` unique frames and negligible
highlight clipping. Higher gain caused a bright hotspot: at raw `1500`, gain
`100`, task-region highlight clipping reached `12.59%` in screening.

Neither fast manual profile preserved the earlier numerical cross-camera color
match. The orange target differed from the wrist view by `Delta E76 44.83` at
raw `1250`/gain `50` and `46.02` at raw `1500`/gain `50`. Sweeping global
saturation through its maximum `128` and hue from `0` to `-8` improved the best
orange difference only to `34.71`. These measurements compare different views,
surface angles, and illumination regions rather than a shared calibrated color
chart, so they overstate the practical visual difference. After reviewing the
paired images, the operator judged raw `1250`/gain `50` versus the unchanged
wrist camera usable for this task. Classify it as an operator-accepted visual
match, not a colorimetric calibration.

Conclusion: the flashlight proves that the global camera can deliver fresh
near-30-fps frames with useful central brightness, while the wrist camera can
do so cleanly. Raw `1250`/gain `50` is the current usable manual high-FPS
profile based on the operator's paired-image review. The direct beam still
creates harder shadows and more temporal illumination variation than the
automatic profile; a broad diffused lamp or bounced flashlight should improve
those properties. All tested controls were restored afterward, so this manual
profile is documented but not currently active. The global camera was left on
the established automatic saturation-`64` profile and the wrist controls
remained unchanged.

### Sunlight dual-camera validation

Verified August 2, 2026 in the current daytime sunlight, without the direct
flashlight. No camera control changes were required. The global Arducam stayed
on automatic exposure mode `8`, exposure readback `157`, gain `0`, saturation
`64`, gamma `100`, contrast `32`, and automatic white balance. The wrist camera
also retained its existing automatic profile.

Short global automatic checks delivered `29.298` and `29.296 fps`, rather than
the approximately `17 fps` observed under the earlier indoor lighting. A
repeated simultaneous 300-frame validation then measured:

| Camera | Source rate | Unique frames | Median / p95 interval | Gaps over 66.7 ms | Exact / near duplicates |
| --- | ---: | ---: | ---: | ---: | ---: |
| Global automatic | `29.499 fps` | `300/300` | `33.567 / 33.703 ms` | `2` | `0 / 0` |
| Wrist automatic | `29.910 fps` | `300/300` | `33.000 / 34.000 ms` | `1` | `0 / 0` |

The global task region had mean luma `128.47`, only `0.47%` of pixels below
luma `16`, `0.0145%` hard-shadow clipping, and `0%` highlight clipping. Its
fixed-patch p05-to-p95 variation was `1.97` luma levels. The wrist image had
mean luma `147.99`, `2.21%` below luma `16`, `0%` highlight clipping, and
fixed-patch variation `0.81`. The scene-specific orange `Delta E76` between
views was `11.58`; as with the flashlight comparison, this is not a calibrated
chart measurement.

Manual sunlight candidates from raw exposure `500` through `1500` also
delivered fresh near-30-fps frames, but none justified replacing automatic
mode. Lower settings were darker, while raw `1500`/gain `50` raised task-region
highlight clipping to `1.47%`. Automatic mode provided the best verified
daylight balance of rate, brightness, clipping, and operational simplicity.

The final readback confirmed all static controls were unchanged. Only the
global `focus-abs` readback moved while `auto-focus=1`, which is expected
autofocus operation rather than a configuration change. Treat this as a
daylight-condition profile: clouds, blinds, time of day, or moving the table
can lengthen automatic exposure and return the global camera toward `17 fps`,
so recheck source timestamps when illumination changes materially.

Use the verified lower-latency dual stream:

```bash
.venv/bin/python stream_camera.py \
  --camera "Arducam-5648-5MP-S-HDR" "USB Camera" \
  --width 640 \
  --height 480 \
  --fps 30 \
  --quality 70 \
  --port 8000
```

Do not assume the script remains running after a measurement; check port 8000
and restart it explicitly when needed. If visual delay remains despite the
measured 30 fps, repeat under brighter lighting to separate automatic-exposure
lag from browser display latency.

After a later Arducam reconnect, macOS changed its USB location from
`0x22100000` to `0x21300000` while the original server and AVFoundation handle
remained open. The wrist stream continued near 28 fps, but the stale global
capture stopped delivering enough frames to finish a 90-frame check. Restarting
`stream_camera.py` reopened the named Arducam and restored approximately
`16.8` fps (`60` frames in `3.57 s`); the wrist camera delivered approximately
`29.1` fps (`60` frames in `2.06 s`). Restart the stream after unplugging or
reconnecting either camera even though its stable product name has not changed.

## 8. Record a demonstration dataset

Install `lerobot[core_scripts,feetech]` first. Replace `<HF_USER>` and
`<WRIST_CAMERA_INDEX>`:

```bash
lerobot-record \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921 \
  --robot.id=waveshare_follower \
  --robot.cameras='{wrist: {type: opencv, index_or_path: <WRIST_CAMERA_INDEX>, width: 640, height: 480, fps: 30, fourcc: MJPG, backend: 1200}}' \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.usbmodem5B3D0428551 \
  --teleop.id=waveshare_leader \
  --dataset.repo_id=<HF_USER>/so101_wrist_task \
  --dataset.single_task="Pick up the object and place it in the target" \
  --dataset.fps=30 \
  --dataset.episode_time_s=60 \
  --dataset.reset_time_s=30 \
  --dataset.num_episodes=50 \
  --dataset.push_to_hub=false \
  --dataset.streaming_encoding=true \
  --display_data=true
```

Record-level parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--display_data` | `false` | Display observations/actions while recording. |
| `--display_mode` | `rerun` | `rerun` or `foxglove`. |
| `--display_ip` | local/default | Remote target or server bind address. |
| `--display_port` | backend default | Visualization port. |
| `--display_compressed_images` | `false` | Compress images sent to visualization. This does not define dataset video compression. |
| `--play_sounds` | `true` | Speak recording/reset events. |
| `--resume` | `false` | Continue an existing compatible dataset instead of creating a new one. |

Dataset parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--dataset.repo_id=OWNER/NAME` | empty/required in practice | Dataset identifier and default cache subdirectory. |
| `--dataset.single_task=TEXT` | empty | Short, accurate task description stored with every episode. |
| `--dataset.root=PATH` | HF cache | Explicit local dataset directory. |
| `--dataset.fps=N` | `30` | Dataset/control sampling rate. It should be sustainable by the robot and camera. |
| `--dataset.episode_time_s=SECONDS` | `60` | Maximum demonstration duration per episode. |
| `--dataset.reset_time_s=SECONDS` | `60` | Time allowed to reset objects between episodes. |
| `--dataset.num_episodes=N` | `50` | Number of episodes to collect. |
| `--dataset.video=true\|false` | `true` | Store camera frames as encoded video. |
| `--dataset.push_to_hub=true\|false` | `true` | Upload to Hugging Face after recording. Set `false` for local-only testing. |
| `--dataset.private=true\|false` | account/org default | Make an uploaded dataset private or public. Only relevant when pushing. |
| `--dataset.tags='[tag1,tag2]'` | none | Optional Hugging Face dataset tags. |
| `--dataset.num_image_writer_processes=N` | `0` | PNG writer subprocesses when not streaming. Start with zero. |
| `--dataset.num_image_writer_threads_per_camera=N` | `4` | PNG writer threads per camera. Too many can destabilize control FPS. |
| `--dataset.video_encoding_batch_size=N` | `1` | Episodes collected before batch video encoding. |
| `--dataset.streaming_encoding=true\|false` | `false` | Encode video during capture rather than first saving PNG frames. |
| `--dataset.encoder_queue_maxsize=N` | `30` | Maximum queued frames per camera during streaming encoding. |
| `--dataset.encoder_threads=N` | codec default | Threads used by each streaming encoder. Lower values reduce CPU use. |
| `--dataset.rgb_encoder.*` | encoder defaults | Advanced RGB video codec, quality, GOP, and related settings. Keep defaults until basic recording is reliable. |
| `--dataset.depth_encoder.*` | encoder defaults | Advanced depth-video encoder settings; not relevant to these RGB USB cameras. |

Recording keyboard controls in the current workflow:

| Key | Action |
| --- | --- |
| Right Arrow | Finish the current episode/reset phase early and continue. |
| Left Arrow | Cancel and rerecord the current episode. |
| Escape | End the recording session cleanly and finalize the dataset. |

## 9. Replay a recorded episode

Replaying sends stored actions to the physical follower. Clamp the arm, clear the workspace, and keep access to power.

```bash
lerobot-replay \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921 \
  --robot.id=waveshare_follower \
  --dataset.repo_id=<HF_USER>/so101_wrist_task \
  --dataset.episode=0 \
  --play_sounds=true
```

Parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--dataset.repo_id=OWNER/NAME` | required | Dataset to load. |
| `--dataset.episode=N` | required | Zero-based episode number. |
| `--dataset.root=PATH` | HF cache | Explicit local dataset directory. |
| `--dataset.fps=N` | `30` in the config | Replay limit; stored dataset timing is used by the current implementation. |
| `--play_sounds=true\|false` | `true` | Speak replay events. |
| Common `--robot.*` | varies | Physical follower receiving the actions. Its calibration and joint convention must match the dataset. |

## 10. Visualize a dataset episode

```bash
lerobot-dataset-viz \
  --repo-id <HF_USER>/so101_wrist_task \
  --episode-index 0 \
  --display-mode rerun \
  --mode local
```

Parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--repo-id=OWNER/NAME` | required | Dataset identifier. |
| `--episode-index=N` | required | Zero-based episode to visualize. |
| `--root=PATH` | HF cache | Explicit local dataset root. |
| `--output-dir=PATH` | none | Directory for a saved `.rrd` when `--save 1` is used. |
| `--batch-size=N` | `32` | Frames loaded per DataLoader batch. |
| `--num-workers=N` | `4` | DataLoader worker processes. On macOS, lower this if multiprocessing causes trouble. |
| `--mode=local\|distant` | `local` | Launch locally, or serve a remote Rerun session. |
| `--web-port=N` | `9090` Rerun / `8765` Foxglove | Web or WebSocket port. |
| `--grpc-port=N` | `9876` | Rerun gRPC port in distant mode. |
| `--save=0\|1` | `0` | Save an `.rrd` instead of opening the viewer. |
| `--tolerance-s=SECONDS` | `1e-4` | Timestamp-vs-FPS validation tolerance. |
| `--display-compressed-images` | off | Display JPEG-compressed instead of raw images. This is a flag with no value. |
| `--display-mode=rerun\|foxglove` | `rerun` | Visualization system. |
| `--host=ADDRESS` | `127.0.0.1` | Foxglove bind address. |
| `--no-autoplay` | off | Prevent Foxglove playback from starting automatically. |

## Later-stage commands

These are part of LeRobot but are not hardware bring-up basics:

| Command | Purpose |
| --- | --- |
| `lerobot-train` | Train a policy. Parameters depend heavily on the selected policy (`act`, `smolvla`, and others), compute device, dataset, and checkpoint strategy. |
| `lerobot-eval` / `lerobot-rollout` | Run a trained policy and optionally record rollouts. This can move the physical robot autonomously. |
| `lerobot-info` | Inspect LeRobot/dataset information. |
| `lerobot-edit-dataset` | Edit dataset metadata or episodes. |
| `lerobot-find-joint-limits` | Interactively determine safe joint limits for supported robots. |

Always inspect version-specific options before using a later-stage command:

```bash
COMMAND --help
```

## Troubleshooting quick reference

| Message | Interpretation | First checks |
| --- | --- | --- |
| `Incorrect status packet` | A servo response was malformed or collided. | Reseat the three-wire chain, verify stable 12 V power, shorten questionable cables, reduce loop FPS. |
| `There is no status packet` | The servo bus did not respond. | Check controller-to-base cable, power, USB connection, and all servo LEDs. |
| Camera access denied | macOS privacy permission blocked OpenCV. | Enable the Terminal app in Privacy & Security > Camera. |
| Camera opens but is slow | Unsupported profile, encoding load, or buffering. | Confirm camera profile, try `fourcc: MJPG`, and lower JPEG quality without lowering capture resolution. |
| Calibration not found | The runtime `id` differs from the calibration `id`. | Reuse `waveshare_follower` and `waveshare_leader` exactly. |
| `datasets is required but not installed` | Only the Feetech extra is installed. | Install `python -m pip install "lerobot[core_scripts,feetech]"`. |

## References

- [LeRobot SO-101 guide](https://huggingface.co/docs/lerobot/en/so101)
- [LeRobot camera guide](https://huggingface.co/docs/lerobot/en/cameras)
- [LeRobot command cheat sheet](https://huggingface.co/docs/lerobot/en/cheat-sheet)
- [Waveshare SO-ARM100/101 guide](https://www.waveshare.com/wiki/SO-ARM100/101)
