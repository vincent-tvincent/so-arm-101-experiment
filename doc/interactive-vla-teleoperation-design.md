# SO-101 interactive Cartesian teleoperation and VLA recording design

Status: software implementation complete; physical calibration/acceptance pending

Last updated: 2026-08-06

Current scope update, August 6, 2026: camera-plane and straight-down
alignment/locking were removed from the interactive dashboard, input router,
and session transition coordinators. Their lower-level types and algorithms
remain compatibility details only; they are not exposed operator controls.

Target workspace: the outer `so-arm` repository; do not modify the ignored
`lerobot/` repository for this feature.

## Implementation checkpoint (2026-08-03)

The implementation now exists under
`so101_motion/src/so101_motion/interactive/`. It includes:

- frozen interaction targets, intents, decisions, modes, and reason codes;
- visible-control-tab key state, heartbeat/visibility clearing,
  diagonal normalization, and the current H/J/K/L, D/F, U/I, S/G, and `[`/`]` mappings;
- the model-derived tool/gripper frame transform, semantic elevation/roll
  math, and camera-plane residual/free-yaw math;
- LeRobot-backed position-only, elevation/roll, straight-down-locked, and
  camera-plane-locked IK resolution with bounded free-angle search;
- transactional continuous jaw integration and whole-joint-chord online
  limiting;
- a latest-only/deadlined IK worker, an enforced pre-dispatch deadline/freshness
  check, and motion-owner epoch invalidation;
- versioned/hash-bound tool, camera-extrinsic, camera/cable-envelope, jaw,
  telemetry, and home/fold preset artifacts;
- the sole serialized physical follower/bus executor, exact official follower
  camera fan-out, truthful unknown source timestamps on LeRobot 0.6, and named
  telemetry classification with dwell/hysteresis/staleness;
- metadata-only camera-slot enumeration, one-click selected-pair connection,
  live post-connect role identification, and independent per-role resolution
  selection/reconnection without startup preview capture;
- persistent MuJoCo and confirmed physical runtimes behind the same browser
  protocol, including typed arming and separately confirmed orientation/preset
  transitions;
- adaptive same-XYZ point-down and camera-level trajectories, camera-plane and
  down locks, continuous jaw control, and artifact-gated home/fold paths;
- official `LeRobotDataset` feature packing and lifecycle plus synchronized
  controller/critical-point sidecars;
- bounded deterministic trajectory bundles with stop-at-point minimum jerk and
  nonzero-velocity C2 quintic pass-through candidates, analytic continuous
  speed/acceleration extrema checks, quantized full-plan deduplication, and an
  append-only evaluation ledger; and
- individually preflighted simulation and physical replay. Physical replay has
  no key shortcut: it requires a successful simulation replay, current start
  match, camera-boundary validation, fresh input, and exact typed candidate
  confirmation.

The current offline suite contains 107 tests. It includes real official-URDF
LeRobot IK and MuJoCo checks plus fakes for serialized physical I/O and official
dataset packing. The completed loopback UI/API was smoke-tested with HTTP 200
for the UI and uncached JPEG plus a loopback-origin WebSocket snapshot
containing workflow and six-part semantic health state. No follower serial
connection, physical camera, torque enable, or real target write was performed
during this implementation pass.

Physical features remain fail-closed until their real artifacts exist. In
particular, camera leveling/lock needs a calibrated camera extrinsic; physical
camera leveling additionally needs an approved camera/cable motion envelope;
home/fold need verified per-robot preset artifacts; meaningful overload labels
need a validated telemetry profile. The software path is implemented, but
these physical facts cannot be generated honestly from URDF/CAD alone and the
staged hardware acceptance in Section 18.4 remains required.

## 1. Outcome

Build a local operator interface that lets one person:

1. watch the same global and wrist-camera frames that will be recorded;
2. jog the SO-101 gripper tip in world XYZ with held keyboard keys;
3. control gripper elevation, gripper-axis roll, and continuously variable jaw
   opening;
4. switch to position-only IK, a world-orientation straight-down lock, or a
   wrist-camera image-plane lock whose in-plane rotation stays free;
5. invoke verified home, fold, point-down, and camera-plane-level trajectories;
6. mark critical points while recording a dense VLA episode;
7. turn an ordered critical-point sequence into a finite, reproducible set of
   smooth trajectory candidates; and
8. replay any accepted candidate in MuJoCo or, after extra gates, on the
   physical arm.

An unreachable or unsafe requested step is rejected transactionally: the last
accepted target stays unchanged, no motion command is sent for that step, the
camera stream and recording continue, and the UI names the reason without
opening a modal dialog.

This is a design for an operator tool, not an autonomous-policy runner. It does
not make the current URDF/MJCF a complete collision model. In particular, the
wrist camera, its bracket and cable are absent from the model.

## 2. Important interpretation decisions

### 2.1 “All possible trajectories” is a finite declared ensemble

There are infinitely many trajectories through a set of Cartesian points. In
this design, **all generated trajectories** means every member of a finite,
saved generation grid. The manifest lists every varying dimension, every
accepted candidate, every rejected candidate, and the reason for rejection.
This makes the result exhaustive with respect to the declared grid and
reproducible from a seed.

The ordered critical points are never permuted by default. Permuting them can
change the task semantics.

### 2.2 “Direct” named poses still use trajectories

Home, fold, point-down, and camera-plane-level never teleport the joints to one
setpoint. Each shortcut creates or loads a complete synchronized trajectory,
preflights every sample, then executes it. A shortcut is disabled when its
per-robot artifact is missing, stale, or incompatible with the current
calibration/model.

### 2.3 Jaw control is continuous, not binary

`[` moves in the closing direction and `]` moves in the opening direction for
as long as the key is held. The commanded jaw position is continuously
integrated and bounded. Pressing both produces zero jaw velocity.

LeRobot exposes the hardware gripper as calibrated `0..100` position units,
not a guaranteed physical angle or aperture. Until both physical endpoints and
direction are validated, the UI shows only `gripper position units`. A
per-robot mapping may then derive `open_fraction`, jaw angle, or tip aperture;
the UI must label derived quantities as calibrated estimates. Simulation maps
the normalized value through the MJCF joint range, but that monotonic mapping
is not proof of which endpoint opens. Give the simulation backend its own
model-verified open/close endpoints and jaw-aperture function; otherwise show
only joint units there too.

### 2.4 “Servo overload” is shown by robot part name

The primary UI never identifies an actuator by numeric servo ID. It uses this
stable semantic mapping:

| Internal joint | Operator-facing name |
|---|---|
| `shoulder_pan` | Base rotation |
| `shoulder_lift` | Shoulder lift |
| `elbow_flex` | Elbow |
| `wrist_flex` | Wrist pitch |
| `wrist_roll` | Wrist roll |
| `gripper` | Gripper jaw |

Raw IDs may appear only in an expandable diagnostics panel for repair work.

### 2.5 Camera-plane lock constrains a plane, not camera yaw

The wrist-camera imaging plane is parallel to world XY exactly when its optical
axis is parallel to world Z. The shortcut chooses the configured useful branch
(normally the camera looking down); the lock preserves that signed branch but
does **not** constrain rotation about the optical axis. This leaves camera
in-plane rotation free for IK, as requested.

The physical camera frame is absent from the current URDF/MJCF. This feature is
therefore disabled until a calibrated wrist-camera-to-gripper transform is
loaded and its camera identity, mount, resolution, URDF, and calibration hashes
match the active session. Software rotation of displayed pixels must not be
mistaken for rotation of the physical imaging plane.

For physical motion, the optical transform is necessary but not sufficient.
`C/T` also requires an approved camera/cable motion-envelope artifact covering
the permitted TCP/joint region, wrist-roll/cable bounds, entry conditions, and
supervised swept-path evidence. Without that artifact, camera-plane alignment
and lock remain simulation-only even when `T_GK` is known.

### 2.6 Downward alignment and locking

`R` aligns the gripper straight down and enables its lock on arrival; pressing
`R` again disables it. `P` performs only the alignment. Camera-plane controls
are no longer part of the interactive application.

## 3. Existing functionality to reuse

Do not copy these functions into the interactive package.

| Requirement | Reuse | New layer still needed |
|---|---|---|
| Physical connection, calibration, motor reads/writes | Official LeRobot `SOFollower`/`SO101Follower`, `get_observation()`, and `send_action()` | Persistent interactive session, watchdog, acceptance/rejection state |
| Camera capture | Cameras configured on the official follower; use the arrays returned by the same `get_observation()` call | A frame fan-out for UI and dataset; stable macOS name resolution |
| FK and IK | Official `lerobot.model.RobotKinematics`, already wrapped by `SO101MotionPlanner` | Semantic two-DOF orientation adapter, convergence/semantic residual checks, online continuity |
| Position-only IK | `SO101MotionPlanner.solve_target()` with no orientation target and zero orientation weight | Mode transition and latching current measured orientation |
| Gripper range/sign convention | Official `GripperVelocityToJoint` documents the `0..100` convention and close/open sign | A transactional elapsed-time target accumulator and online speed/acceleration limiting; the official processor is per-call, not time-based |
| Motor current observation | Official `MotorCurrentProcessorStep` can append currents inside a compatible processed-observation pipeline | Named raw samples and health state, other registers, dwell, hysteresis, staleness, and motion policy |
| Joint/cartesian plan data | `CartesianTarget`, `WaypointResult`, `MotionPlan`, and `MotionLimits` | Interactive state, critical-point and candidate-bundle schemas |
| Smooth stop-at-waypoint motion | Existing quintic minimum-jerk trajectory generator | A persistent online setpoint limiter and a promoted pass-through spline generator |
| Hardware plan validation/scheduling | Factor/reuse the outer `LeRobotArmDriver` validation and timing logic | An executor-backed replay adapter; the current blocking `execute()` directly owns follower I/O and cannot run inside the interactive process unchanged |
| Simulation plan replay | Existing `MuJoCoArmDriver` | Persistent viewer/render session for interactive control and repeated candidates |
| Wrist-camera hazard check | Existing `WristCameraSafetyBoundary` pose and adaptive segment checks | Shared public validator callable by both offline and interactive paths |
| Wrist-camera image-plane orientation | A calibrated fixed transform from camera optical frame to `gripper_frame_link` | Plane-level shortcut, plane-only residual, free-yaw search, and lock state |
| Dataset storage | Official `LeRobotDataset` creation, `add_frame()`, `save_episode()`, `clear_episode_buffer()`, and `finalize()` | Critical-point/provenance metadata and truthful requested, effective-dispatched, and measured fields |
| Optional telemetry visualization | Official Rerun/Foxglove logging | The required interactive camera, key, status, overload, and trajectory UI |

The installed package is LeRobot `0.6.0`. The ignored source checkout currently
declares `0.6.1`, although the audited integration files match. Pin and test
against the installed public API rather than importing from the nested source
tree.

The stock `KeyboardEndEffectorTeleop` is not sufficient: it uses arrow/Shift
keys, provides XYZ and basic gripper control only, has no requested orientation
semantics, locks, named poses, keyframes, or rejection feedback. Its global
listener also needs `pynput`, which is not installed here. The stock recording
listener maps `Q` to quit, conflicting with `Q = up`.

The selected implementation therefore captures keys in the focused local web
UI. An optional later headless adapter may subclass LeRobot's keyboard class,
but the browser and headless adapters must both emit the same `ControlIntent`
schema and must never run simultaneously.

## 4. Architecture

Use one local backend process. It owns the robot or simulator, the cameras, the
control clock, safety checks, dataset writer, and trajectory store. The browser
is an untrusted input/display client; it never calculates or sends joint
targets.

```mermaid
flowchart LR
    UI["Local browser UI\nkeys, cameras, status"]
    Router["Input router\nheld keys + events + heartbeat"]
    Controller["Persistent controller\ntarget integration + modes"]
    IK["SO101MotionPlanner\nLeRobot FK/IK"]
    Guard["Shared safety validator\nlimits + camera + tracking"]
    Driver["Interactive driver\nsparse commands or MuJoCo targets"]
    IO["Backend I/O owner\nserialized hardware bus or sim step"]
    Robot["Physical SO-101 or simulation"]
    Hub["Observation/frame hub\nsingle camera owner"]
    Recorder["LeRobotDataset writer\n+ session sidecars"]
    Generator["Critical-point\ntrajectory generator"]

    UI --> Router --> Controller --> IK --> Guard --> Driver --> IO --> Robot
    Robot --> IO --> Hub
    Hub --> UI
    Hub --> Controller
    Hub --> Recorder
    Controller --> Recorder
    Recorder --> Generator
    Generator --> Guard
    Generator --> Driver
```

### 4.1 Recommended package layout

Add the following only when implementation is approved:

```text
so101_motion/src/so101_motion/interactive/
    __init__.py
    models.py                 # immutable messages and saved schemas
    frames.py                 # tool-frame conversion and orientation math
    input_router.py           # key state, heartbeat, event arbitration
    controller.py             # mode state machine and transactional updates
    online_limiter.py         # bounded live joint/gripper setpoints
    ik_worker.py              # bounded/deadlined LeRobot IK jobs
    safety_guard.py           # shared validation façade
    telemetry.py              # named part health/overload monitor
    hardware_io.py            # sole serialized Feetech/follower I/O owner
    camera_identity.py        # verified AVFoundation role to OpenCV index map
    camera_frames.py          # timestamp/sequence instrumentation
    camera_motion_envelope.py # physical mount/cable workspace artifact
    observations.py           # observation and camera frame fan-out
    keyframes.py              # dense-session and critical-point capture
    generation.py             # finite candidate generation and manifests
    recording.py              # LeRobotDataset integration
    replay.py                 # simulation and guarded hardware replay
    presets.py                # home/fold/down artifact loading
    hardware_session.py       # persistent official follower session
    mujoco_session.py         # persistent MuJoCo stepping/rendering
    server.py                 # local HTTP/WebSocket API
    web/
        index.html
        app.js
        styles.css
```

Expose one console command, tentatively `so101-interactive`, with explicit
`--backend=simulation|hardware`. Physical mode additionally requires port,
robot ID, calibration directory, camera-boundary artifact, and an interactive
safety confirmation. Physical camera-plane control additionally requires the
matching camera extrinsic and approved camera/cable motion envelope.

### 4.2 Concurrency ownership

Use bounded queues with latest-value semantics:

- exactly one control-loop task owns controller state but never touches the
  Feetech bus directly;
- one `HardwareIOExecutor` exclusively owns the connected follower and
  serializes **all** `get_observation()`, `send_action()`, direct register
  reads, and torque/configuration calls. This matters because `send_action()`
  can perform a position read for relative-target clipping and LeRobot's bus
  exposes no concurrency lock;
- the executor uses a bounded priority queue: software stop/fault action,
  motion command, required observation, then staggered telemetry. Expired
  telemetry is dropped and marked stale; motion requests are never delayed
  behind a telemetry sweep;
- every motion request carries the current motion-lease epoch. Stop/fault
  atomically increments that epoch, purges queued older-epoch dispatches, and
  the executor rechecks the epoch immediately before every dequeue/write. An
  already in-flight bus transaction may finish, but no stale queued command may
  execute after the stop hold;
- official camera objects may keep their internal background-capture threads,
  but every follower/camera API call and frame handoff occurs through the I/O
  executor;
- exactly one controller owner (live teleop, named pose, or replay) may submit
  motion at a time;
- the UI thread only publishes input events and consumes snapshots;
- dataset and UI encoders consume immutable observation references/copies;
- stale input and stale images are dropped, never queued into delayed motion;
- one bounded IK worker may run one synchronous LeRobot solve at a time. Jobs
  carry generation IDs and deadlines; newer live intent replaces the pending
  job, non-cancelable stale results are discarded, and no actuator command is
  emitted from a late result.

Simulation and hardware are separate session implementations behind the same
interface. A process controls only one backend at a time.

## 5. Coordinate-frame contract

### 5.1 Frames

Use these names consistently in code, saved data, UI labels, and tests:

- `W`: URDF/MuJoCo world frame. `+Z_W` is up. In this model, `+X_W` is the
  arm's forward direction at zero pan and `+Y_W` is left.
- `B`: rotating `shoulder_link` frame. The empirical wrist-camera safety rule
  is evaluated here, not in `W`.
- `G`: official `gripper_frame_link`, used by LeRobot FK/IK.
- `T`: virtual operator tool frame at the same origin as `G`.
- `K`: physical wrist-camera optical frame. Use the OpenCV convention only if
  the calibration artifact explicitly declares it: `+X_K` image-right,
  `+Y_K` image-down, and `+Z_K` forward through the lens. The physical image
  plane is the `X_K-Y_K` plane.
- `C`: optional operator-control frame. It shares `+Z_W`; its yaw can be set
  once so WASD feels aligned with the selected global camera. The default is
  `C = W`. This yaw is fixed during a session and does not rotate with the
  shoulder.

The model places `G` near the center of the gripper tips, approximately
98.127 mm from the gripper body. Its `+Z_G` points from the wrist toward the
tips and is already the approach axis used by the camera-safety code.

The user's requested `+X_T` points along the movable jaw's opening direction.
For the current SO-101 model the model-derived conversion is:

\[
x_T=-x_G,\qquad y_T=-y_G,\qquad z_T=+z_G
\]

and therefore:

\[
R_{GT}=R_z(\pi)=
\begin{bmatrix}
-1&0&0\\
0&-1&0\\
0&0&1
\end{bmatrix}.
\]

For a desired operator-tool orientation, convert it to the official target
frame before IK:

\[
R^{*}_{WG}=R^{*}_{WT}R_{GT}^{T}.
\]

This mapping is based on the current URDF/MJCF geometry. Before hardware
orientation control is enabled, a startup acceptance test must render the
three `T` axes, exercise a small jaw-open motion, and confirm the physical
directions. Save the accepted transform with the URDF and calibration hashes
and the jaw command/angle at which the movable-jaw tangent was checked. The jaw
follows an arc, so that tangent is a fixed operator-frame convention, not a
claim that its instantaneous direction is identical at every opening. Do not
silently reuse the artifact after its inputs change.

The wrist camera requires a separate fixed calibrated transform `T_GK`. For a
candidate gripper orientation, the camera orientation is:

\[
R_{WK}=R_{WG}R_{GK}.
\]

Let `n_K=[0,0,1]` be the declared optical forward axis and
`n_W=R_WK n_K`. Camera and world XY planes are parallel when:

\[
\epsilon_{plane}=\arccos\left(\left|n_W\cdot z_W\right|\right)=0.
\]

The absolute value describes an unoriented plane, but a physical camera should
not flip between looking down and looking up. At camera-lock entry save:

\[
\sigma=\operatorname{sign}(n_W\cdot z_W).
\]

Then keep the signed branch `n_W = sigma z_W` until unlock. The camera-level
shortcut uses the configured branch, normally `sigma=-1` for an OpenCV optical
axis looking down at a table. Rotation about `n_W` is deliberately free.

To solve this partial constraint without writing a new IK solver, sample a
bounded set of in-plane camera yaw values, construct each candidate `R_WK`,
convert it with `R_WG = R_WK R_GK^T`, call the existing LeRobot-backed IK, and
validate only XYZ plus `epsilon_plane` and signed-branch residuals. Choose the
continuous solution with the lowest joint and especially wrist-roll travel;
camera in-plane yaw is not a task constraint, but physical cable/joint bounds
remain hard constraints. Use branch hysteresis and prohibit angle-wrap jumps.
Before declaring the partial constraint unreachable, adaptively refine the
best one-dimensional yaw interval to a configured angular/error bound; a
coarse grid miss alone is not an unreachable proof.

### 5.2 Wrist-camera extrinsic artifact

Store `T_GK` independently from display settings. The artifact must contain:

```text
schema_version
robot_id and motor_calibration_sha256
urdf_sha256 and gripper_frame_name
camera logical name, product name, stable device UID when available
capture width, height, pixel format, and intrinsic-calibration ID
declared optical-frame convention and optical_forward_axis_K
T_GK as a validated 4x4 rigid transform
configured_parallel_normal_sign
calibration method, target/board ID, pose count, reprojection RMS
held-out orientation error and acceptance threshold
mount description/photo reference, recorded_at, operator notes
display_rotation_deg (presentation metadata only)
```

Calibrate at the deployed camera resolution. A suitable workflow keeps a
ChArUco/AprilTag board fixed, collects diverse arm poses, obtains board-to-
camera poses with `solvePnP`, obtains world-to-gripper poses with official FK,
and solves the fixed gripper-to-camera hand-eye transform. Validate it on held-
out poses and render both camera axes and the predicted image plane. Reject an
artifact whose rigid-transform checks, identity, resolution, hashes, or held-
out error fail. Recalibrate after the mount moves.

Only rotation is required for plane parallelism, but retain full translation
because later camera projection, synthetic rendering, and camera-clearance work
need it. The existing empirical camera/base hazard artifact remains a separate
safety input; an optical extrinsic does not turn it into a full collision model.

### 5.3 Physical camera/cable motion envelope

The current localized camera/base contact boundary does not cover the rest of
the workspace or cable twist. Store a separately reviewed artifact for
physical `C/T` with:

```text
schema_version, robot_id, mount ID, camera identity
URDF, motor-calibration, T_GK, and camera-boundary hashes
allowed TCP region(s) in the rotating-base frame
allowed physical wrist_roll interval without 360-degree-equivalent wrapping
maximum wrist-roll and per-joint change from lock entry
allowed start/entry regions and validated entry paths
joint/cable clearance notes and supervised sweep references
per-segment motion limits, reviewer, verified_at, expiration/recheck policy
```

Every physical camera-level/locked target must satisfy both this envelope and
the existing localized hazard check. The solver may change camera in-plane yaw
only within the envelope, must prefer the equally reachable solution with less
wrist/cable travel, and must not accumulate branch drift across many small
translations. Missing or stale envelope means `C/T` is simulation-only.

### 5.4 Translation mapping

With the default `C = W`:

| Held key | TCP velocity |
|---|---|
| `W` | `+X_C`, forward |
| `S` | `-X_C`, backward |
| `A` | `+Y_C`, left |
| `D` | `-Y_C`, right |
| `Q` | `+Z_W`, up |
| `E` | `-Z_W`, down |

The UI must always show a small labeled XYZ triad and a textual mapping. Never
infer directions from camera pixels after startup. Normalize simultaneous
translation keys so diagonal motion is not `sqrt(2)` faster.

### 5.5 Semantic orientation

Let `z_T` be the gripper approach direction and `z_W=[0,0,1]`. Define signed
gripper elevation:

\[
\alpha=\arcsin(z_T\cdot z_W).
\]

- `alpha = +90 deg`: gripper points straight up;
- `alpha = 0 deg`: gripper points parallel to the world XY plane;
- `alpha = -90 deg`: gripper points straight down;
- `I`: increase `alpha`, toward up;
- `K`: decrease `alpha`, toward down.

Define `rho` as roll of `x_T` around `z_T` relative to a continuously selected
zero-roll basis. `J` decreases `rho`; `L` increases it. The UI must display the
sign convention and current value so this can be reversed in configuration if
physical validation finds the operator expectation opposite.

The SO-101 has five arm pose joints. XYZ plus elevation plus tool roll is five
semantic constraints. A complete rigid pose has six, so the tool-axis azimuth
must remain a solver-selected/free parameter.

For a candidate azimuth `psi`, construct:

\[
h=[\cos\psi,\sin\psi,0]^T
\]

\[
z_T=\cos\alpha\,h+\sin\alpha\,z_W.
\]

Choose a zero-roll vector by projecting a stable reference into the plane
normal to `z_T`; use the prior accepted zero-roll vector near a vertical
singularity. Rotate that basis by `rho` around `z_T` to obtain `x_T`, then set
`y_T=z_T\times x_T`.

The semantic IK adapter searches a bounded azimuth set, starting at the last
accepted azimuth and the base-to-target radial direction, then calls the
existing full-rotation LeRobot IK for each candidate. It validates achieved
XYZ, elevation, and tool-roll residuals and selects the result with the lowest
weighted joint travel and semantic error. It does **not** implement a second IK
solver. Before declaring failure, adaptively refine the best free-azimuth
interval to a configured angular/error bound. Near straight up/down, keep the
last accepted azimuth because azimuth is mathematically undefined there.

## 6. Keyboard contract

Browser key-down/key-up events are edge events. Movement is calculated from
the held-key set and elapsed monotonic time; operating-system key repeat is
ignored. `event.code`, not localized printable text, should be used.

Continuous physical and simulation motion does not require Left Shift. Key
release, losing the WebSocket heartbeat, or hiding the tab clears the entire
held-key set. The single loopback control lease and visible-tab heartbeat gate
which browser may provide input.

| Input | Effect |
|---|---|
| `J/K` | decrease/increase world X |
| `H/L` | increase/decrease world Y |
| `D/F` | increase/decrease world Z |
| `U/I` | increase/decrease gripper elevation |
| `S/G` | increase/decrease wrist roll |
| `[` | continuously close the jaw |
| `]` | continuously open the jaw |
| `1/2/3/4/5` | fine/normal/coarse/fast/maximum jog profile; level 3 is the default |
| hold `Left Shift` | temporarily use level 5; restore the selected 1/2/3/4/5 profile on release |
| `Tab` | toggle position-only IK |
| `R` | move wrist roll to the Home reference minus 90 degrees; absolute one-shot target, no lock |
| `E` | move wrist roll to the Home reference plus 90 degrees; absolute one-shot target, no lock |
| `T` | restore the Home wrist-roll reference; absolute one-shot target, no lock |
| `Space` | home base/shoulder/elbow/wrist-flex while preserving current wrist roll and jaw |
| `N` | request the verified full-home trajectory |
| `Enter` | explicitly toggle torque enable/disable |
| `M` | request the verified fold trajectory |
| `X` | mark a critical controller event and associate it with a fresh dataset-clock frame |
| `Backspace` | remove the most recent uncommitted critical point |
| `B` | generate the configured finite trajectory set |
| `Up/Down Arrow` | select the previous/next trajectory candidate |
| `V` | replay the selected candidate in simulation |
| `Right Arrow` | finish and save the current episode |
| `Left Arrow` | discard and rerecord the current episode |
| `Escape` | request a best-effort software abort and torque-off; focus/heartbeat loss only clears input and stops motion while preserving torque |

Real-robot candidate replay has no single-key shortcut. It uses a dedicated UI
button, shows the start pose and preflight result, and requires typed physical
confirmation. Browser defaults such as Find/History/scroll must be prevented
only while the control surface has focus.

Suggested initial jog profiles, subject to hardware validation:

| Profile | XYZ speed | Elevation/roll speed | Jaw speed |
|---|---:|---:|---:|
| Fine | 5 mm/s | 5 deg/s | 5 calibrated units/s |
| Normal | 20 mm/s | 15 deg/s | 20 calibrated units/s |
| Coarse | 40 mm/s | 25 deg/s | 40 calibrated units/s |

These are desired Cartesian/tool rates, not permission to exceed joint limits.
The online joint limiter remains authoritative. The current loaded physical
evidence supports 10 deg/s, not 12 deg/s, for the tested base-pan case; that is
not proof of a universal all-joint limit. Keep per-joint physical limits in a
versioned profile and require new validation before raising them.

## 7. Orientation modes and lock state machine

The operator-facing application exposes `ELEVATION_ROLL` and `POSITION_ONLY`.
Legacy lock-mode schemas remain loadable for backward compatibility but have
no keyboard or session transition entry point.

### 7.1 `ELEVATION_ROLL`

- H/J/K/L and D/F modify world XYZ position.
- U/I modifies `alpha`.
- S/G modifies `rho`.
- `[`/`]` modifies jaw position independently.
- The semantic IK adapter searches the free azimuth.
- An unreachable translation does not relax orientation automatically.

### 7.2 `POSITION_ONLY`

- H/J/K/L and D/F modify world XYZ position.
- IK receives no orientation target and uses zero orientation weight.
- U/I/S/G are ignored with a short status message.
- `[`/`]` remains active.
- On exit, FK the measured joints and latch the resulting `alpha`, `rho`, and
  azimuth before accepting new orientation input. This prevents a snap back to
  a stale orientation.

### 7.3 Removed straight-down mode

The former `STRAIGHT_DOWN_LOCKED` operator mode and align/lock shortcuts are
not exposed by the current application. Lower-level schemas remain readable
for older recordings, but the input router and both session transition
coordinators cannot start straight-down alignment or locking.

### 7.4 Removed camera-plane mode

The former `CAMERA_PLANE_LOCKED` operator mode and C/T shortcuts are not
exposed by the current application. Lower-level schemas remain readable so
older recordings and artifacts do not become invalid, but the input router and
session transition coordinators cannot start camera-plane alignment or locking.

## 8. Live control algorithm

### 8.1 Session states

Use explicit backend states:

```text
DISCONNECTED
  -> CONNECTING
  -> ARMED_IDLE
  -> TELEOP or RECORDING
  -> GENERATING or REPLAY_SIM or REPLAY_HARDWARE
  -> ARMED_IDLE

Any active state -> SOFT_STOP -> ARMED_IDLE
Any active state -> FAULT_HOLDING or FAULT_TORQUE_OFF
FAULT_*          -> operator-reviewed recovery or DISCONNECTED
Any state        -> PHYSICAL_POWER_REMOVED (outside the software state machine)
```

Only one of live teleoperation, named-pose execution, or replay may own motion.
Generation can run without hardware motion. Command priority is:

1. physical power/E-stop state, when separately instrumented;
2. software abort or fault policy;
3. communication/camera/tracking watchdog;
4. overload or hardware-protection policy;
5. active replay or named pose;
6. live keyboard intent.

`Escape` and the browser visibility/heartbeat stop are software controls, not an
emergency-rated stop. They depend on the browser, WebSocket, backend, USB bus,
and power. Physical operation must preserve immediate access to power or a
real hardware E-stop. Fault handling does not universally disconnect: the
per-robot policy chooses holding versus torque-off because either can be
hazardous.

### 8.2 Fixed-rate transaction

The hardware default should begin at 30 control ticks/s and be changed only
after measured timing validation. Dataset FPS is independent and must be no
higher than the verified fresh-frame rate of every required camera.

At every live tick:

1. Obtain the latest timestamped observation from `HardwareIOExecutor`; never
   touch the follower/bus from the controller thread.
2. Reject motion if observation, required camera, UI heartbeat, or control
   focus is stale.
3. Snapshot held keys and normalize the XYZ chord.
4. Integrate a **provisional user-desired** position, semantic orientation, and
   jaw target from the latest accepted achievable pose using actual `dt`. Keep
   this desired intent separate for UI/recording.
5. If only `[`/`]` changed, retain the accepted arm target, skip arm IK entirely,
   and run only jaw limiting/safety before a gripper-only sparse dispatch. An
   IK delay/failure must never block otherwise valid jaw-only input. A mixed
   arm+jaw chord remains one atomic transaction: reject both if either part is
   invalid.
6. For an arm-pose change, submit a generation-tagged job to the bounded IK worker, seeded by the last
   accepted/measured joint vector. Limit full-orientation candidates,
   iterations, and adaptive free-angle refinement. Its deadline is the control
   period minus configured I/O/safety reserve.
7. If no result finishes by the deadline, issue no write, coalesce the newest
   intent as the next pending job, publish `IK_DEADLINE`, and discard any late
   result whose generation is stale.
8. For a timely solution, validate endpoint FK/semantic residuals and limits.
   If joint velocity, acceleration, or target-lead limits would be exceeded,
   shrink the Cartesian/semantic increment, re-solve IK on the active
   constraint manifold, and repeat to a bounded line-search tolerance. Do not
   component-wise clamp/interpolate joints between two valid locked poses;
   that can tilt the gripper or camera between endpoints. Ordinary limiting is
   visible bounded progress, not silent commitment of the full increment.
9. FK-check the bounded endpoint, then adaptively sample the complete
   measured-to-commanded joint chord for active tool/camera lock residual,
   camera/cable envelope, empirical camera hazard, and joint/relative-target
   limits. Shrink and re-solve until the whole chord stays within configured
   lock tolerance; if no safe nonzero step exists, reject it.
10. Build one sparse synchronized LeRobot packet containing every changed arm
   joint. Include `gripper.pos` only when accepted `[`/`]` or replay changed its
   setpoint. This keeps coordinated arm updates while avoiding unnecessary jaw
   writes and torque-enable side effects.
11. Submit the packet through `HardwareIOExecutor`. Treat `send_action()`'s
    returned mapping as the post-clipping target LeRobot attempted to dispatch,
    not proof of per-servo receipt or physical execution; Feetech sync-write has
    no per-servo acknowledgement. Unexpected clipping is a fault because all
    clipping should have been prevalidated.
12. Update a full six-actuator `effective_dispatched_target` with exactly the
    returned keys. Commit the controller's accepted achievable pose from FK of
    the bounded dispatched joint target, update limiter velocity/acceleration
    state, and discard the unachieved remainder of the desired increment. A
    held key requests another small increment next tick; no motion debt builds.
13. Publish one immutable controller-event snapshot. Dataset frames run on a
    separate recording clock described in Section 13.

Maintain these five states explicitly; never overload one field called
“target”:

```text
user_desired_cartesian_target
IK_joint_goal
rate_limited_commanded_setpoint
effective_dispatched_target (full six-actuator post-clip command latch)
measured_joint_state and its achieved FK pose
```

Do not repeatedly invoke `plan_to()` and blocking driver `execute()` for held
keys. Existing offline minimum-jerk trajectories stop at every waypoint and
both drivers own a complete blocking replay. Implement a persistent online
setpoint limiter that keeps bounded velocity, acceleration, and target lead.

When there is no accepted target change, do not repeatedly write the same
goal. A previous local observation showed that a goal write can enable the
addressed servo even when the target equals its current position.

### 8.3 Continuous jaw integration

The official `GripperVelocityToJoint` is not the online integrator: in LeRobot
0.6 it applies `gripper_vel * speed_factor` once from measured state and has no
`dt` or transactional target memory. Reuse its calibrated `0..100` schema and
documented semantic convention, but implement the required time-based
accumulator in this outer package.

The per-robot jaw mapping stores `open_endpoint_units`,
`close_endpoint_units`, `close_sign`, optional unit-to-angle/aperture data, and
calibration hashes. Let `d_g=+1` for U, `-1` for O, and zero when neither or
both are held. Then:

\[
g^*=\operatorname{clip}
\left(g_{accepted}+d_g\,s_{close}\,v_g\Delta t,
\min(g_{open},g_{close}),\max(g_{open},g_{close})\right).
\]

Here `s_close = close_sign = sign(g_close - g_open)`.

Pass `g*` through the online gripper speed/acceleration limiter and include it
in the sparse packet only if the accepted setpoint changed. Verify once per
robot calibration that U physically closes and O physically opens. If the
check fails, disable jaw motion and request correction; never silently swap
meanings during a recording.

Jaw motion is independent of arm-pose IK, but it still passes calibration
bounds, speed/acceleration, camera-clearance, and overload/contact policies.

### 8.4 Transactional nonblocking rejection

The target accumulator changes only after the complete candidate is accepted.
On `IKPlanningError`, semantic residual failure, limit violation, or camera
hazard:

- retain the last accepted Cartesian/orientation/jaw target;
- send no command for the rejected proposal;
- do not accumulate “motion debt” while a key remains held;
- continue UI, cameras, telemetry, and dataset timing;
- emit a rate-limited structured event, for example:

```json
{
  "type": "command_rejected",
  "keys": ["KeyW"],
  "reason_code": "IK_UNREACHABLE_WITH_ORIENTATION",
  "message": "+X is unreachable while straight-down orientation is fixed",
  "attempted_position_m": [0.31, 0.04, 0.09],
  "accepted_position_m": [0.309, 0.04, 0.09],
  "monotonic_ns": 0
}
```

A multi-key chord is one transaction. Reject the full chord rather than
silently accepting a surprising subset. A later enhancement may add a visible
“slide along boundary” option, but it must not be the default.

Recoverable target rejection is not a fault. Communication loss, hazardous
**measured** pose, stale joint state, sustained tracking violation, or
unexpected actuator-command alteration is a fault and exits the armed state.

### 8.5 Software stop semantics

Clearing held keys is not enough: a servo can continue toward the last
setpoint and replay may have future samples. A software stop must:

1. revoke the live/replay/preset motion lease, atomically advance the executor
   motion epoch, and purge every queued old-epoch sample;
2. clear held keys and invalidate outstanding IK generations;
3. submit a highest-priority observation request to `HardwareIOExecutor`;
4. issue one sparse, bounded measured-position hold for actuators whose
   effective dispatched target is still ahead of measured state;
5. update the effective target from LeRobot's returned post-clip values; and
6. monitor measured velocity/tracking until stopped or the configured stop
   deadline expires, then enter `ARMED_IDLE` or the configured fault state.

An already in-flight bus write may finish before the priority observation/hold;
include that transaction in the stop bound. The maximum expected software-stop
travel is bounded by configured target lead plus motion during worst-case
validated I/O latency. Measure and display that
bound for the active speed profile and test it with injected delay. If the bus
or backend cannot deliver the hold, software cannot guarantee stopping; apply
the per-robot hold/torque-off fault policy and rely on physical power/E-stop
access. Never describe browser Escape as equivalent to power removal.

## 9. Wrist-camera and motion safety

Every accepted live step, named pose, and replay sample must use the current
empirical `WristCameraSafetyBoundary`:

- evaluate the TCP pose relative to rotating `shoulder_link`, not world;
- apply the saved contact-position neighborhood;
- require the tool to be **strictly farther downward** than the saved contact
  threshold, using the artifact's comparison epsilon;
- apply the saved shorter wrist-roll danger arc; and
- adaptively check the complete joint-space segment at no more than the saved
  `0.25 deg` resolution.

The UI's semantic roll `rho` is not the same thing as the physical
`wrist_roll` joint. Always evaluate the solved joint vector.

The boundary is intentionally conjunctive: the known camera/base danger is
active only near the recorded relative location, strictly farther downward
than the contact orientation after the artifact epsilon, **and** with physical
wrist roll inside the recorded danger arc. Equality alone does not trigger the
current rule. It is not a general camera/cable collision detector. Physical
camera-plane control additionally requires the broader camera/cable motion
envelope from Section 5.3.

Additional physical requirements:

- Connecting the follower may enable torque before the first pose read. Keep a
  persistent workspace/power warning beside the explicit Connect button; the
  button click starts connection directly without a second modal. Keep the
  workspace clear and preserve access to power.
- Accept a finite measured start for observation, but do not treat an
  out-of-URDF folded start as a valid generated IK target.
- If the measured arm is outside the configured IK domain, keep cameras,
  telemetry, jaw control when independently safe, and recording available, but
  reject Cartesian/orientation jog with `START_OUTSIDE_IK_DOMAIN`. Movement
  into the model must use a separately approved joint-space entry trajectory
  whose allowed start region includes that measured pose; never let the first
  IK tick create a large branch jump.
- Never automatically retreat after a camera or overload fault; the retreat
  direction may itself be unsafe.
- Close the persistent session in `finally` and report whether torque was
  disabled. Warn that torque-off can let the arm, camera, or held object fall.

## 10. Named home, fold, down, and camera-level actions

### 10.1 Artifact format

Home and fold are per-robot artifacts, not constants embedded in the UI. Store:

```json
{
  "schema_version": 1,
  "name": "home",
  "robot_id": "waveshare_follower",
  "joint_positions_deg": {},
  "gripper_position": 0.0,
  "gripper_policy": "preserve_or_command_explicitly",
  "entry_anchor_deg": {},
  "allowed_entry_region_deg": {},
  "entry_waypoints": [],
  "physical_joint_bounds_artifact": "...",
  "observed_endpoint_exception": null,
  "motion_limits": {},
  "urdf_sha256": "...",
  "motor_calibration_sha256": "...",
  "camera_boundary_sha256": "...",
  "verified_at": "...",
  "verification_notes": "..."
}
```

`home` must be a deliberately approved in-model joint pose. The current
IK-ready staging pose is not automatically the canonical home.

`fold` may be outside nominal URDF limits and therefore requires a captured,
operator-reviewed **joint-space entry path**, not Cartesian IK from an arbitrary
start. A measured folded pose is not safe merely because the arm is already
there. Its artifact may declare a narrow observed-endpoint exception to normal
generated-target limits, but only with separately calibrated physical joint
bounds and a validated path; that exception never applies to general IK.

Every preset declares an entry anchor/tolerance or a union of allowed start
regions, plus whether the jaw is preserved or explicitly commanded. A saved
path validated from one start is not automatically valid from every measured
pose.

### 10.2 Shortcut workflow

1. Release all continuous keys.
2. Preview the path and camera assessment in the UI.
3. Require a second confirmation in hardware mode.
4. Reject if the measured joints/jaw are outside the preset's allowed entry
   region. Never splice an arbitrary start to the first saved waypoint.
5. Generate a synchronized trajectory through the saved entry path, including
   the explicitly validated start-to-anchor transition.
6. Preflight all samples/transitions against model or calibrated physical
   bounds, camera rules, and the declared gripper policy.
7. Execute with live tracking, telemetry, camera, and abort checks.

The point-down shortcut differs: it holds the current TCP XYZ, constructs the
downward tool orientation, searches the free IK dimension, and moves only if a
complete safe trajectory exists. It does not automatically enter down lock;
the operator presses `R` after measured arrival.

The camera-level shortcut also holds current TCP XYZ. It loads the calibrated
`R_GK`, chooses the configured optical-normal branch, searches camera in-plane
yaw, and moves only if a complete safe trajectory exists. It does not lock
automatically; the operator presses `T` after measured arrival. If the camera
extrinsic is missing or its identity/hashes do not match, both `C` and `T` are
disabled rather than estimating the mount orientation from CAD. In hardware
mode they also remain disabled until the approved camera/cable motion envelope
matches.

The three wrist-view shortcuts are joint-space transitions rather than IK
orientation locks. Use the loaded Home preset's `wrist_roll` as `r_ref`; do not
sample the arbitrary measured startup pose. Their only permitted targets are the fixed absolute values
`r_ref-90 deg`, `r_ref`, and `r_ref+90 deg`; never derive a new target from the
current roll, so repeated presses cannot accumulate offsets. Reject a target
outside the URDF interval before constructing a plan. Generate the transition
with the existing minimum-jerk trajectory generator, preserve the other four
arm joints and jaw at their measured start values for every sample, and apply
the wrist-camera segment boundary. The operator must release an existing
orientation lock first, and successful arrival remains unlocked. In physical
mode the armed session and fresh visible-tab heartbeat authorize these three
shortcuts directly; they do not require Shift or open a typed passphrase prompt.

Partial Home uses the same reviewed Home path and preflight, but replaces every
Home waypoint's wrist-roll with the measured transition-start wrist-roll and
preserves the measured jaw. Full Home still applies the complete Home preset;
Fold remains a distinct action. The physical dashboard exposes separate Full
Home, Partial Home, Fold, Enable torque, and Disable torque controls.

For both orientation shortcuts, do not solve only the endpoint and linearly
interpolate its joints. Adaptively subdivide the shortest semantic orientation
transition at fixed XYZ, solve each intermediate constraint on a continuous IK
branch, and require every intermediate FK position to remain within tolerance.
Then time-parameterize the joint sequence and recheck every trajectory segment.
For camera leveling, interpolate the optical normal toward the chosen world-Z
branch while keeping in-plane yaw free. Physical camera leveling additionally
requires the Section 5.3 motion envelope.

## 11. Servo health and overload visualization

### 11.1 Data source and sampling

Read telemetry through the already-connected official LeRobot motor bus. Do
not open a second serial connection. The Feetech table available through
LeRobot exposes `Present_Load`, `Present_Current` where supported,
`Present_Temperature`, `Present_Voltage`, `Status`, `Moving`, and
`Torque_Enable`. Position already comes from the main observation.

LeRobot's `MotorCurrentProcessorStep` already reads `Present_Current` and
concatenates it into an `observation.state` tensor. Reuse it only inside a
compatible processed-observation pipeline executed by `HardwareIOExecutor`.
It does not expose the named raw
mapping required by this UI. Otherwise `HardwareIOExecutor` performs one named
current read and fans the same timestamped sample to UI and sidecar; never run
the processor as a second unsynchronized bus reader. The custom monitor is
still needed for other registers, overload classification, per-part
dwell/hysteresis, and motion policy.

Stagger telemetry reads so they do not starve the motion loop:

- position and tracking error: every control observation;
- load/current/status/moving: target 5 Hz, measured and reduced if bus timing
  threatens the control deadline;
- temperature/voltage/torque state: target 1 Hz;
- every sample carries a monotonic timestamp and becomes `STALE` rather than
  silently remaining green after its deadline.

The installed STS3215 register map documents voltage in 0.1 V units, current at
address 69 in 6.5 mA units, and `Status` bits 0..5 as voltage, sensor,
temperature, current, angle, and overload faults. Decode those manufacturer
signals without requiring a separate profile: a clear, fresh status is the
neutral `CONNECTED`/`NORMAL` state. A versioned telemetry profile is still
required for installation-specific inferred load/current thresholds.

### 11.2 State classifier

Each named part has one of:

- `UNKNOWN`: unsupported telemetry whose model cannot be decoded;
- `NORMAL`: fresh and below warning thresholds;
- `ELEVATED`: sustained high load/current but still tracking;
- `CONTACT`: gripper jaw only and only when a versioned, supervised classifier
  has distinguished object contact from friction/mechanical stop below
  protection limits;
- `STALLED`: sustained critical load/current together with critical tracking
  error and very low measured motion;
- `OVERLOADED`: the STS3215 current or overload protection bit is active;
- `SERVO_FAULT`: the STS3215 sensor or angle protection bit is active;
- `THERMAL_OR_VOLTAGE_FAULT`: hardware limit condition;
- `OFFLINE`: repeated read/communication failure;
- `STALE`: last valid reading exceeded its age limit.

Use dwell and hysteresis. One noisy current sample must not flash “overloaded.”
The default derived rule is:

```text
ELEVATED when
  abs(load) >= load_warn OR abs(current) >= current_warn
  continuously for warning_dwell

OVERLOADED when
  an STS3215 current/overload protection Status bit is active

STALLED when
  ((abs(load) >= load_critical OR abs(current) >= current_critical)
   AND abs(commanded - measured position) >= tracking_error_critical
   AND abs(measured velocity) <= stall_velocity)
  continuously for overload_dwell

clear only after every relevant signal stays below its clear threshold for
clear_dwell
```

Thresholds and dwell times are per named joint. Create them from a supervised
idle/no-load baseline, normal-task traces, and the motor's configured protection
registers. Do not copy one threshold across all six actuators.

`CONTACT` is not a synonym for jaw overload. Stopped motion plus high
load/current can also be friction or a mechanical endpoint. Until a supervised
contact classifier is validated for the installed jaw/object regime, report
`ELEVATED` or `UNKNOWN`, never automatically label the dataset as object
contact, and require the operator to mark a grasp event; an explicit operator
annotation remains valid. With a validated classifier, stop
increasing closure, show `Gripper jaw: contact`, record the event, and keep O
available. A critical jaw status/temperature/current condition is still
`OVERLOADED`/fault.

### 11.3 UI and controller response

Show a compact six-part health strip at all times and a larger robot schematic
in the telemetry panel. Both are keyed by the operator-facing names, for
example:

```text
Base rotation  OK       Shoulder lift  OK       Elbow         ELEVATED
Wrist pitch   OVERLOAD  Wrist roll     OK       Gripper jaw   CONTACT
```

The affected schematic region and card turn amber/red, and the camera area
gets a nonmodal banner such as `Wrist pitch overloaded - motion paused`.
Display current/load/temperature/tracking error and sample age in the expanded
card. Never make the operator translate servo ID 4 into a body part.

Health classification publishes an event; a separate safety policy decides
motion response:

- `ELEVATED`: warn and by default freeze setpoint progression or reduce the
  overall speed profile. Do not infer a safe load-decreasing joint direction
  until a per-joint model has been validated;
- validated `CONTACT` on the jaw: reject further U/closing, allow O/opening and
  separately safety-validated operator arm motion; never generate a retreat
  automatically;
- arm-joint `STALLED` or `OVERLOADED`: clear held keys, stop advancing setpoints, pause
  recording as fault-marked, and require explicit operator recovery;
- protection, thermal/voltage fault, or communication loss: enter hardware
  fault handling. Whether to hold or disable torque must be explicit in the
  per-robot policy because holding may sustain load while torque-off may let
  the arm fall. Never auto-retreat.

Every overload/contact/fault transition is saved in the dense record and
episode sidecar with semantic joint name, raw telemetry, classifier version,
and response.

## 12. Operator UI

Bind the server to `127.0.0.1` by default and permit one motion-authorized
browser client. The controller continues safely if presentation rendering
slows; the browser never becomes the timing source.

Recommended desktop layout:

```text
+--------------------------------------------------------------------------+
| BACKEND / ARMED / RECORDING / ORIENTATION LOCK / HEARTBEAT / TORQUE     |
+------------------------------------------+-------------------------------+
| Wrist camera (large, low latency)        | Global camera                 |
| raw image; overlays drawn in browser     | raw image; stale-age badge    |
+------------------------------------------+-------------------------------+
| XYZ + axis triad | elevation/roll/jaw    | Named servo-health schematic |
| active keys      | last rejection        | six semantic status cards    |
+------------------------------------------+-------------------------------+
| Critical-point timeline and annotations                                  |
+--------------------------------------------------------------------------+
| Candidate list | generation parameters | Sim replay | guarded real replay |
+--------------------------------------------------------------------------+
```

Required visible state:

- physical versus simulation backend;
- disconnected/armed/moving/recording/replay/fault state;
- measured TCP XYZ and accepted target XYZ;
- measured and requested elevation/roll;
- orientation mode, down-lock heading or camera-plane signed branch, and lock
  reason;
- measured camera-plane error, camera-extrinsic validity, and the explicit
  `in-plane yaw free` indicator while camera lock is active;
- continuous measured/target jaw position;
- active precision profile and input/visibility status;
- highlighted held keys;
- last accepted critical point;
- last rejected key chord and reason;
- global/wrist delivered-frame sequence, timestamp source, age when available,
  and measured fresh FPS;
- torque state and named part health;
- selected candidate, simulation verdict, and hardware eligibility.

Raw camera frames saved to the dataset must not contain UI overlays. Use the
same timestamped arrays for recording and an encoded copy for display.

### 12.1 Browser/backend protocol

Use FastAPI plus Uvicorn as an optional `interactive-ui` dependency and one
local WebSocket for input/status. Bind only to `127.0.0.1`, verify the exact
loopback `Origin`, serve the client with `Cache-Control: no-store`, and never
put hardware control on a remotely reachable default interface. The implemented
loopback UI intentionally avoids a URL-token/cookie bootstrap. Camera connection
and reassignment happen directly from the explicit button click, without a
secondary modal, and always leave torque off; physical arm, transition, and
replay retain independent confirmation gates. The fixed wrist-view shortcuts
use the armed visible control session without Shift or a typed phrase; autonomous
physical replay retains typed confirmation.

Browser-to-backend messages:

```text
key_down {code, sequence, client_monotonic_ms}
key_up   {code, sequence, client_monotonic_ms}
key_state_snapshot {pressed_codes[], sequence}
heartbeat {sequence, focus, visible}
ui_event {kind, payload, sequence}
```

Backend-to-browser messages:

```text
session_snapshot
camera_metadata
command_accepted
command_rejected
critical_point_changed
generation_progress
replay_progress
servo_health_changed
fault
```

Send a complete held-key snapshot periodically in addition to edge events so a
lost key-up cannot create continuing motion. Reject out-of-order sequences.
Use a short configurable heartbeat timeout, currently 1.0 s in hardware mode.
Heartbeat/focus loss clears held keys, cancels an active transition, and stops
setpoint advancement, but it does not disable torque. Torque-off remains an
explicit Disable/Escape action or a response to a hard hardware fault or
server shutdown.
Browser monotonic time is diagnostic and is not directly comparable with the
backend clock; stamp every received event again with backend monotonic time and
use that clock for watchdog and recording decisions.

Exactly one client holds the motion-control lease. Additional authenticated
clients are observer-only. Closing, hiding, timing out, or reconnecting the
control client first triggers software stop and releases the lease; reconnect
does not restore pressed keys or armed motion. Takeover requires the backend to
be stopped/disarmed and an explicit operator action. Reject duplicate/control
lease races and cover them with integration tests.

Camera delivery can use MJPEG endpoints backed by the observation frame hub or
JPEG/binary WebSocket frames.

LeRobot 0.6 `OpenCVCameraConfig` accepts an OpenCV integer index/path, not an
AVFoundation product name, and FFmpeg name ordering must not be assumed to
equal OpenCV index ordering. The implemented startup bridge therefore avoids a
false name mapping and does not open all cameras:

1. ask AVFoundation only for device metadata and exclude screen/Desk View
   virtual entries;
2. use the remaining count to present neutral `OpenCV source N` slots, with an
   explicit `--camera-count` override for unusual macOS enumeration;
3. let the operator select two different slots and an independent resolution
   for each role;
4. open only those two sources on the Connect button click and show their live
   frames in the global and wrist panels;
5. let the operator swap either source or change either resolution and perform
   a disarm/close/reconnect cycle without restarting the UI; and
6. store the active numeric indices and requested profiles in the session
   configuration passed to the official follower cameras.

An outer LeRobot-compatible named AVFoundation camera adapter is a possible
future alternative, but it is not part of the first implementation. In either
strategy the follower/frame hub is the sole owner. Do not run
`stream_camera.py` against the same cameras concurrently.

## 13. Dense recording and critical points

### 13.1 Camera ownership and FPS

Configure the physical cameras on the official follower. One
`get_observation()` supplies joint state and the latest frame from each camera.
Fan that observation out to:

1. the live UI;
2. the LeRobot dataset frame builder; and
3. the critical-point/session metadata recorder.

The intended stable identities are global `Arducam-5648-5MP-S-HDR` and wrist
`USB Camera`/the documented localized alias, but the session bridge supplies
numeric OpenCV indices to LeRobot. The live post-connect panels are
authoritative for the current role assignment. Do not open a camera in two
processes.

The official observation returns image arrays but no public source sequence or
source timestamp. Add an outer `CameraFrameEnvelope` with:

```text
camera_role, image_array_reference
delivered_frame_sequence
capture_host_monotonic_ns? and timestamp_source
read_complete_monotonic_ns
observation_sequence
age_ns? and fresh/repeated/unknown state
```

Instrument the camera/frame hub so `delivered_frame_sequence` advances only
when a new background-capture timestamp/frame is observed, not on every
`get_observation()` call. A pinned outer `TimestampingCameraAdapter` must use
the **same frame lock** as the capture buffer to atomically snapshot
`{image_reference, latest_host_timestamp}` and assign the delivered sequence;
reading the image and then reading a timestamp attribute separately can pair
frame N with frame N+1's time. Its normal `read_latest()` returns that exact
image to the follower and exposes the same immutable envelope to
`HardwareIOExecutor`. If a LeRobot version does not permit this atomic adapter,
retain the exact returned image but mark source time/sequence/freshness
`UNKNOWN`; never infer them from a racy attribute read and never fabricate a
hardware exposure timestamp.
Global and wrist frames are latest-frame aligned at the observation tick, not
hardware synchronized.

Select dataset FPS from a fresh measured dual-camera run. A conservative
starting point is 15 FPS unless both cameras are demonstrated to provide fresh
unique frames at the higher target under the current exposure/lighting. Store
delivered-frame/observation/write sequences and explicitly sourced host
monotonic timestamps because the standard LeRobot dataset timestamp is nominal
`frame_index / fps`.

### 13.2 Truthful VLA frame

Reuse `LeRobotDataset`, but define the standard six-joint `action` as the full
**effective post-clip target chosen in response to that observation**, matching
LeRobot's observation-then-action convention. Initialize the command latch from
the measured armed pose. On a sparse write, update only the exact returned
keys; on a rejected or idle decision, carry the prior full vector forward. The
return mapping is the target LeRobot attempted to sync-write, not proof of
servo receipt/execution. Measured state and tracking error are the execution
evidence.

The official record loop normally stores its pre-send action even though it
keeps the returned mapping. This design must instead preserve requested,
post-clip/effective, and measured values separately. Every dataset frame and
controller event also stores `write_performed`, `write_sequence`, exact
`write_keys`, and optional `send_action_return`.

Do not reimplement LeRobot feature ordering/packing. Build the full action
dictionary in official `*.pos` feature names, then call
`lerobot.utils.feature_utils.build_dataset_frame(dataset.features,
action_values, prefix=ACTION)` using `ACTION` from
`lerobot.utils.constants`. Pack observations with the same helper and
`prefix=OBS_STR` (`"observation"`), merge task/declared auxiliary fields, and
call `LeRobotDataset.add_frame()`. This ensures the effective six-value action
uses `dataset.features` ordering rather than dictionary iteration order.

Use two clocks/logs:

- a controller event sidecar records every control tick, accepted/rejected
  intent, IK/limiter state, writes, health, and monotonic times;
- `LeRobotDataset` frames sample controller events at the configured dataset
  FPS and pair each selected observation with the full effective post-clip
  target produced by that event after observing it.

Join them with controller-event, write, observation, and delivered-frame
sequence IDs. Also store `effective_target_at_capture`, meaning the last write
known to precede the host capture time, as auxiliary timing/state context; it
is not the policy action label. If a trustworthy host capture time is
unavailable, use conservative read ordering and mark that auxiliary alignment
quality as `UNKNOWN`; do not imply exposure-level synchronization.

Store the request separately. A dataset frame plus its joined sidecar record
should include:

- raw global and wrist images;
- measured six-actuator state;
- full effective dispatched six-actuator target as the standard action;
- auxiliary effective target at capture plus alignment quality;
- write-performed flag, write sequence/keys, and post-clip return mapping;
- requested Cartesian/tool target;
- accepted achievable Cartesian/tool target and full accepted quaternion;
- IK joint goal and rate-limited commanded setpoint;
- measured FK TCP pose;
- orientation mode, `alpha`, `rho`, free tool azimuth, down-lock heading,
  camera-plane error, camera signed branch, and free camera in-plane yaw;
- jaw velocity intent, desired/commanded jaw units, calibrated open fraction
  when available, and measured jaw units;
- held-key mask and precision profile;
- IK status and residuals;
- rejection/contact/overload event IDs;
- critical-point ID or null;
- task language string;
- monotonic controller, observation, and camera timestamps;
- URDF, motor calibration, jaw mapping, tool-frame, wrist-camera extrinsic,
  camera/cable envelope, camera-boundary, telemetry-profile, and
  controller-configuration hashes.

If adding every auxiliary field to the official dataset feature schema proves
unwieldy, retain standard VLA-compatible image/state/action/task fields there
and write the synchronized extended fields to an immutable per-episode sidecar.
The mapping must use episode/frame indices and camera sequence IDs, not just
wall-clock coincidence.

### 13.3 Critical point

`Space` records an exact controller-event marker and associates it with the
nearest fresh dataset frame inside a configured maximum skew; it never performs
an unsynchronized one-off camera read. If no eligible image exists yet, keep
the marker pending for the next dataset-clock frame or reject it on timeout.
The marker stores:

- measured and accepted TCP transforms;
- measured and commanded joint positions, including continuous jaw position;
- semantic orientation and mode, including camera-plane error/branch when
  applicable;
- controller-event sequence, dataset frame index, delivered-camera sequences,
  timestamp sources, alignment quality, and skew;
- motion-settled status;
- safety assessment and artifact hashes;
- semantic kind: `transit`, `pre_grasp`, `grasp_contact`, `closed`, `lift`,
  `place`, `released`, or custom text;
- exactness: `HARD` or `SOFT` with position/orientation/jaw tolerance.

By default, only a fresh, accepted, settled sample is eligible. A forced marker
must be visibly flagged and is excluded from generation until reviewed.

## 14. Trajectory candidate generation

### 14.1 Inputs and output

Input: an ordered `KeyframeSession`, a generation grid, the current kinematic
and safety artifacts, and a deterministic random seed.

Output: a `TrajectoryBundle` containing:

- immutable source critical points;
- grid and seed;
- every attempted candidate descriptor;
- accepted serialized `MotionPlan` objects;
- rejected descriptors with reason and first failing sample/segment;
- deduplication records;
- model/calibration/config hashes.

The generated bundle is immutable. Later simulation verdicts, review
approvals, and hardware replays go into a separate append-only
`TrajectoryEvaluationLedger` keyed by bundle/candidate hash. Do not mutate a
generation artifact just because evaluation state changed.

### 14.2 Finite generation grid

Start with these declared dimensions:

- interpolation: stop-at-critical-point quintic minimum jerk, or a promoted
  at-least-C2 quintic/B-spline pass-through path for points marked `transit`;
- time scale: configured slow/nominal/fast values;
- dwell: configured values at semantic hard points;
- IK seed/branch: bounded seed library and continuous branch candidates;
- free orientation azimuth: bounded values compatible with semantic elevation
  and roll;
- camera in-plane yaw: bounded values only for camera-plane-aligned/locked
  critical points; yaw remains a free solver dimension rather than a hard
  camera-lock constraint;
- jaw timing: at-marker, configured lead, or configured lag around grasp/release
  markers;
- soft-point tolerance: bounded offsets only for points explicitly marked
  `SOFT`;
- optional simulation-only spatial perturbation, stored in the manifest.

Bound each expansion dimension independently: parameter-grid cells, IK
solutions per keyframe, adaptive free-angle evaluations, graph paths examined,
accepted candidates, wall-clock runtime, and serialized bytes. If any declared
cap is reached before exhaustive traversal, mark the bundle `TRUNCATED` and do
not call it “all”; the normal exhaustive mode fails and asks the operator to
narrow the grid. Store every cap and counter.

Use a layered graph of valid IK solutions at each keyframe and dynamic
programming/enumeration over compatible edges. Deduplicate candidates by a
quantized full joint/jaw trajectory hash, not just by Cartesian waypoint list.

Prototype multi-seed IK, branch selection, and pass-through spline logic exists
in current simulation examples. Promote and test it inside the package; do not
import production behavior from an example file. The existing pass-through
prototype is only C1 and must not be promoted unchanged. Its replacement must
gain at-least-C2 continuity, analytic speed/acceleration validation, jaw
interpolation, camera segment validation, and hardware preflight before real
replay.

### 14.3 Validation pipeline

Every candidate accepted into an executable `MotionPlan` must pass the checks
below. Failed attempts remain rejected descriptors with their first failure:

1. critical-point order and hard/soft tolerances;
2. IK convergence and the mode-appropriate semantic residuals: XYZ plus
   elevation/roll, full straight-down orientation, or camera-plane
   parallelism/signed branch with camera yaw free;
3. joint and jaw ranges with configured margins;
4. analytic polynomial-segment extrema checks for joint/jaw velocity and
   acceleration, including one-sided knot values. A C1 spline is insufficient
   because acceleration can jump; pass-through output must be at least C2;
5. maximum inter-sample target lead and LeRobot relative-target constraints;
6. every camera-boundary pose and curved path, using adaptive subdivision until
   each checked joint chord satisfies the boundary's resolution; physical C/T
   also checks the camera/cable motion envelope;
7. MuJoCo dynamic replay without NaN, divergence, or tracking failure; and
8. start/end-pose and artifact-hash consistency.

Current MuJoCo self-collision warnings are mesh/model artifacts and are not a
certified collision check. Report them separately; do not pretend a successful
replay certifies the mounted wrist camera.

### 14.4 Training-data rule

Never pair a changed trajectory with the original physical camera frames. The
state/action/image tuple would be inconsistent.

- A simulation candidate needs newly rendered simulation observations.
- A physical candidate needs a fresh supervised physical replay recording.
- Candidate provenance and domain (`simulation` or `physical`) must be explicit
  in every episode.

The current MuJoCo scene contains only the robot, floor, and light. It has no
calibrated global/wrist cameras, wrist mount, task object, or grasp scene.
Joint-motion replay is usable now; synthetic VLA image generation requires a
separate calibrated camera/object scene before its pixels are training-ready.

## 15. Replay

### 15.1 Simulation

The UI allows any accepted candidate to be selected and replayed. Run a
headless preflight first, then visual replay through a persistent MuJoCo
session. Show expected versus simulated joint/TCP tracking and the first failed
sample if any. Simulation may replay all **accepted** candidates sequentially
because it does not move physical hardware. Rejected descriptors have no plan
and remain visible only for provenance.

### 15.2 Physical arm

The API can replay any accepted candidate, but real replay is never an unattended
“execute every variant” button. For each selected candidate require:

- matching robot ID and artifact hashes;
- prior successful simulation preflight;
- an approved physical-safe flag;
- a fresh measured start within tolerance;
- live wrist/global cameras and operator heartbeat;
- complete camera-boundary revalidation and, for camera-plane candidates,
  matching approved camera/cable-envelope validation;
- explicit typed confirmation with workspace/power warning;
- pause/abort controls and tracking/telemetry watchdogs.

Execute through the executor-backed safety-wrapped interactive session, not the stock raw
`lerobot-replay` loop, because raw replay does not know this package's camera
boundary, named-pose rules, or interactive fault policy.

Within the interactive process, never give the real follower directly to the
current blocking `LeRobotArmDriver.execute()`. Refactor/reuse its pure plan
validation, timing, start/arrival, camera, and tracking logic in
`ReplayCoordinator`, but diff every plan sample against the effective full
target and route each sparse dispatch through `HardwareIOExecutor` with the
active motion-lease epoch. Pause/abort invalidates that epoch and purges queued
samples. The existing blocking method can remain for standalone workflows; it
is not the interactive replay I/O path.

Record fresh observations during every physical replay. On success, optionally
save it as a new VLA episode linked to the candidate ID. On any fault, do not
automatically fold or return home.

## 16. Core data contracts

Define frozen, versioned models with JSON serialization.

```text
ControlIntent
  sequence, source_time, held_codes
  translation_velocity_C_m_s[3]
  elevation_rate_rad_s, tool_roll_rate_rad_s
  jaw_velocity_units_s
  discrete_events[]

InteractiveTarget
  position_W_m[3]
  orientation_mode
  accepted_orientation_quaternion_xyzw[4]
  elevation_rad, tool_roll_rad, free_azimuth_rad
  down_lock_heading_rad?
  camera_normal_sign?, preferred_camera_in_plane_yaw_rad?
  jaw_position

CommandDecision
  accepted, reason_code, message
  user_desired_target, accepted_achievable_target
  IK_joint_goal?, rate_limited_setpoint?
  effective_dispatched_target, measured_state
  write_performed, write_sequence, write_keys, post_clip_return?
  FK residuals?, safety_assessment?

CameraFrameEnvelope
  camera_role, image_reference, delivered_frame_sequence
  capture_host_monotonic_ns?, timestamp_source
  read_complete_monotonic_ns, observation_sequence, age/freshness

ControllerEvent
  sequence, monotonic_ns, intent, command_decision
  observation/write/camera sequence references, servo_health

ServoHealth
  joint_name, display_name, state
  position, command, tracking_error, velocity
  load_raw, current_raw, temperature_C, voltage_raw, status_raw
  sample_time, sample_age, classifier_version

CriticalPoint
  id, controller_event_sequence, dataset_frame_index
  semantic_kind, exactness/tolerances
  measured/accepted pose, measured/commanded joints, jaw
  mode/orientation, camera plane residual/branch
  camera references, safety/artifact hashes

TrajectoryCandidate
  id, generator parameters, MotionPlan?
  accepted/rejected state, generation validation report

TrajectoryBundle
  source session/keyframes, grid, seed, attempted/accepted/rejected candidates
  caps/counters, artifact hashes, schema version, immutable bundle hash

TrajectoryEvaluationLedger
  bundle/candidate hash
  append-only simulation verdicts, reviews, hardware executions/episodes
```

Reason codes are stable machine-readable enums; messages are operator-facing.
At minimum include `IK_NO_CONVERGENCE`, `IK_SEMANTIC_RESIDUAL`,
`IK_DEADLINE`, `JOINT_LIMIT`, `RATE_LIMIT`, `CAMERA_BOUNDARY`,
`CAMERA_MOTION_ENVELOPE`, `DOWN_LOCK_ACTIVE`,
`CAMERA_PLANE_LOCK_ACTIVE`, `CAMERA_EXTRINSIC_UNAVAILABLE`,
`CAMERA_PLANE_UNREACHABLE`, `PRESET_UNAVAILABLE`, `PRESET_ENTRY_INVALID`,
`START_OUTSIDE_IK_DOMAIN`, `STALE_OBSERVATION`, `STALE_CAMERA`, `SOFTWARE_STOP_TIMEOUT`,
`INPUT_HEARTBEAT_LOST`, `SERVO_OVERLOAD`, `GRIPPER_CONTACT`, and
`ACTION_ALTERED`.

### 16.1 Service interfaces

Keep backend-specific I/O out of frame math, generation, and recording. The
minimum callable contracts are:

```text
PoseConstraintResolver
  latch_from_measured(q, mode) -> InteractiveTarget
  resolve(provisional_target, seed_q) -> CommandDecision

InteractiveSafetyGuard
  validate_measured(q) -> SafetyAssessment
  validate_target(measured_q, target_q, requested_action) -> SafetyAssessment
  validate_plan(plan) -> PlanSafetyReport

HardwareIOExecutor
  connect(config)
  submit_observation(priority, deadline) -> ObservationEnvelope
  submit_sparse_dispatch(validated_action, motion_lease_epoch, priority, deadline)
    -> PostClipDispatch
  invalidate_motion_epoch_and_purge() -> new_motion_lease_epoch
  submit_named_telemetry(register, priority, deadline) -> NamedTelemetrySample
  submit_torque_action(policy, priority, deadline)
  close()

InteractiveSession
  connect_observation_only()
  arm(physical_confirmation)
  observe() -> ObservationEnvelope
  dispatch_sparse_validated(action) -> PostClipDispatch
  execute_plan(plan, confirmation?) -> ExecutionReport
  soft_stop(reason)
  close()

ObservationFrameHub
  publish(observation) -> ObservationEnvelope
  latest() -> ObservationEnvelope
  subscribe_latest(consumer, bounded_capacity)

EpisodeRecorder
  start(task, configuration_snapshot)
  append_controller_event(event)
  append_dataset_frame(observation_envelope, effective_dispatched_target,
    alignment_references)
  mark_critical_point(kind, exactness, tolerances)
  finish() -> EpisodeReference
  abort(reason)

TrajectoryGenerator
  generate(keyframe_session, generation_grid) -> TrajectoryBundle

ReplayCoordinator
  preflight(candidate, backend) -> ReplayEligibility
  replay_simulation(candidate) -> SimulationReport
  replay_hardware(candidate, typed_confirmation) -> ExecutionReport
```

`InteractiveSession.dispatch_sparse_validated()` must not be publicly callable
from the browser layer. A capability/token created by the control owner, or a
narrow module boundary, should make bypassing `InteractiveSafetyGuard`
difficult. `HardwareIOExecutor` is the only object that owns the physical
follower/bus; even internal telemetry code receives no direct bus reference.
Both hardware and simulation sessions return the same observation/action
envelopes so recorder and UI code do not branch on backend.

## 17. Implementation sequence

### Phase 0: artifact and frame verification

- Pin installed LeRobot compatibility.
- Add tool-frame artifact schema and render the model-derived axes.
- Add a wrist-camera-extrinsic artifact schema, calibrate `T_GK`, and verify
  optical-normal sign independently of any display-image rotation.
- Add the camera/cable motion-envelope schema; leave physical C/T disabled
  until a supervised envelope is approved.
- Capture jaw open/close endpoints, direction, and reference jaw angle with no
  object; store the mapping artifact.
- Create/approve telemetry-profile schema without changing servo protection
  registers.
- Capture and review home/fold artifacts; leave shortcuts disabled until then.

### Phase 1: simulation-only interaction

- Add data models, frame math, key router, mode state machine, semantic IK
  adapter with adaptive free-angle refinement, bounded/deadlined IK worker,
  transactional rejection, and online limiter with separate desired/IK/
  commanded/effective/measured states.
- Add persistent MuJoCo stepping/viewer.
- Build the FastAPI browser UI with one control lease, observer clients,
  simulated status, and camera placeholders.
- Verify all keys, focus loss, both lock invariants, camera yaw freedom,
  unreachable behavior, and continuous `[`/`]` jaw motion.

### Phase 2: physical observation and telemetry, no motion

- Add `HardwareIOExecutor` and prove all follower/bus reads/writes are
  serialized before starting official follower/camera observation behind
  explicit connection confirmation.
- Add the operator-confirmed stable-identity-to-OpenCV-index bridge and custom
  camera frame timestamp/sequence envelopes.
- Fan the exact images to UI and recorder.
- Add named servo health with raw values, staleness, profile-based overload,
  and simulated fault injection.
- Verify no raw servo IDs appear in the normal UI.

### Phase 3: supervised live physical motion

- Add shared safety guard and persistent LeRobot session.
- Begin with measured hold and 1 mm fine-mode steps in a cleared workspace.
- Test one axis at a time, then diagonals, orientation, position-only mode,
  point-down, down lock, and unloaded continuous jaw control.
- Validate and approve a supervised camera/cable motion envelope before any
  physical camera-plane level/lock test.
- Verify rejection sends no command and overload/focus/camera faults trigger a
  bounded software stop; measure stopping time/distance.

### Phase 4: recording and critical points

- Integrate official `LeRobotDataset` lifecycle with truthful effective
  dispatched targets, sparse-write metadata, and measured-state evidence.
- Add per-tick controller sidecar, dataset-clock alignment, timestamp/
  sequence provenance, and critical-point timeline.
- Validate an episode in the official dataset visualizer plus this UI.

### Phase 5: candidate generation and replay

- Promote/test branch enumeration and at-least-C2 continuous pass-through
  trajectories with analytic extrema checks.
- Generate bounded bundles and run all in headless/visual MuJoCo.
- Add individually guarded real replay and fresh physical episode capture.
- Add calibrated simulated task cameras/objects before treating simulated
  images as VLA training data.

## 18. Test plan

### 18.1 Unit tests

- every key-down/up mapping, including J-up and continuous `[`/`]`;
- simultaneous `[`+`]` cancels and jaw never leaves bounds;
- WASD diagonal normalization and elapsed-time integration;
- `R_GT` conversion, elevation/roll extraction/reconstruction, singularities;
- `R_GK` conversion, plane-error calculation, signed normal branch, and camera
  in-plane yaw freedom;
- adaptive free-yaw/azimuth refinement does not falsely reject a between-grid
  solution;
- position-only exit latches measured orientation;
- down lock fixes complete world orientation while shoulder pan changes;
- camera-plane lock keeps the planes parallel while allowing in-plane rotation;
- only R exits down lock and only T exits camera lock; delivered Escape requests
  torque-off, while focus/heartbeat loss stops input without changing torque;
- rejected candidate leaves every accepted accumulator unchanged;
- focus/visibility/heartbeat loss clears all held keys;
- semantic joint-to-display-name mapping and no ID leakage;
- overload dwell, hysteresis, stale, contact-versus-overload states;
- deterministic candidate enumeration, cap failure, and deduplication;
- separate candidate expansion/runtime/byte caps and immutable evaluation
  ledger behavior;
- schema round trips and artifact-hash mismatch failures.

### 18.2 Integration tests with fakes

- fake planner succeeds/fails per direction; failed ticks call no driver write;
- jaw-only `[`/`]` skips the unavailable/slow IK worker and dispatches only the
  gripper; a mixed invalid arm+jaw chord dispatches neither;
- deliberately slow/non-cancelable IK returns late and its stale generation is
  discarded without a write;
- concurrent observation, command, and telemetry requests are serialized by
  one fake hardware-I/O executor and respect priority/deadlines;
- fake driver clips a sparse action; recorder updates the full effective
  dispatched target and raises the configured unexpected-clipping fault;
- rejected/no-write dataset ticks retain the effective full target and record
  `write_performed=false`;
- one fake camera observation feeds both UI and dataset with matching delivered
  sequence, while source-time-unavailable is explicitly `UNKNOWN`;
- the timestamping camera adapter cannot pair frame N with frame N+1's
  timestamp under an injected capture-thread race;
- controller and dataset clocks join to the correct preceding write/camera
  sequences;
- slow telemetry never blocks the command deadline;
- overload event names `Wrist pitch`, not an ID, and invokes configured policy;
- replay and teleoperation cannot own motion simultaneously;
- software stop cancels queued replay and meets configured stopping bounds;
- after motion-epoch invalidation, a stale queued dispatch cannot execute after
  the measured-pose hold; only an already in-flight transaction may finish and
  is included in the bound;
- control-client reconnect/takeover never restores keys or interrupted motion,
  but preserves the operator's torque-enable state;
- official `build_dataset_frame()` packs the full effective action in declared
  feature order on write and no-write frames;
- session cleanup occurs on exception and delivered Escape; browser disconnect
  clears the input lease and active transition without requesting torque-off.

### 18.3 Simulation tests

- random held-key sequences remain inside limits;
- each orientation mode and transition preserves its invariant;
- adaptive samples between live locked endpoints stay within the active
  gripper/camera orientation tolerance; injected chord-only violations fail;
- point-down rejection at an unreachable XYZ does not translate the TCP;
- camera-level rejection at an unreachable XYZ does not translate the TCP, and
  a camera-plane-locked path may change in-plane yaw without violating lock;
- all accepted generated candidates satisfy continuous limits and replay
  deterministically;
- spline analytic between-sample extrema and adaptive curved camera checks find
  injected failures missed by coarse sampling;
- camera-boundary checks are exercised with known safe/hazardous joint paths;
- continuous jaw targets actuate the modeled moving jaw, holding U decreases
  model-verified aperture, and holding O increases it.

### 18.4 Staged hardware acceptance

1. UI/cameras only, then telemetry only.
2. Torque-off pose reads and semantic label verification.
3. Explicitly armed measured hold.
4. Fine 1 mm XYZ motions, one direction at a time.
5. Small elevation/roll motions far from the known camera/base contact region.
6. Position-only toggle with no snap.
7. Point-down and lock only after simulation and camera-boundary preflight.
8. Camera-plane level and lock only after `T_GK` **and** the camera/cable motion
   envelope are approved; verify the plane stays horizontal while in-plane
   rotation is free but wrist/cable bounds and branch hysteresis hold.
9. `[`/`]` unloaded jaw motion; then supervised soft-object contact classification.
10. One dense recording with critical points.
11. One simulation-approved candidate replayed physically under supervision.

Never test every generated candidate automatically on hardware.

### 18.5 Physical Y-jog validation (2026-08-05)

The current controller was validated on the Waveshare follower after restarting
the physical server so it loaded the bounded Cartesian-step backoff.  The
previously failing measured region was approximately `X=230 mm`, `Y=2 mm`,
`Z=196 mm`; both `A` (+Y) and `D` (-Y) then produced accepted sparse setpoints.
At that region the controller reported `OK` with a `0.500x` Cartesian IK step
backoff instead of rejecting and retaining the entire coarse increment.

A supervised elevated sweep reached approximately `Y=+156 mm` and
`Y=-152 mm`.  The global and wrist views were monitored throughout, all six
named actuators remained `NORMAL`, and no servo protection status was reported.
The arm was returned through the preflighted full-Home transition and left at
approximately `X=283 mm`, `Y=-2 mm`, `Z=119 mm` with torque enabled.  This is a
specific hardware acceptance observation, not a claim that every X/Z/orientation
combination can reach the same Y range.

If a running dashboard still emits the older no-backoff rejection at this pose,
restart that physical-server process from the project environment before
changing IK parameters.  A source edit or passing offline test does not update
an already-running Python process.

### 18.6 Extreme-orientation XY and camera-I/O validation (2026-08-05)

At the measured pose `shoulder_pan=6.15 deg`, `shoulder_lift=-61.71 deg`,
`elbow_flex=57.19 deg`, `wrist_flex=72.75 deg`, and
`wrist_roll=-152.04 deg`, an offline sweep reproduced the reported boundary:
the elevation-and-roll-constrained IK could solve sub-millimetre positive X/Y
steps but rejected the larger maximum-profile increment.  Maximum-speed
Cartesian ticks may be 20 mm, so the bounded translation retry now continues
through `0.5`, `0.25`, `0.125`, `0.0625`, `0.03125`, and `0.015625` of the
requested tick.  Every retry still passes the same semantic-orientation,
joint-limit, online-rate, and camera-boundary checks; the change only exposes a
valid smaller step instead of falsely reporting that no motion is possible.

A supervised physical check was performed from an elevated Home region rather
than recreating the earlier approximately 65 mm tool height.  Positive X
produced consecutive accepted sparse setpoints.  Positive Y advanced the
measured tool position from approximately `Y=0.4 mm` to `Y=9.2 mm`; accepted
ticks included both direct `OK` results and `OK` after `0.500x` Cartesian IK
backoff.  The arm was then returned by the preflighted Home transition to
approximately `X=280 mm`, `Y=3 mm`, `Z=112 mm`, with torque enabled and all six
actuators reporting no protection fault.

The same run exposed an independent control-path problem: repeated
`OpenCVCamera(2)` read-thread failures could make synchronous camera recovery
occupy the serialized follower-I/O executor long enough to time out motor
observation and dispatch.  Automatic camera reconnect is now deferred while a
motion lease is active.  The failed feed remains visibly marked and can be
retried with that camera card's Apply button, while joint observation and arm
commands continue without changing torque state.

Later live diagnosis identified why source 2 repeatedly stopped. The macOS
factory forced MJPG even though AVFoundation rejected it; the mounted camera
then entered a 640x480 mode that produced only `status=False`. On Darwin the
factory now leaves FOURCC unset and uses the camera's supported 1920x1080 mode.
The corrected source-2 feed stayed fresh for more than 30 seconds and throughout
the Fold transition, while the global source-1 feed, follower connection, and
torque state remained intact.

## 19. Acceptance criteria

The feature is complete only when all of the following are demonstrated:

- Holding each requested key produces the documented world/tool motion and
  releasing it stops further setpoint advance without relying on key repeat.
- `[`/`]` provide gradual, reversible jaw-position control, not an open/closed
  toggle.
- Position-only and elevation/roll modes switch without an orientation jump.
- Straight-down world roll remains fixed through base rotation, and only the
  explicit lock toggle restores orientation control.
- Wrist-camera plane lock keeps the calibrated physical image plane parallel
  to world XY through translation, allows in-plane yaw to change, and only its
  explicit lock toggle restores other orientation controls.
- A pose unreachable under the active orientation produces no actuator write,
  no target accumulation, and a nonblocking named reason.
- Home/fold/down/camera-level actions use preflighted trajectories and cannot
  run from stale artifacts.
- The UI shows the same delivered camera-frame envelope recorded in the episode
  and clearly marks stale/unknown timing without claiming hardware sync.
- All six actuator health indicators use robot-part names; a simulated or safe
  injected overload identifies the correct part and applies dwell/hysteresis.
- Recorded standard action equals the full effective post-clip target for the
  interval, with write metadata; measured state remains execution evidence and
  requested Cartesian intent is retained separately.
- Critical points reference exact controller events and bounded-skew dataset
  frames and include jaw/orientation/camera/provenance data.
- Candidate generation is exhaustive for its saved finite grid, deterministic,
  capped, deduplicated, and produces explicit rejection reports.
- Every accepted candidate can be replayed in simulation; any individually
  approved accepted candidate can enter guarded physical replay and records
  fresh observations.
- Camera-boundary, heartbeat, tracking, telemetry, and cleanup faults are
  tested without claiming general collision certification.

## 20. Open verification items before implementation

These are empirical checks, not missing product decisions:

1. Confirm the rendered/model-derived `T` axes against the physical jaw and
   save the tool-frame artifact.
2. Calibrate and physically validate wrist-camera `T_GK`, optical-axis sign,
   mount identity, and camera resolution before simulated C/T or physical
   envelope work.
3. Build and approve a camera/cable physical motion envelope before hardware
   C/T; optical calibration alone is insufficient.
4. Verify jaw open/close endpoints, `[`/`]` direction, and optional aperture mapping
   with very small unloaded motions.
5. Decode the exact Feetech `Status` semantics for the installed motor models
   and firmware; collect idle/normal telemetry before assigning overload
   thresholds.
6. Capture and approve canonical per-robot home and fold entry regions,
   anchors, trajectories, calibrated physical bounds, and gripper policy.
7. Re-measure fresh dual-camera FPS under recording lighting and select dataset
   FPS accordingly.
8. Decide the physical overload fail-safe per joint after considering motor
   protection versus arm/camera/object sag; do not bury this in UI code.
9. Measure the worst-case software-stop time/distance for each enabled speed
   profile while retaining physical power/E-stop access.
10. Calibrate and add simulated wrist/global cameras and task objects before
   using MuJoCo frames as synthetic VLA observations.
