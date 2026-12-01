# SO-ARM101 with LeRobot

This repository is the local control, experimentation, and documentation
workspace for a Waveshare SO-ARM101 leader/follower setup using Hugging Face
LeRobot. The current deployment splits the Mac-hosted leader from a
Linux-hosted follower, cameras, dashboard, and dataset runtime over Tailscale.

The project covers:

- hardware detection and motor setup;
- leader and follower calibration;
- leader-to-follower teleoperation;
- Arducam discovery and local camera streaming;
- demonstration recording and dataset inspection;
- policy training, evaluation, and physical-robot testing.

## Repository boundary

The [`lerobot/`](lerobot/) directory is a separate nested Git repository that
contains the LeRobot source checkout. It is intentionally ignored by this
repository. Changes to LeRobot itself belong in that nested repository; this
repository tracks the surrounding SO-ARM101 scripts, notes, configuration, and
workflow documentation.

## Start here

For a browser-trusted Pi dashboard over Tailscale, follow the
[Station HTTPS certificate guide](https://github.com/vincent-tvincent/soarm-station-runtime/blob/main/docs/tailscale-https.md).

Read the project documentation before running hardware commands:

- [`doc/hardware-detection.md`](doc/hardware-detection.md) records the verified
  local hardware identities and serial-port mapping.
- [`doc/lerobot-basic-commands.md`](doc/lerobot-basic-commands.md) is the main
  command reference for environment setup, motor IDs, calibration,
  teleoperation, cameras, recording, replay, and dataset visualization.
- [`doc/split-host-remote-control.md`](doc/split-host-remote-control.md) is the
  authenticated Mac-leader/Linux-follower deployment and preflight guide.
- [`AGENTS.md`](AGENTS.md) defines the working and documentation expectations
  for coding agents in this repository.

The normal bring-up sequence is:

```text
detect ports
-> assign unique motor IDs
-> calibrate leader and follower
-> test teleoperation
-> configure and test the camera
-> record and inspect demonstrations
-> train and evaluate a policy
```

## Mac leader setup

The Mac leader workspace uses the local `.venv` Python environment. For the
Linux follower environment and current two-host launch, use
[`doc/split-host-remote-control.md`](doc/split-host-remote-control.md).

```bash
cd "/Users/vincentpu/Library/CloudStorage/OneDrive-个人/so-arm"
source .venv/bin/activate
python -c 'import importlib.metadata as m; print(m.version("lerobot"))'
```

Verify the installed LeRobot version rather than assuming it. For motor-only
work, the Feetech extra is sufficient; recording, replay, and dataset tools may
require the full command extras documented in
[`doc/lerobot-basic-commands.md`](doc/lerobot-basic-commands.md).

## Known hardware

The documented setup includes:

| Device | Active host | Last verified stable identity |
| --- | --- | --- |
| SO-ARM101 leader | Mac | USB serial `5B3D042855`; current `/dev/cu.usbmodem5B3D0428551` |
| SO-ARM101 follower | Linux | `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B61036892-if00` |
| Global camera | Linux | `Arducam-5648-5MP-S-HDR`, USB serial `SN0001` |
| Wrist camera | Linux | `USB Camera`, USB serial `CN02KX4NLG0004ABK00`, USB `1e45:0209` |

Serial device paths and camera indices can change after reconnecting hardware.
Re-detect them before setup, calibration, recording, or motion when the live
state is uncertain.

## Quick-run cookbook

The commands below preserve the earlier one-host bring-up workflow. They are
useful for diagnostics, but the active split-host deployment uses the separate
guide linked above. Start Mac-side commands from the workspace root:

```bash
cd "/Users/vincentpu/Library/CloudStorage/OneDrive-个人/so-arm"
source .venv/bin/activate
```

Check which LeRobot installation is active:

```bash
command -v python
command -v lerobot-teleoperate
python -c 'import sys, importlib.metadata as m; print(sys.executable); print(m.version("lerobot"))'
```

The executable paths should begin with this workspace's `.venv/` directory.
The commands documented here were verified against LeRobot `0.6.0`.

### 1. Install the required packages

Motor setup, calibration, and teleoperation:

```bash
python -m pip install "lerobot[feetech]"
```

Recording, replay, and dataset visualization in addition to motor control:

```bash
python -m pip install "lerobot[core_scripts,feetech]"
```

### 2. Recheck the connected hardware

List the current SO-ARM serial devices:

```bash
ls -l /dev/cu.usbmodem*
```

Interactively identify a controller by unplugging it when prompted:

```bash
lerobot-find-port
```

Expected mapping from the last verified unplug test:

```text
leader:   /dev/cu.usbmodem5B3D0428551
follower: /dev/cu.usbmodem5B610368921
```

Do not assume these paths are permanent. If either path changed, substitute the
live result in every command below.

### 3. Assign initial servo IDs

Do this only for new servos whose IDs have not been configured. Power off
before changing servo connections, and connect exactly one servo to the
controller at each prompt. Factory-default servos share ID 1 and cannot be
configured safely as an unconfigured daisy chain.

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

The expected IDs are:

```text
1 shoulder_pan/base
2 shoulder_lift
3 elbow_flex
4 wrist_flex
5 wrist_roll
6 gripper
```

Do not rerun ID setup merely because a wired arm temporarily reports missing
motors. First inspect power and the daisy-chain cable immediately after the
last detected motor.

### 4. Calibrate the follower and leader

Clamp or stabilize both arms, clear the workspace, and keep access to power.
Move all joints near the middle of their safe ranges when prompted, then sweep
each requested joint through its complete safe range without forcing a stop.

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

Keep the calibration IDs `waveshare_follower` and `waveshare_leader` unchanged
in later commands. Recalibration overwrites a working reference and should not
be performed casually.

### 5. Run leader-to-follower teleoperation

Start with a stable 60 Hz target:

```bash
.venv/bin/lerobot-teleoperate \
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

Stop with `Ctrl+C`. Increase `--fps` gradually only after a sustained stable
test. The value is a maximum, not a guaranteed rate, and higher values can make
an unreliable servo bus fail more often.

For Ghostty or other terminals, ensure every multiline continuation backslash
is the final character on its line. A one-line equivalent avoids invisible
trailing-space problems:

```bash
.venv/bin/lerobot-teleoperate --robot.type=so101_follower --robot.port=/dev/cu.usbmodem5B610368921 --robot.id=waveshare_follower --robot.calibration_dir=calibration/so_follower --teleop.type=so101_leader --teleop.port=/dev/cu.usbmodem5B3D0428551 --teleop.id=waveshare_leader --teleop.calibration_dir=calibration/so_leader --fps=60 --display_data=false
```

### 6. Find and preview both cameras

Grant the terminal application access under **System Settings > Privacy &
Security > Camera**. The stable identities are
`Arducam-5648-5MP-S-HDR` (`SN0001`) for the global camera and `USB Camera`
(`CN02KX4NLG0004ABK00`) for the wrist camera:

```bash
lerobot-find-cameras opencv \
  --record-time-s 6 \
  --output-dir outputs/captured_images
```

Start the side-by-side browser stream. The global camera uses `1280x720` and
the wrist camera uses the lower-latency `640x480` profile. FFmpeg opens both
AVFoundation device names directly, avoiding any cross-backend index mapping:

```bash
.venv/bin/python stream_camera.py \
  --camera "Arducam-5648-5MP-S-HDR" "USB Camera" \
  --resolution 1280x720 640x480 \
  --fps 30 \
  --quality 70 \
  --port 8000
```

Open <http://127.0.0.1:8000> to see both views and stop the streams with
`Ctrl+C`. The `--camera` option accepts either quoted device names, such as
`--camera "Arducam-5648-5MP-S-HDR" "USB Camera"`, or temporary indices, such
as `--camera 1 0`. On Chinese-language macOS, `USB相机` is accepted as an alias
for `USB Camera`. Manual indices are deliberately not assigned global/wrist
labels unless explicit `--label` values are also supplied. Lowering
`--quality` reduces JPEG work and bandwidth without lowering capture
resolution. A single `--resolution`, or the legacy `--width` and `--height`
pair, still applies one shared resolution to every selected camera. Do not run
this preview while LeRobot is trying to open either camera.

### 7. Teleoperate with the wrist camera

Replace `<WRIST_CAMERA_INDEX>`:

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

`backend: 1200` selects AVFoundation on macOS. The wrist camera's verified
`640x480` profile delivers about 30 fps; its `1280x720` profile delivered about
10 fps. The camera capture rate and the robot control/dataset rate are separate
settings.

### 8. Record demonstrations

This requires `lerobot[core_scripts,feetech]`. Replace `<HF_USER>`,
`<DATASET_NAME>`, `<TASK_DESCRIPTION>`, and `<WRIST_CAMERA_INDEX>`:

```bash
lerobot-record \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921 \
  --robot.id=waveshare_follower \
  --robot.cameras='{wrist: {type: opencv, index_or_path: <WRIST_CAMERA_INDEX>, width: 640, height: 480, fps: 30, fourcc: MJPG, backend: 1200}}' \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.usbmodem5B3D0428551 \
  --teleop.id=waveshare_leader \
  --dataset.repo_id=<HF_USER>/<DATASET_NAME> \
  --dataset.single_task="<TASK_DESCRIPTION>" \
  --dataset.fps=30 \
  --dataset.episode_time_s=60 \
  --dataset.reset_time_s=30 \
  --dataset.num_episodes=50 \
  --dataset.push_to_hub=false \
  --dataset.streaming_encoding=true \
  --display_data=true
```

Useful recording keys:

| Key | Action |
| --- | --- |
| Right Arrow | Finish the current episode/reset phase early |
| Left Arrow | Cancel and rerecord the current episode |
| Escape | End cleanly and finalize the dataset |

Start with `--dataset.push_to_hub=false`. Enable uploading only after choosing
the intended Hugging Face account, repository name, and visibility.

### 9. Visualize a recorded episode

Replace the placeholders with the same dataset identity used for recording:

```bash
lerobot-dataset-viz \
  --repo-id <HF_USER>/<DATASET_NAME> \
  --episode-index 0 \
  --display-mode rerun \
  --mode local
```

For a local dataset stored at a custom location, also pass:

```bash
--root /path/to/local/dataset
```

### 10. Replay an episode on the follower

Replay causes physical motion. Verify that the dataset, calibration convention,
robot position, and workspace match the original recording.

```bash
lerobot-replay \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921 \
  --robot.id=waveshare_follower \
  --dataset.repo_id=<HF_USER>/<DATASET_NAME> \
  --dataset.episode=0 \
  --play_sounds=true
```

Keep access to power throughout replay.

### 11. Run the offline FK/IK validation

This does not connect to or move the physical robot:

```bash
python scripts/test_so101_kinematics.py
```

Expected result:

```text
Result: PASS
```

Optional solver and tolerance overrides:

```bash
python scripts/test_so101_kinematics.py \
  --iterations 40 \
  --position-tolerance-mm 0.5 \
  --rotation-tolerance-deg 0.5
```

Use a different URDF only intentionally:

```bash
python scripts/test_so101_kinematics.py \
  --urdf SO-ARM100/Simulation/SO101/so101_old_calib.urdf
```

Passing this numerical test does not validate collision safety or authorize
physical motion. See
[`doc/so101-fk-ik-readme.md`](doc/so101-fk-ik-readme.md) for joint conventions
and the complete safety boundary.

### 12. Use the installable Cartesian motion package

The `so101_motion/` package accepts one XYZ target or an ordered XYZ waypoint
series and returns the same serializable, timestamped `MotionPlan` for the
LeRobot follower or MuJoCo:

```bash
.venv/bin/python -m pip install --no-build-isolation --no-deps -e so101_motion
.venv/bin/python so101_motion/examples/plan_and_simulate.py
.venv/bin/mjpython so101_motion/examples/plan_and_simulate.py --viewer
.venv/bin/mjpython \
  so101_motion/examples/sweep_sphere_circles_mujoco.py --viewer
.venv/bin/mjpython \
  so101_motion/examples/sweep_largest_fast_sphere_mujoco.py --viewer
.venv/bin/mjpython \
  so101_motion/examples/sweep_largest_fast_horizontal_circle_mujoco.py \
  --viewer
```

The viewer command plays in real time and keeps the final pose visible until
you close the MuJoCo window. The simulation-only example now uses five
50 mm diagonal XYZ excursions and returns through center after each one. Its
ten Cartesian legs total exactly 500 mm, every leg changes all three axes,
and the overall workspace spans are 80 mm X, 64 mm Y, and 80 mm Z.

The separate sphere-sweep example starts near a 60 mm-diameter sphere's
positive-X pole, draws five closed latitude circles with 16 pass-through
segments each, connects them along one meridian, and ends at the opposite
pole. A continuous-velocity cubic joint spline rounds the Cartesian polygon
instead of stopping at each point. The default 87-target profile is
simulation-only.

The separate `sweep_largest_fast_sphere_mujoco.py` launcher selects the
largest and fastest bounded profile verified in this simulation workflow:
a 45 mm radius, 100 mm/s Cartesian chord-speed target, and a sphere center
shifted 15 mm outward. It completes in 33.400 seconds. These are verified
demo bounds, not certified physical-arm limits.

For a single plane perpendicular to world Z, the horizontal-circle example
draws a 160 mm-radius circle at world Z = +62 mm. It uses multiple official
LeRobot IK seeds and selects the minimum-total-joint-motion closed branch
before maximum-speed spline timing. A 160.5 mm trial had no valid inner-point
IK candidate under the five-degree model margin.

The local wrist-camera/base-joint contact boundary is stored at
`calibration/wrist_camera/waveshare_follower_base_contact.json`. It compares
the gripper pose relative to the rotating `shoulder_link` frame, so
`shoulder_pan` rotation alone does not change the result. The localized
position/downward limit is active only on the measured dangerous wrist-roll
arc from +35.033° to +151.604°. The endpoints are the two manually positioned
mechanical danger edges, separated by 116.571° on the shorter arc. Run its
offline self-check with:

```bash
.venv/bin/python \
  so101_motion/examples/check_wrist_camera_boundary.py
```

See [`so101_motion/README.md`](so101_motion/README.md) for the API, optional
speed/acceleration/orientation parameters, official-LeRobot comparison,
simulation driver, physical driver, and mounted-wrist-camera safety gates.

The first simulation-only interactive-control slice can also be launched with:

```bash
.venv/bin/python -m pip install --no-build-isolation \
  -e "so101_motion[simulation,interactive-ui]"
.venv/bin/mjpython -m so101_motion.interactive.server
```

It prints a token-authenticated loopback URL and cannot connect to physical
hardware. See
[`doc/interactive-vla-teleoperation-design.md`](doc/interactive-vla-teleoperation-design.md)
for the implemented checkpoint and the remaining camera, telemetry, recording,
trajectory-generation, and guarded hardware phases.

### 13. Open the official robot models

Static URDF visualization in Rerun:

```bash
rerun SO-ARM100/Simulation/SO101/so101_new_calib.urdf
```

MuJoCo MJCF scene:

```bash
python -m mujoco.viewer \
  --mjcf="/Users/vincentpu/Library/CloudStorage/OneDrive-个人/so-arm/SO-ARM100/Simulation/SO101/scene.xml"
```

Use Rerun for the URDF and MuJoCo for `scene.xml`; the latter is MJCF, not
URDF.

### 14. Train and evaluate a policy

Training and evaluation are intentionally not represented by one generic
command because their required parameters depend on the selected policy,
dataset, checkpoint, compute device, and whether evaluation will move the
physical robot. Inspect the installed version before constructing a run:

```bash
lerobot-train --help
lerobot-rollout --help
lerobot-eval --help
```

Use the 10-core M1 Pro where the workload supports parallel CPU workers, but
keep memory-heavy jobs within the Mac's 16 GB unified-memory limit. Confirm
before starting autonomous physical policy execution.

## Common failure signatures

| Message or symptom | Meaning and first action |
| --- | --- |
| `Incorrect status packet` | Malformed/colliding servo reply. Check short three-wire cables, connectors, stable 12 V power, and loop rate. |
| `There is no status packet` | The servo bus stopped responding. Check controller-to-base wiring, power, USB, and LEDs. |
| Only IDs `1..N` are found and all later IDs are missing | The daisy-chain break is probably immediately after ID `N`. Power off and inspect that cable first. |
| `command not found: --robot.type=...` | A multiline shell continuation failed, usually because spaces follow `\`. Use the one-line command. |
| Camera access denied | Enable camera permission for the terminal application in macOS settings. |
| `datasets is required but not installed` | Install `python -m pip install "lerobot[core_scripts,feetech]"`. |
| Calibration not found | Reuse the exact IDs `waveshare_follower` and `waveshare_leader`. |

For complete parameter tables and defaults, see
[`doc/lerobot-basic-commands.md`](doc/lerobot-basic-commands.md).

## Documentation is part of the work

Meaningful, reusable progress belongs in `doc/`. Update the relevant document
when work verifies a command, hardware identity, calibration, failure mode,
tested fix, safety constraint, or workflow milestone. Record exact commands,
versions, paths, and errors when they help reproduce the result, and clearly
separate verified facts from hypotheses.

Avoid documenting routine inspection, unchanged repetitions, or unsupported
speculation. Revise stale guidance instead of leaving contradictory advice.

## Hardware safety

Commands in this project can move a physical robot.

- Confirm the intended leader and follower before enabling motion.
- Clamp or stabilize the robot and clear its workspace.
- Keep access to power while testing.
- Power off before connecting or disconnecting servo cables.
- Never force a joint through a mechanical stop.
- Treat replay and autonomous policy evaluation as physical motion, not as
  read-only software tests.

## Repository layout

```text
.
|-- AGENTS.md          Agent guidance and documentation policy
|-- README.md          Project overview
|-- doc/               Durable setup notes and verified observations
|-- scripts/           Local offline validation and utility scripts
|-- so101_motion/      Installable XYZ planning and execution package
|-- SO-ARM100/         Official SO-ARM model and simulation assets
|-- lerobot/           Separate ignored LeRobot Git repository
|-- stream_camera.py   Local browser-based camera preview
`-- .venv/             Local Python environment
```
