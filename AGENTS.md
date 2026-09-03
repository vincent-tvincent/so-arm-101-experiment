# SO-ARM101 LeRobot Project Guide

## Project scope

This workspace is the control and documentation project for a split-host
Waveshare SO-ARM101 leader/follower setup using Hugging Face LeRobot. The
leader remains attached to the Mac, while the follower, global camera, wrist
camera, physical runtime, and datasets live on the Tailscale-connected Linux
host. It covers hardware bring-up, motor configuration and calibration,
teleoperation, camera streaming, demonstration recording, dataset inspection,
training, and policy evaluation.

The `lerobot/` directory is a separate, nested Git repository and is ignored by
this repository. Treat it as an external dependency/source checkout. Do not
modify it unless the user explicitly asks for a LeRobot source change, and keep
any such commits in that nested repository.

## Start every task with the documentation

Before making assumptions, running hardware commands, or changing this project:

1. Read all relevant files in `doc/`, beginning with:
   - `doc/hardware-detection.md`
   - `doc/lerobot-basic-commands.md`
2. Check the live environment and hardware state when facts may have changed.
   USB device paths, camera indices, installed LeRobot versions, connections,
   and calibration state can be transient.
3. Prefer the documented local workflow and repair it from observed evidence
   before proposing a different setup.

## Keep `doc/` current

Actively update the relevant file in `doc/` whenever work produces meaningful,
reusable progress or observations. Examples include:

- a verified hardware identity, port mapping, camera profile, or calibration;
- a command that succeeds or fails in this specific environment;
- a diagnosed failure, its evidence, and a tested fix or workaround;
- a safety constraint, version-specific behavior, or important parameter;
- a completed workflow milestone or a newly discovered next step.

Documentation updates should be concise, dated when time matters, and based on
observed evidence. Include exact commands, versions, paths, and error messages
when they are useful for reproducing the result. Clearly distinguish verified
facts from hypotheses or untested suggestions. Revise stale guidance rather
than leaving contradictory instructions, and create a focused new file in
`doc/` when no existing document is a natural home.

Do not add noise for routine file inspection, repeated unchanged results, or
speculation that does not help a future agent or user.

## Hardware safety

- Assume commands can move physical hardware. Before motion, verify the intended
  leader/follower device, clear the workspace, and preserve access to power.
- Power off before connecting or disconnecting servo cables.
- Do not force joints through mechanical stops.
- Recheck serial ports after reconnection instead of blindly trusting saved
  `/dev/cu.usbmodem...`, `/dev/ttyACM...`, or `/dev/video...` paths. On Linux,
  use the stable `/dev/serial/by-id/` and `/dev/v4l/by-id/` identities below.
- Treat the network as untrusted, delay-prone input. Never queue remote leader
  poses for later execution, compare monotonic clocks across hosts, auto-arm,
  or resume motion after reconnect. A stale or invalid remote source must stop
  setpoint advancement on the follower; resumption requires fresh input and
  the normal leader pickup/gripper-clutch gates.
- Ask before destructive dataset operations, recalibration that overwrites a
  working setup, or autonomous policy execution when the user's intent is not
  explicit.

## Host roles and verified environment

These facts were rechecked on September 3, 2026. Tailscale addresses, kernel
versions, device nodes, permissions, and camera performance can change; verify
live state before relying on them.

### Mac leader host

- Workspace: `/Users/vincentpu/Library/CloudStorage/OneDrive-个人/so-arm`
- Python environment: `.venv`
- Tailscale IPv4 last verified: `100.88.71.113`
- Host: MacBook Pro `MacBookPro18,1`, Apple M1 Pro, 10 CPU cores, 16-core
  integrated GPU, 16 GB unified memory, macOS 26.5 (`25F71`), arm64.
- Role: leader serial sampling and operator client. The Mac must not assume it
  owns the remote follower, cameras, torque, or final command dispatch.
- Leader logical ID: `waveshare_leader`
- Leader calibration: `calibration/so_leader/waveshare_leader.json`
- Current leader callout path: `/dev/cu.usbmodem5B3D0428551`
- Stable leader USB identity: product `USB Single Serial`, serial
  `5B3D042855`, VID:PID `1a86:55d3`.

Use parallel execution where practical for builds and tests, while respecting
the Mac's 16 GB unified-memory limit.

### Linux follower host

- Tailscale DNS: `blue-lobster-ms-7c77.tail521c60.ts.net`
- Tailscale IPv4 last verified: `100.110.26.36`
- SSH user and hostname: `blue-lobster@blue-lobster-MS-7C77`
- OS: Ubuntu 26.04 LTS, Linux `7.0.0-28-generic`, x86_64.
- Hardware: MSI `MS-7C77`; Intel Core i9-10850K, 10 cores / 20 threads;
  30 GiB RAM; NVIDIA GeForce RTX 3080. VRAM was not re-measured because the
  NVIDIA runtime is currently unhealthy.
- GPU status: the card is detected, but `nvidia-smi` currently fails with an
  NVIDIA driver/library version mismatch: the loaded kernel module reported
  `580.159.03`, while the installed user-space/module package reported
  `580.173.02`. CPU control and offline tests are usable; do not claim GPU
  training readiness until this is repaired and rechecked.
- Workspace: `/run/media/blue-lobster/disk3/so-arm-101`
- The workspace disk is exFAT. Keep the Python environment on ext4 at
  `/home/blue-lobster/p2/venvs/so-arm-101`; do not create a normal symlink-based
  virtual environment inside the exFAT checkout.
- Installed deployment baseline: Python 3.12.13, LeRobot 0.6.0, CPU PyTorch
  2.11.0, NumPy 2.2.6, Placo 0.9.15, and Pinocchio 3.4.0. Placo currently
  requires `cmeel==0.60.1`, `cmeel-urdfdom==4.0.1`, and
  `cmeel-tinyxml2==10.0.0` in this environment.
- Role: follower I/O, torque state, measured observations, IK and safety
  validation, final dispatch, both cameras, recordings, and the physical
  dashboard/runtime.
- Follower logical ID: `waveshare_follower`
- Follower calibration: `calibration/so_follower/waveshare_follower.json`
- Stable follower serial path:
  `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B61036892-if00`
- Stable follower USB identity: product `USB Single Serial`, serial
  `5B61036892`, VID:PID `1a86:55d3`.
- Stable global-camera capture path:
  `/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam-5648-5MP-S-HDR_SN0001-video-index0`
  (product `Arducam-5648-5MP-S-HDR`, serial `SN0001`, VID:PID `0c40:0454`).
- Stable wrist-camera capture path:
  `/dev/v4l/by-id/usb-CN02KX4NLG0004ABK00_USB_Camera_CN02KX4NLG0004ABK00-video-index0`
  (product `USB Camera`, serial `CN02KX4NLG0004ABK00`, VID:PID `1e45:0209`).
- The matching `video-index1` nodes are secondary V4L interfaces, not the
  preferred capture identities. Never persist `/dev/video0` or `/dev/video2`
  as stable identity.
- The global 1280x720 MJPEG request advertised 30 FPS but delivered about
  17 FPS in the current lighting. The wrist camera delivered 25 FPS at
  1920x1080 MJPEG and 30 FPS at 640x480 MJPEG. A simultaneous five-second read
  delivered about 17/25 FPS at global 1280x720 and wrist 1920x1080.
- After applying the documented Linux low-light profile to the global camera
  (manual exposure, raw exposure `1500`, dynamic frame rate `0`, gain `100`),
  both cameras delivered `149` frames in `5.00 s` concurrently at 640x480
  MJPEG. The central global task region was visible, but the unlit background
  remained dark; reapply and visually verify the profile after camera reconnect.
- The current global-camera state was subsequently restored to automatic
  exposure with dynamic frame rate `1` and gain `0`. At 640x480 it delivered
  about 17 FPS but produced the better-balanced image: mean grayscale `104.07`,
  `1.76%` below 16, and no pixels above 245. Treat the manual low-light result
  above as an available high-rate profile, not the current setting.
- After a concentrated task light was added, the current global-camera setting
  changed again to manual exposure `500`, gain `0`, and dynamic frame rate `0`.
  It delivered `149` frames in `5.00 s` at 640x480. The lit task objects are
  visible with `2.47%` center highlight clipping, but the background is dark.
  Do not reuse the old `1500/100` low-light profile under this lamp; it clipped
  `53.92%` of the center region.
- After that concentrated light was removed or reduced, `500/0` became nearly
  black. The current global-camera state is restored to manual exposure `1500`,
  gain `100`, and dynamic frame rate `0`. It delivered `149` frames in `5.00 s`
  at 640x480; task objects are visible, with `5.31%` full-frame highlight
  clipping on the white surface.

The `blue-lobster` user is now a member of `dialout`; a fresh SSH login verified
read/write access to the stable follower serial path. Do not weaken
`/dev/ttyACM0` permissions, and recheck group membership and access after host
or udev changes before any follower connection.

Use up to 20 CPU threads where the workload supports safe parallelism, while
respecting the 30 GiB RAM limit. Do not use the GPU until its driver state is
verified.

## Split-host deployment boundary

- The outer project tracks GitHub remote
  `git@github.com:vincent-tvincent/so-arm-101-experiment.git`.
- `SO-ARM100/` is an ignored external checkout; the Linux deployment currently
  uses commit `fda892cba81032c46c40976a48c9ceadbf40a9ca` for the model assets.
- `lerobot/` is an ignored external source checkout; the Linux deployment
  currently uses commit `e40b58a8dfa9e7b86918c374791599d070518d11`, while
  runtime imports come from the pinned LeRobot 0.6.0 environment.
- Source changes belong in the outer repository unless the user explicitly
  requests an upstream LeRobot change. Deploy reviewed outer-repository
  changes through Git; do not hand-edit divergent copies on the two hosts.
