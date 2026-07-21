# SO-ARM101 LeRobot Project Guide

## Project scope

This workspace is the local control and documentation project for a Waveshare
SO-ARM101 leader/follower setup using Hugging Face LeRobot on macOS. It covers
hardware bring-up, motor configuration and calibration, teleoperation, camera
streaming, demonstration recording, dataset inspection, training, and policy
evaluation.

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
  `/dev/cu.usbmodem...` paths.
- Ask before destructive dataset operations, recalibration that overwrites a
  working setup, or autonomous policy execution when the user's intent is not
  explicit.

## Local environment

- Workspace: `/Users/vincentpu/Library/CloudStorage/OneDrive-个人/so-arm`
- Python environment: `.venv`
- Host: Apple Silicon macOS
- Use parallel execution where practical for builds, tests, rendering, or
  training, while respecting the machine's 16 GB unified-memory limit.
