# Camera-loss hold and camera-boundary recovery

Implemented September 5, 2026. This change is verified offline; the controller
used for the cup test remains a separate running process until a controlled
restart. No hardware motion is part of the implementation checks.

## Camera loss holds the robot

The runtime's SO-101 adapter now defines motor connectivity from the motor bus.
It retains LeRobot's official `send_action()` and relative-target clipping,
while camera readiness is checked separately. A USB camera disconnect no
longer makes the motor command decorator report that the follower is disconnected.

When a configured camera fails, becomes stale, or has no frame, the runtime:

1. Invalidates queued motion, cancels transitions/recovery/replay, and clears
   held control inputs.
2. Reads the measured motor positions and commands a hold there with torque
   retained. It does not continue advancing the previous trajectory.
3. Stops adding motion samples while held; the dashboard recording workflow
   also interrupts its active capture.
4. Remains held after the camera recovers. **Resume motion** is explicit and
   requires fresh cameras, a clear boundary assessment, and fresh control input.
   Leader pickup and remote-source reselection gates still apply.

This holds measured actuator positions; it does not implement force-controlled
gripping. Existing motor-bus, servo-status, thermal/voltage, and failed-hold
fault handling remains active. A camera failure does not hide a motor fault.
Explicit torque-off and emergency stop still take precedence.

## Recovering a pose just inside the camera boundary

Normal segment validation still includes its starting endpoint. It continues
to reject arbitrary motion from a hazardous pose. A separate **Recover camera
clearance** action handles a small tracking overshoot near a recorded roll edge:

- A recorded dangerous wrist-roll arc is required. The nearest validated exit
  must be within 10 degrees, inside the URDF joint limits, and 2 degrees beyond
  the recorded danger edge.
- Only `wrist_roll` moves. The other four arm joints and gripper remain fixed.
- The complete path is checked before execution. It cannot move deeper into
  the recorded contact neighborhood, increase downward elevation, leave an
  optional camera/cable envelope, or re-enter the hazardous region after exit.
- The planned speed is at most 2 deg/s, with 4 deg/s² planned acceleration.
  Each command is rate-bounded and stays within 1 degree of measured wrist
  position. Clipping cannot accumulate a later target jump.
- Execution checks fresh motor observations, direction, joint limits, fixed
  joints, and clearance. Lost input, owner changes, camera loss, I/O timeout,
  unexpected drift, altered commands, and lack of progress stop recovery into
  a hold. It never resumes automatically.
- A successful recovery ends in a hold. **Resume motion** then discards old
  inputs and re-anchors control to the measured pose.

The captured cup-test pose at wrist roll 36.791 degrees has an offline recovery
target of 33.033 degrees. Its ordinary path to Home or wrist zero is still
rejected at fraction zero by the normal validator. This targeted recovery
does not certify arbitrary collision escape paths: deeper starts, missing
boundary data, or worsening geometry still require manual recovery.

## Direct control API

The existing control owner can send these messages through `/ws`, using the
normal sequence, authentication/challenge, and heartbeat envelope:

```json
{"type": "recover_camera_boundary", "confirmed": true, "sequence": 100}
{"type": "resume_motion", "confirmed": true, "sequence": 101}
```

They request actions for the next fresh control tick; sending a message is not
proof of completion. Inspect `last_decision`, `motion_hold`, and
`camera_boundary_recovery` in subsequent snapshots. The dashboard exposes the
same actions and keeps its torque toggle available during a hold.

## Offline checks and activation

`so101_motion/tests/test_camera_hold_recovery.py` covers the captured real pose,
strict ordinary rejection, bounded recovery, clipping, bad directions/drift,
camera/cable envelopes, owner/input loss, camera loss and reconnection, replay
hold behavior, and retained motor-fault escalation. The official LeRobot
motor-dispatch path is exercised with a fake bus and a disconnected camera.

Validation completed: all 265 checks in the current Mac workspace passed,
including 24 new hold/recovery regressions. The isolated fix on the deployed
`1ed5fc0` baseline passed all 243 checks available on that revision. JavaScript
syntax, Python compilation, and whitespace checks also passed.

Deploy outer-repository changes through Git, as described in
`split-host-remote-control.md`. Do not replace the running controller while it
is holding an unsupported arm: its old shutdown path turns torque off. A safe
resting/support state is needed before activation and supervised physical
acceptance. Offline checks neither restart the live runtime nor establish a
device-visible recovery result.
