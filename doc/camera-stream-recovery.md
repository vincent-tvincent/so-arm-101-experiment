# Persistent camera streams and USB recovery

September 9, 2026: scoped fix on the deployed `d7105b07` baseline. This changes
outer-project camera lifecycle handling, not LeRobot source or calibration.

## Behavior

- Image requests keep using the existing capture. Applying identical settings
  to a camera with a valid fresh frame also leaves that capture open.
- Role replacement waits up to two seconds for a valid first frame, polling
  the cache without reconnecting it. Empty/stale startup frames are retried;
  configuration errors and stopped workers fail immediately. A real startup
  timeout rolls back once to the previous role assignment.
- The wrist capture worker stays alive across `DeviceNotConnectedError` and
  retries the same stable device identity after USB re-enumeration. Ordinary
  read errors require ten consecutive failures before a reopen.
- Reopen waits increase from 0.5 to 1, 2, 4, and at most 8 seconds. Thirty
  consecutive successful frames reset the backoff; one intermittent good frame
  does not. Explicit shutdown interrupts retry waits.
- Reopening invalidates the old cached frame and reapplies the selected format,
  dimensions, and frame rate. Failed/rejected replacement handles are released.
- A worker that cannot stop within two seconds retains its reference and stop
  flag and raises a timeout. It cannot be replaced by a second capture owner.
  A late read/open completion cannot publish a frame or resurrect capture after
  shutdown. Failed replacement cleanup is retained for a later cleanup attempt;
  rollback and subsequent capture opens are blocked until ownership is released.
  Native camera-driver open/read/release calls may themselves block;
  the polling/backoff bounds are not driver-call timeout guarantees.

The existing motor-only camera-loss hold and explicit Resume motion gates stay
in place. This code issues no USB power-cycle command, no torque command, and
no automatic motion resume. USB transport/firmware faults may still occur;
recovery fixes do not establish that a cable or camera is electrically sound.

## Verification and activation

`test_camera_stream_recovery.py` tests delayed first-frame acceptance, bounded
timeout rollback, unchanged healthy Apply, repeated disconnects, capped backoff,
flapping versus stable frames, configuration cleanup, stop during read/open or
backoff, blocked-worker ownership, and the official SDK lifecycle with a fake
capture. Existing camera-hold and clearance tests must also pass.

Validation: all 262 tests on the deployed baseline passed, including 19 new
camera-stream regressions. The 89 relevant tests in the existing working
checkout also passed. Tests used fake camera/bus I/O; these results do not
establish physical USB reliability or live activation.

Physical activation requires a controller restart. Do not restart while the
arm is unsupported: the running controller's normal shutdown disables torque.
Prepare/test the Git revision before obtaining a supported or verified resting
pose, then restart deliberately and verify cameras with torque off. Reconnect
alone must never resume arm motion.
