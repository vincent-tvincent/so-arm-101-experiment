# Servo authority and control continuity — November 17, 2026

Published and deployed runtime:
[`9eceeac`](https://github.com/vincent-tvincent/soarm-station-runtime/commit/9eceeac992c08271dec2966e1f2b100b80120c0c).
This implements the user's request to remove duplicate application angle
restrictions and unnecessary control interruptions. It supersedes the earlier
instruction to treat the configured −105° shoulder minimum as an admission gate.

## Observed servo settings

The sole runtime owner was stopped during an idle interval before opening a
read-only bus connection. All six servos reported Operating_Mode 0, Phase 12 and
Angular_Resolution 1. Min_Position_Limit, Max_Position_Limit, homing offsets and
calibration IDs matched the existing JSON through LeRobot 0.7 read_calibration().
No register, torque or target was written by this inspection.

Software body-angle rejection/clipping is now absent from controller dispatch,
leader forwarding, manual IK/presets, Cartesian planning and browser numeric
entry. Calibration ranges remain necessary for coordinate conversion. Resource
min/max values are display metadata with range_enforced:false; for this arm
they derive from its calibrated EEPROM limits. Slider display extents expand
for measured/typed values; numeric entries are not bounded by those extents.
Velocity slew, jaw percentage normalization, valid numeric/unit/name checks,
current identities, sole hardware ownership and actual hardware errors remain.

## Continuity and ownership

Measured-lead caps and inferred tracking-stall shutdowns are removed; tracking
lag remains diagnostic. DIRECT streams do not inherit a profile lifetime limit.
Legacy sampled DIRECT gaps pause and discard stale targets while retaining the
same session; fresh input resumes it. Persistent targets retain latched intent.
An invalid WebSocket sample no longer closes the owned control stream. Keyboard
and gamepad producers tolerate busy IK/transient transport responses without
clearing held input or replaying queued samples. Actual disconnect still ends
its owned run and requires a new Start.

Automatic cleanup uses captured grant identities or exact operation handles,
including late permission/start replies and canceled UI intents. It cannot issue
an arm-wide Hold against a replacement. HTTP action requests now have idempotent
client IDs and scoped cancellation, including cancellation before ROS admission
or before a delayed POST arrives. Unknown outcomes are not fabricated as completed
motion. Valid integer-valued JSON joint targets now become ROS floating-point
arrays instead of failing the generated field-type checks.

## Verification and activation

- 828 Python tests and 160 subtests passed on the Pi with ROS sourced; 8 skipped.
  All 400 browser tests passed.
- Full isolated mock ROS integration verified same-operation pause/resume,
  nonfatal malformed packets, commands beyond old software angles, request
  idempotency, old cancellation leaving a replacement running, and Stop-before-
  POST suppressing execution.
- Numerical-only native LeRobot/Placo solved from −107° shoulder with
  6.21×10⁻¹⁷ m FK position residual. No physical motion was commanded.
- Idle deployment preserved configuration/calibration hashes, torque OFF and
  all measured positions (maximum delta 0 rad). New runtime feedback was 99.99 Hz;
  startup motor-write count was 0. All three 640×480 camera sources were ready.
- A 30-second read-only browser check received 289/320/318 frames, maximum gaps
  under 230 ms, no camera reconnects and no JavaScript errors. SSD telemetry count
  advanced 212777→212780 and history was available. Graph tracer was ready.
- The Mac login companion was updated to the matching joint-name-only leader
  protocol. Its calibration SHA256 remains
  f33ebf0fa57ba65325c4761674799c324a461479c7fdcd2e61d65e2516ed39f4.
  It reconnected in IDLE with no active run. The matching leader USB device
  was still absent from OS inventory; the profile was not lost.

Reload an existing browser tab to load the revised client code. Physical
following and endpoint saturation have not been tested autonomously.

The subsequent jog release is deployed on top of `9eceeac`. Keyboard and gamepad
send jog rates over the existing DIRECT WebSocket. The Pi uses a cached
LeRobot/Placo model to integrate those rates on its control loop. [Jog release 5424d54](https://github.com/vincent-tvincent/soarm-station-runtime/commit/5424d5468a0c8c102b797235cc75a60078094e64)

At the November 17 handoff the local runtime checkout, public `main` and the Pi
matched. The live dashboard advertised `native_jog` for `arm1`. The controller
was idle with torque off, 100 Hz feedback and zero motor writes since startup.
The Pi's installed ROS bindings serialized and deserialized both a `ManualJog`
inside `OperationInput` and the updated `ExecuteOperation` feedback. Separate
ROS workspaces using those types need to rebuild against the updated interfaces.
Physical keyboard and gamepad jogging remains to be verified.

## Startup follow-through

Startup fixes are also deployed: isolated camera recovery, recoverable telemetry
storage, persistent Mac discovery and honest component readiness. Graph tracing
now uses structured LTTng session enumeration to recover a dead collector's
stale ownership record; an isolated real-LTTng startup verified the absent-daemon
case before deployment.

The SSD already auto-mounts from /etc/fstab by UUID 7EFF-9E69. The earlier failure
was PCIe device absence after a powered-on HAT reconnection. The optional sudo
helper only protects the covered system-disk directory against fallback writes
during forced/lazy unmount races; it does not enable mounting and has not been
confirmed executed. Complete cold-power-cycle validation remains separate from
these verified service restarts.

## Advisory wrist tracking display on November 29, 2026

Pi runtime revision `6bc8d48` displays `TRACKING_NOT_PROGRESSING` as an amber
**Tracking warning** in the motor table and arm diagram. **Previous tracking
warning** identifies a retained observation. The Errors count excludes this
code and continues to include reported servo protection faults.

A simulated gamepad test on the Pi held wrist-flex feedback 0.04 rad away
from target for over six seconds. The warning became active, the same
operation kept permission, and all 20 subsequent controller ticks dispatched
commands while the simulated wrist-roll axis moved. No physical movement
was requested. The Pi passed 31 focused Python tests, 20 subtests and 480
frontend tests. The changed static assets were verified over HTTPS without a
runtime restart.

The separate live stop at 20:22:28 PST was recorded as a normal peer close
(code 1000) with browser reason `operator_hold`. The native hold snapshot
showed sequence 5305 accepted with 97.8 ms remaining and no last input error.
