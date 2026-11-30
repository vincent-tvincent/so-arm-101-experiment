# Gamepad control and positive-Y IK correction

## Empty-jaw endpoint auto-lock — November 29, 2026

Runtime fix `0540165` addresses the existing full-squeeze detector. On the old
revision `e8b0de6`, a jaw settling above 1% and below 3% with a zero issued
goal and no overload could satisfy neither endpoint nor obstruction detection.
The Pi calibration spans 1,458 encoder counts. In the native controller mock,
the old code missed simulated empty stops at 26 and 37 counts above minimum
(1.78% and 2.54%). The real jaw was observed open during the diagnostic window.
Its physical empty-stop reading was not measured.

After a genuine closing stroke, a full-close goal already issued to the servo
can now latch as **Fully closed** when the encoder settles in the near-end band
for 300 ms. Readings within 1% retain immediate confirmation. A fresh sample
can also confirm the tight endpoint on the same control tick as trigger release.
Starting near closed still permits pickup and reopening. The trigger, X/Square
lock, takeover and overload behavior keep their existing bindings.

Before activation, the staged Pi runtime passed 54 simulated native tests and
69 gamepad browser tests. No physical close was commanded by the diagnostic
or test runs.

The fix was activated after the Pi reported IDLE with control permission off.
The restarted native runtime reported 100 Hz feedback, torque off and zero
startup goal writes. The Pi checkout and GitHub `main` both reached
[`d5505fa`](https://github.com/vincent-tvincent/soarm-station-runtime/commit/d5505fa73f372e569d2fcce4eb0cb4f7323b1410).
All 487 frontend tests passed on the merged revision. A physical empty-gripper
close and release remains unverified.

## Recovering an automatic gripper hold — November 29, 2026

While the operator reported a stuck RT/R2 trigger, read-only Pi action
feedback reported `NO_JAW_PROGRESS` for grasp attempt 3 with a held opening
of 5.27%. The old dashboard accepted only X/Square or a trigger-source change
to leave the automatic lock. Closed-end pickup could also require a value
of exactly 1.0 while the meter already displayed 100%.

Pi runtime `e8b0de6` adds recovery with the selected trigger. Release it
fully after auto-lock, squeeze to the displayed 100% until **Takeover
accepted** appears, then ease off to open. The jaw holds its admitted
opening through the squeeze. Following resumes when the return stroke
reaches that opening. A trigger already squeezed at contact cannot reclaim
the jaw by staying squeezed. An explicit X/Square lock still uses X/Square
to unlock.

The Pi passed 487 frontend tests and 15 simulated native jog/gripper tests.
The two gamepad modules served over HTTPS matched the reviewed commit.
Deployment required no dashboard or native restart. No motion command or
physical grasp test was issued for this change.

## Automatic gripper lock — November 17, 2026

Gamepad trigger pickup opts into a single jaw lock during a closing grasp.
After **Auto-locked** appears, the operator can release the trigger and keep
moving with the sticks. **X / Square** unlocks the jaw and returns the selected
trigger to pickup. The panel shows the held opening and the reason for the lock.
[Runtime release a7180a4](https://github.com/vincent-tvincent/soarm-station-runtime/commit/a7180a467d6a2609db240b7d6e8ec43e9a83c438)

The installed Pi SDK maps `Status` to address 65 on the STS3215. The native
owner checks the gripper's overload bit while the servo is trying to close.
Encoder feedback also detects a stopped jaw with continuing closing demand.
Both paths passed a simulated obstructed-grasp test. A full mock Station test
verified the feedback message, held jaw on release, independent stick motion
and a second pickup. Physical object retention still needs a supervised grasp.
[Gamepad behavior and detector settings](https://github.com/vincent-tvincent/soarm-station-runtime/blob/a7180a467d6a2609db240b7d6e8ec43e9a83c438/docs/gamepad-control.md#gripper-handoff)

After the operator stopped the stream, the Pi rebuilt both Station ROS packages
and activated `a7180a4`. With exclusive access to the serial bus, a read of
the physical gripper returned status byte `0x00` at rest. The restarted worker
reported 99.92 Hz feedback and zero startup motor writes. The served gamepad
files matched the release and the dashboard reported ready. Deployment evidence
is in `/tmp/soarm-grasp-deploy-result.json` on the Pi.

The initial release could report `FULLY_CLOSED` at trigger pickup when the jaw
was already closed. During the report the encoder read 0.82% open and the
commanded opening was 0%. The correction arms contact detection after the jaw
and its issued goal have both been open and the operator requests a closure.
A new gamepad run starts fresh after an automatic lock. Changing focus within
the same run preserves a grasp. The isolated Station reproduced closed pickup,
opening on release, and a single lock on reclose in the same control session.
The Pi now runs the correction. A dry run using the reported 0.82% opening
stayed unlocked through pickup. The dashboard served the updated gamepad code,
and the controller returned to 100 Hz with zero startup motor writes.
[Closed-start correction 4e92962](https://github.com/vincent-tvincent/soarm-station-runtime/commit/4e9296242b51412366bb911facca8fe09fc7133b)

## Current stick mapping: left XY, right Z/roll

Runtime `317ea603d13766ef09f3f074f2c34b21e3bbcabe` swaps only the stick motion
assignments to align XYZ control with LeRobot's gamepad convention:

- Left up/down → +X/−X; left/right → +Y/−Y.
- Right up/down → +Z/−Z; left/right → wrist roll −/+.
- L3 remains primary-camera cycling; R3 remains speed-profile cycling.
- LB/RB trigger selection, gripper pickup/lock, D-pad fine controls and speed
  scaling are unchanged.

Dashboard labels and the runtime gamepad guide match the new assignments.
All 81 focused checks passed, including eight cardinal direction/isolation cases
and the existing input, pending-result, speed-readout and gripper tests. Published
to GitHub main and installed on the Pi through a static Git fast-forward; both
served JavaScript files matched the commit. Native boot/session stayed unchanged;
motor writes remained 45938, phase HOLD, torque ON and permission OFF. No restart,
Hold or physical motion was issued for this verification. Existing browser tabs
need refresh to load the mapping. Audit: `/tmp/soarm-stick-swap-deploy.json`.

## Single gripper readout and persistent rank

Runtime `4377d3456ed217466b80ddd5d2e799d2c5d64b26` corrects the presentation:
one gripper-trigger percentage/bar follows the selected LT/L2 or RT/R2 source,
beside the separate motion-speed percentage/mm/s section. LB/RB source selectors,
pickup marker and lock/unlock behavior are retained; per-trigger duplicate meters
are removed. The existing numerical Jacobian rank moves to the shared Arm pose
header, visible across all Control modes, as the user ultimately requested.
Its matrix calculation and color mapping are unchanged.

All 80 focused gamepad/manual/rank checks passed. An independent source review
confirmed one meter, one rank element, preserved selected-trigger routing and
unchanged control-engine behavior. Served assets match the commit. Deployment
was static-only with dashboard PID 76586 and native boot/session unchanged.
An operator DIRECT session was active (motor writes advanced 33719→33820 during
the update); no Hold, restart, reload of that active tab or arm command was issued
by this change. The operator can refresh after ending the session to load the
new presentation. Audit: `/tmp/soarm-single-gripper-deploy.json` on the Pi.

## Motion speed readout and old-tab diagnosis

Runtime `c2a92cb33c7ec7c3d3e4a95d2ea4c88d0f1ae18f` adds a stick/D-pad-driven
Motion speed percentage bar plus the requested translational rate in mm/s.
At profile 2, a processed 50% translation command shows 50% and 20.0 mm/s.
The overall percentage is the maximum of normalized XYZ magnitude and the
angular command magnitudes. Angular input additionally displays degrees/s;
neither gripper trigger changes body speed. These are requested rates, not
measured TCP velocity. Inactive/suspended control shows 0% and 0.0 mm/s.
All 76 focused gamepad/manual JavaScript checks passed.

The user's still-visible Speed ceiling / RT screenshot was confirmed to be an
old evaluated module/DOM in the open live tab. At that time the Pi served
`174f3b5`, matching its checkout, with no Speed ceiling string and with the new
dual-trigger controls. `Cache-Control: no-cache` revalidates future HTTP requests
but cannot replace already-running JavaScript. Reloading the idle tab loaded the
current panel, with Motion speed, percentage, mm/s and the two gripper sources
visibly verified. Browser gamepad discovery may need a physical button press
again after a reload.

This was a static Git deployment with the graph changes retained. Dashboard PID
76586 and native boot/session were unchanged, motor writes stayed 0, torque ON,
permission OFF. No runtime restart or arm motion was issued. Pi audit:
`/tmp/soarm-speed-meter-deploy.json`. Live screenshot:
`output/dashboard-ui/gamepad-speed-meter-live-2026-11-15.jpg`.

## Current revision: dual gripper triggers and Jacobian rank

Runtime `05e0f94` supersedes the initial gamepad mapping below. Stick deflection
alone controls speed within the selected profile. LB/L1 selects LT/L2 for the
gripper; RB/R1 selects RT/R2. Switching freezes the current admitted opening and
requires the newly selected trigger to cross the existing +3-percentage-point
pickup marker. A trigger already above the marker must release and cross again.
The inactive trigger has no effect. X/Square still locks/unlocks; R3 cycles speed
1–5, L3 cycles the primary camera, and Menu/Options cycles camera layouts.

The IK panel now displays the **numerical rank of the full 6×5 geometric arm
Jacobian**, excluding the jaw. The main readout is rank/max rank (for example
5/5); progressively lower rank is progressively redder. This is not a
conditioning-derived mobility score. Near-singular matrices can remain full
rank. The calculation uses SVD with tolerance `eps × max(J.shape) × sigma_max`;
columns are `[axis × (TCP − origin); axis]` in the model-base frame. It is
informational and introduces no motion gate. Missing/stale feedback is shown
as unavailable rather than rank zero. The existing FK endpoint adds
`measured.jacobian` without changing target geometry or solver behavior.

Verification: 301 JavaScript tests; 46 focused Python tests plus 52 subtests.
The five loopback HTTP tests initially could not bind inside the sandbox and
passed when rerun with loopback access. An isolated Pi checkout passed all 14
new rank and existing HTTP checks in `/tmp/soarm-rank-validation-2e4qh2_g`.
Browser simulation verified both-trigger release with continuing stick motion,
right-trigger handoff from an already-squeezed input, pickup after release,
gripper lock retention, R3 speed cycling and L3 primary-camera cycling. No
physical gamepad/robot movement test is claimed.

Preview evidence: `output/dashboard-ui/gamepad-dual-trigger-2026-11-15.jpg`
and `output/dashboard-ui/jacobian-rank-2026-11-15.jpg`.

Published and activated as `05e0f94f534f0ea41f96346a4cef816c7f6343a4` after a
fresh native snapshot confirmed the manual session had ended. No additional
Hold was issued. Only dashboard PID changed (74023 → 75712); native boot/session,
measured positions, jaw position and motor-write count (325668) stayed unchanged,
with torque ON and permission OFF. Served frontend hashes matched the commit.
Live FK returned geometric Jacobian rank 5/5, dimensions 6×5, tolerance
`2.340671417826485e-15`. Audit:
`/tmp/soarm-gamepad-rank-deploy.json` on the Pi. Existing browser tabs need refresh
to load the new controller mappings.

## Runtime source and activation

Runtime changes belong to `vincent-tvincent/soarm-station-runtime`, separate from
this documentation/legacy repository. Working clone: `/private/tmp/soarm-fk-restore`.
Pi deployment: `/home/pipi/so-101/ros_system` on `ubuntu-pi.tail521c60.ts.net`.
The documented older Linux follower configuration is not this Pi deployment.

Backend commit `d9d275520f7e205ef301f6d647c001b46b487645` was published and activated
with the user's explicit approval to issue Hold, preserve support torque, and
reload only the dashboard. Pi `origin/main` and HEAD matched that commit.
Dashboard PID changed from 73349 to 74023; the user service remained active.
The post-Hold native boot/session, measured positions, gripper and motor-write
count (170340) were unchanged across the reload. Torque remained ON. No Home,
Fold, returned IK target or autonomous motion was executed for validation.

Audit files on the Pi:

- `/tmp/soarm-analog-ik-post-hold.json`
- `/tmp/soarm-analog-ik-after-reload.json`
- `/tmp/soarm-analog-ik-dashboard-before.pid`

Check service state with `systemctl --user is-active soarm-station.service`.
This is a user service; the system-level command does not describe it.

## Why left failed while right worked

A captured admitted pose near extension (about 1.27 degrees between the relevant
links) reproduced H/+Y failing while L/-Y worked. Positive Y requested motion
outward at fixed X/Z/elevation; negative Y moved inward. A full positive-Y
candidate consumed almost the entire former 40 ms solver deadline, preventing
the smaller convergent fallback from being attempted. Measured feedback and the
admitted reference differed by centimeters; silently reseeding from feedback
would have changed the intended path.

The correction predicts large joint displacement/singular branch crossing from
the local Jacobian and reduces the starting step accordingly. Nonlinear solving
uses residual convergence and improvement, without elapsed-time rejection.
Backoff continues to the existing numerical-resolution floor instead of a fixed
1/64 cutoff. A 96-iteration arithmetic fallback remains per candidate. Joint
bounds, velocity bounds, admitted reference and residual criteria are preserved.
The legacy `solve_budget_ms` setting is accepted but ignored.

Isolated Pi comparison: positive Y went from 0/10 to 10/10 successful calculations;
negative Y stayed 10/10. Live HTTPS `/api/manual/arm1/step` replay after activation
returned H `OK`, fraction 0.125, position residual 2.694 micrometers and orientation
residual 9.269 microradians; L returned `OK`, full fraction 1. No returned target
was dispatched. Home/Fold and `analog_rates` remained available. This fixes false
BLOCKED results; it does not make targets beyond physical reach feasible.

Regression fixture and explanation are in the runtime repository:
`tests/test_manual_ik_regression.py` and `docs/manual-control-backend.md`.
Local focused Python checks passed 37 tests plus 52 subtests; the isolated Pi
solver/analog selection passed 27 tests.

## Initial gamepad implementation (superseded mapping)

The Control mode dropdown gains Gamepad for browser standard-mapped Xbox and
DualSense inputs. Right stick handles X/Y; left stick handles Z/tool roll; D-pad
handles fine elevation/tool roll. RT/R2 selects the current speed ceiling and
stick magnitude selects its fraction. LT/L2 sets gripper closure independently
of RT. X/Square locks the admitted opening; unlocking requires a fresh trigger
crossing three percentage points beyond the held closing amount before pickup.
A/Cross starts, B/Circle stops, Y/Triangle requests configured Home. Bumpers
change speed; the remaining non-system buttons expose bindings and camera/FK
shortcuts. No unchanged-input inactivity timer is added.

`web/gamepad-input.js` interprets samples; `web/gamepad-panel.js` reads devices
and calls the shared calculation-only `/api/manual/{arm}/analog-step` endpoint.
`ManualPanel` and the existing persistent-target DIRECT transport still own
Start/Stop/Home and dispatch. The backend never acquires another motor owner.
Detailed mappings, source/focus handling, API and test commands are in runtime
`docs/gamepad-control.md`.

Hardware-free browser checks exercised trigger pickup, lock retention after LT
release, independent RT speed scaling, Home/Stop, camera shortcuts, disconnect
Stop and reconnect without automatic Start. The compact rectangular panel keeps
the FK view below it. Screenshot:
`output/dashboard-ui/gamepad-control-2026-11-15.jpg`.
These checks use an injected simulated controller and an in-memory runtime;
physical Xbox/DualSense mappings and robot motion have not been validated.

## Gamepad publication and final verification

Frontend commit `ec39c338f569dd4e20da8750a48d809873206a79` was published to GitHub
main and fast-forwarded onto the Pi. All 278 JavaScript tests passed, including
actual transport close-event regressions for Home/mode changes. Expected
internal Hold now checks `terminalReason: stopping`; unexpected disconnects
still cancel the intent.

Served hashes matched checkout bytes for `app.js`, `manual-panel.js`,
`gamepad-panel.js`, `gamepad-input.js` and `styles.css`. Dashboard PID stayed
74023, native boot/session were unchanged, and the motor-write counter remained
170340 before/after the static update. No second restart or Hold was needed.
Audit: `/tmp/soarm-gamepad-static-deploy.json` on the Pi.

The live dashboard was opened in a separate read-only verification tab. Arm1
selected by default; three camera streams, approximately 100 Hz feedback and FK
were visible. Control -> Gamepad displayed the device selector, both trigger
meters, speed selector, bindings and Home/Fold controls without console errors.
No controller was exposed in that browser, so Start correctly awaited selection.
No Start, Home, Fold or other motion command was issued. Live screenshot:
`output/dashboard-ui/gamepad-live-2026-11-15.jpg`.
