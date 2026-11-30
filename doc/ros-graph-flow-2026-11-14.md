# Sampled ROS graph flow — November 14, 2026

> Superseded by the [continuous graph monitor](ros-graph-continuous-monitor-2026-11-14.md),
> which retains observations across leases, labels focused spheres with interval
> counts, and uses 1.6-width column spacing. The sections below record the
> initial bounded-sample implementation and its earlier verification.

Implemented and deployed source `e40a8bdc34d20acc8995b0c300ecc1b3d3d52503`
on top of published/Pi `af55af7`. The working clone is
`/private/tmp/soarm-policy-ui`; the Pi checkout remains
`/home/pipi/so-101/ros_system`. Deployment used a Git bundle and fast-forward.
This task did not push to GitHub; the Pi/local branch is one commit ahead.

## Use and evidence boundaries

Open the ROS graph, select a topic, and choose **Sample activity for 5 s** or
**Watch live**. Live watch renews bounded five-second observations while the
topic remains selected and the page/tab is visible. It reuses active samples
reported by the observer and stops renewal on sampling/type/budget failures.
No background subscriptions to every topic were added. Existing high-bandwidth
type blocks and the two-topic/server byte/message limits still apply.

Filled warm dots follow a single discovered publisher into its topic. Hollow
cool dots show the discovered subscription routes. This observer measures
topic receipt, not delivery or processing at each subscriber; multi-publisher
contributions are unknown, so their publish paths do not get attributed dots.
Services/actions remain static because they have no corresponding counters.
Every pulse represents a newly observed batch, not an individual ROS packet.

The renderer uses one shared loop capped at 30 FPS and 64 markers, with cached
cubic coordinates and marker transform/opacity updates. It retains existing
two-second graph polling and does not rebuild layout on animation frames.
Sample IDs, counter watermarks and local elapsed-time freshness stop historical
or duplicate rates from looking live. Page/tab hiding, disconnection and reduced
motion stop animation. Hidden browser tabs also stop graph polling.

Stopping/hiding a live watch sends no automatic topic-wide Stop: another client
could own that sample. Its last finite sample expires naturally. The explicit
Stop sampling button keeps its existing topic-wide behavior.

## Verification

- All 185 frontend tests passed, including 37 graph/flow cases for new/stale
  counters, publisher ambiguity, edge caps, sampling limits and late responses.
- Mock browser checks observed warm publication then hollow subscription motion
  on the existing curves; off-page marker count became zero. Image-topic
  sampling remained blocked. The browser reported no console errors.
- Live browser checks observed actual joint-state counter increments and moving
  markers; sampled observer receipt was approximately 91 Hz in the captured
  view. This is distinct from the 100 Hz native device loop.
- Static deployment kept service MainPID `55693` and native boot/controller
  identity unchanged. Permission remained OFF, no operation was active, motor
  writes remained `10967`, and measured joint change was `0.0 rad`. All three
  camera frame ages remained below 65 ms in the short check.
- Two-second process CPU samples (percent of one core): dashboard 49.5 before /
  47.5 while watching; native worker 34.0 / 33.5. These short observations showed
  no apparent increase, but are not a statistical performance benchmark.

No motion command, backend/runtime code change or process restart was issued.
The test live watch was stopped afterward; the retained browser tab is ready
for the user to start another observation.

Screenshots: `output/graph-flow/mock-flow.jpg` and
`output/graph-flow/live-flow.jpg` in this outer workspace.

## Column spacing follow-up

Static revision `fcc744008a25d93e9adeb5d8a2a04401fa54f577` increases both
column gaps to 143 drawing units, at least 60% of the widest 238-unit block.
Column x coordinates are 24, 397 and 778; total fit bounds are 1032 units.
Live DOM inspection measured both ratios as 0.6008403. Block widths, vertical
layout and curve/flow directions are retained. All 37 graph/flow checks passed.
The Pi was fast-forwarded without a restart (service MainPID remains 55693).
Screenshot: `output/graph-flow/column-spacing.jpg`. Pi/local now contains two
unpublished graph commits above GitHub `af55af7`.

## Live flow timing on November 29, 2026

Chrome on the Mac repeatedly aborted graph snapshots at its five-second
request deadline over a Tailscale relay. The initial JSON was about 416 KB,
growing to 840 KB during observation. One Pi loopback request took 43 ms.
The browser could show “Live monitoring unavailable on this backend” before
receiving the first snapshot, even though the Pi supported Live flow.

Runtime `8fd9223` enables negotiated compression for graph and status
snapshots, allows 15 seconds for graph reads, and displays a waiting state
until the first snapshot arrives. Camera sockets close outside Operations.
With the new dashboard, Chrome transferred about 22 KB for the first graph
snapshot and about 34–42 KB while watching. The Pi reported 35/35 topics,
53/53 services, and 2/2 actions monitored. Selecting the joint-state topic
showed five moving markers with changing positions across successive polls.
See the [camera and network comparison](station-connection-restart-2026-11-16.md#remote-camera-stalls-and-expired-control-windows-on-november-29-2026)
for the LAN dashboard path and the separate control-window diagnosis.
