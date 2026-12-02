# Connection, camera delivery and requested restart — November 16, 2026

The Mac reached `ubuntu-pi.tail521c60.ts.net` over Tailscale (100.104.155.126),
with a direct ping around30ms. Station HTTPS returned200 using the configured
public certificate. Tailscale SSH independently required an additional identity
check; the user completed it. HTTPS availability did not depend on that SSH check.

Initially the dashboard forward/overview image timestamps stalled while wrist
continued. Native capture was still producing frames. Forward decoded frames
were3264×2448 despite a640×480 profile and V4L2 mode; overview JPEGs were often
68–73KB, and forward roughly314–329KB. Production logs repeatedly reported
FastDDS RTPS buffer-too-small/fragment-send errors. The SSD was also absent from
block-device enumeration, causing telemetry startup to fail at `/mnt/ssd`.

The Pi rebooted during investigation (not issued by this agent). Afterward all
three native sources were640×480, the SSD UUID7EFF-9E69 was mounted at`/mnt/ssd`,
and the matching DDS errors were absent. Eight isolated encrypted-domain DDS
probes did not reproduce the earlier buffer-construction error. A writer-size
workaround was therefore NOT deployed; security and camera configuration stayed
unchanged. The initiating cause of that transient state is not established.

The user then explicitly requested a Station restart. The user service was
restarted; native boot changed from`fe4e2116848e4a50b59e84248ad6515e` to
`29a7c99d725a439ba79c8b7fac88b784`. Config/calibration hashes stayed unchanged,
measured torque remainedON, permission resetOFF, and the new worker issued zero
startup goal writes. Feedback measured99.84Hz initially and100Hz in the browser.

A fresh30-second browser check received286/288/313 forward/overview/wrist frames
(about9.45/9.59/10.44Hz), with one connection each, no reconnects, maximum gaps
below295ms, and no page errors. All three delivered640×480. The subsequent
bounded journal check showed no fragmentation or required-storage errors.

One independent motion-admission blocker remained: measured shoulder_lift was
−106.54945°, outside the configured minimum−105°. All other body joints were
inside their configured ranges. The user chose to reposition the shoulder
manually rather than add an inward-recovery code path. Limits were not changed,
and no motion/torque toggle was commanded by this agent. Support the arm before
turning torque off; after repositioning inside range and enabling torque, copy
measured pose before starting control.

The screenshot text“Stream stopped. Targets remain local.” describes the arm's
command session, not camera streaming. No wording change was applied because
the user instead requested the restart.

Evidence: local`/private/tmp/soarm-restart-browser-report.json`,
remote`/tmp/soarm-requested-restart-report.json`; DDS research artifacts at
`/private/tmp/soarm-dds-probe-source` and remote`/tmp/soarm-dds-frag-UQycIW`.
No software deployment, DDS security weakening or physical torque test occurred.

## Camera mapping check on November 29, 2026

The Mac reached `ubuntu-pi` at `100.104.155.126` through the Los Angeles
Tailscale relay. The dashboard and `/api/status` returned HTTP 200 on port 8443.
The status response reported fresh arm feedback, ready telemetry and live
640×480 images for the roles labeled overview and wrist. Forward reported
`Cannot open camera`. The operator's screenshot suggests the two working
views may be mislabeled. Their physical identities are unverified.

After SSH approval, the Pi initially enumerated two U20 USB cameras plus
its internal HEVC decoder and PiSP processing devices. The latter also
have `video-index0` aliases. The picker checks udev's
`ID_V4L_CAPABILITIES` to exclude them. The Forward USB port was initially
absent and later reappeared as `video4`. The cause was not established.

Station was fast-forwarded from `72f3aa8` to `0bf55cf` and restarted
after an idle check. On the Pi, 66 Python tests, 57 subtests and nine
frontend tests passed. After restart the native owner reported IDLE,
permission off, torque off, zero goal writes and 100 Hz feedback.
The SHA-256 of `local/pi-writable.yaml` stayed
`a97416cf7d3f17931adf2c2c52e8a8538846e54944a1353d0d8011804b2aeced`.

Chrome on the Mac opened **Map cameras** below the live feeds and decoded
640×480 images for Forward (`video4`), Overview (`video0`) and Wrist
(`video2`). A draft swap and discard left the active and saved mappings
intact. A separate simulated browser check exercised temporary application,
restoration, canceling and confirming a profile save, and reloading the page.
These node numbers describe this boot. Use the stable USB port choices and
inspect the views before confirming **Save to profile…**. The
[deployment patch](../output/dashboard-ui/0001-Allow-operators-to-reassign-live-Pi-cameras.patch)
contains the deployed commit.

## Remote camera stalls and expired control windows on November 29, 2026

On this Mac, the original Station hostname used Tailscale's Los Angeles relay.
The Pi still captured 640×480 at about 18–20 FPS per camera with zero capture
restarts. In a 21-second Chrome test, the Forward and Overview sockets each
reconnected once. The worst inter-frame gap was 3.27 seconds. Native
diagnostics showed 15,744 rejected input frames in total, with the latest
rejection `Expired or unknown input window`. The native input window is 250 ms.
The observed relay delays could exceed it before commands reached the arm.

The [dashboard change](../output/dashboard-ui/0001-Keep-graph-polling-and-camera-previews-responsive-.patch)
was deployed as `8fd9223` on top of `0bf55cf`. Only the dashboard node
reloaded. Station's launch PID stayed 241116 and the native boot ID stayed
`db9dbb94c89644b58d60c21b1f235672`. The previous operation ended in HOLD
with permission off. A fresh browser requests one latest frame per camera
after each decode, switches to smaller previews on slow connections, and
closes camera sockets when the feeds are hidden. The camera profile and
native command expiry stayed as configured.

| Mac browser test (21 s each) | Tailscale relay after update | Direct Wi-Fi via SSH after update |
| --- | --- | --- |
| Camera socket reconnects across three views | 0 | 0 |
| Frames received, Forward / Overview / Wrist | 51 / 48 / 47 | 329 / 334 / 328 |
| Preview dimensions during test | 320×240 | 640×480 |
| Longest inter-frame gap across three views | 1.12 s | 0.18 s |
| Median dashboard status request | 372 ms | 19 ms |
| Control WebSocket ping-only median (6 round trips per path) | 417 ms | 10 ms |

The direct path used ordinary authenticated SSH from Mac `192.168.1.129`
to Pi `192.168.1.113`, on the same Wi-Fi subnet. Direct LAN HTTPS returned
401 as configured. The local tunnel binds only the Mac's loopback interface
and forwards to the Pi's loopback dashboard. On November 29 the original
certificate covered `https://127.0.0.1:18443/`. After the November 30 switch
to a publicly trusted certificate, use the Pi's full Tailscale hostname for
browser access. The tunnel command below records the Wi-Fi test setup.

```sh
ssh -NT -o ExitOnForwardFailure=yes -o IdentitiesOnly=yes -o HostKeyAlgorithms=ssh-ed25519 \
  -i ~/.ssh/2026_pi -L 127.0.0.1:18443:127.0.0.1:8443 pipi@192.168.1.113
```

The Pi's LAN ED25519 host fingerprint, independently verified over its
authenticated Tailscale SSH session, was
`SHA256:8BbuCEZQdMltE/E6bUYUmSrUwudC62/pdDkOca+XVlc`.
Browser verification exercised video and transport pings. No movement
command was sent during the comparison.

## Follow-up on the wrist warning and control stop, November 29 at 19:29 PST

The Pi's latest native hold context recorded `CONTROL_OWNER_DISCONNECTED`.
Input sequence 6650 was both the last received and last accepted, with
101.7 ms left on its window. The source gap at cleanup was 12.0 ms.
The controller was in HOLD with permission off, torque on and about 100 Hz
feedback. Its 20,083 rejected frames were cumulative. This record identifies
the lost owner connection but does not identify what closed it. Browser USB
following also stops when the operator leaves Control or hides its tab.
The Station journal had no process exit during this incident. A burst of
DDS secure-payload decoding errors had ended earlier, at 18:58:32 PST.

Six new ping-only control WebSocket round trips measured 446–1,021 ms
(median 640 ms) on Tailscale and 7–28 ms (median 14 ms) through the Mac's
direct Wi-Fi tunnel. Relay latency explains susceptibility to expired
250 ms grants. The accepted final input distinguishes this hold from a
frame rejected at expiration.

The Chrome motor-row tooltip retained a Pi-generated
`TRACKING_NOT_PROGRESSING` observation for `wrist_flex`: 6.0 s without
measured progress, with reference error displayed as 0.030 rad. The
configured tolerance is 0.030 rad and the indicator delay is 1.0 s.
The indicator is observational. After HOLD, there was no active reference
to clear the badge. The measured wrist was 0.10203 rad and the servo goal
register read 0.10357 rad (about 0.09° apart), at 29 °C and 12.0 V.
This does not establish a persistent mechanical fault or its cause.

The operator's actual Chrome graph was receiving joint-state updates near
50 Hz. The overview contained 36 objects and small markers on the selected
topic. Double-clicking `joint_states` focused the publisher, topic and four
subscribers. The visible focused diagram showed five labeled flow markers.

## Shared preview resolution and disconnect reporting on November 29, 2026

The Pi runtime at `923be2a` serves a single **Preview resolution** selector
under **Operations → Observation**. It applies to Forward, Overview and Wrist
in the current browser. The default is 320×240. A Chrome test on the Wi-Fi
tunnel verified fresh JPEGs at 160×120, 320×240, 480×360 and 640×480 for all
three views. Reloading restored the selected 480×360 in the test browser.
All three native feeds continued at 640×480 with zero camera-process restarts.

The dashboard journal now records `Control stream closed` for admitted socket
terminations and `Control hold` for identified browser stop requests. Match
the operation IDs to distinguish an explicit browser stop from a transport
failure or handler cancellation. A lost connection can still prevent the
browser from reporting its reason. The 250 ms motion gate remains in force.
The Pi passed 60 focused Python tests, 57 subtests and all 471 frontend tests.
Only the dashboard node reloaded. The native boot ID and saved Pi profile
fingerprint matched their predeployment values.

## All three previews reconnecting after the resolution update

On November 29 at 19:58 PST, the operator's Chrome tab showed **Reconnecting**
for every camera, including at 160×120. The Pi reported zero capture restarts.
Its local dashboard JPEGs were 44–92 ms old and simultaneous local WebSockets
delivered frames from every role. The operator's Chrome console named all
three remote URLs and reported “WebSocket is closed before the connection is
established” at the browser's retry call. In revision `923be2a` the five-second
no-frame timer ran from socket creation, including handshake time.

Pi revision `fa2a5be` gives preview handshakes ten seconds and starts a
separate five-second silence timer on open. A timed-out handshake or repeated
failed streams switch the affected camera to same-origin HTTPS JPEG requests
at the selected resolution. A live Chrome test with camera WebSockets blocked
received distinct capture timestamps from all roles at all four selectable
sizes, and snapshot polling stopped when Operations was hidden. The operator's
refreshed Tailscale tab displayed all three feeds at 320×240 and 5.4–6.7 FPS.

## HTTPS and browser certificate trust on November 30, 2026

For setup and renewal on another station, see the
[Tailscale HTTPS certificate guide](https://github.com/vincent-tvincent/soarm-station-runtime/blob/main/docs/tailscale-https.md).

At runtime revision `d5505fa`, the Pi dashboard listened on TCP 8443. A Mac
client that trusted the Pi's verified public certificate negotiated TLS 1.3,
received HTTP 200 for the dashboard and received a JPEG over WSS. Plain HTTP
on 8443 closed without a response. Ports 80 and 443 refused the connection.

The active profile used `tls/cert.pem` and `tls/key.pem`. The certificate was
self-signed, valid through November 13, 2027, and covered the Pi's full
Tailscale hostname and loopback. macOS returned `CSSMERR_TP_NOT_TRUSTED` using
its default trust settings. Tailscale advertised the Pi's full hostname in
`CertDomains` and reported no Serve configuration. Station loads the configured
certificate at startup. Provisioning and renewing a browser-trusted certificate
for that hostname is a deployment step.

A later November 30 check found a Let's Encrypt certificate for the full Pi
hostname in `local/tls/station.crt`. The Station user could load it together
with `local/tls/station.key`. The active profile still named `tls/cert.pem`
and `tls/key.pem`, and the fingerprint served on 8443 matched the original
self-signed certificate.

At 22:42 PST the active profile was switched to `tls/station.crt` and
`tls/station.key` while the arm was idle with permission off. The previous
profile was backed up on the Pi at
`local/pi-writable.yaml.before-trusted-tls-20261130-224213`. Only the dashboard
node reloaded. The Station launch PID and native controller boot ID stayed the
same. The certificate is valid through March 1, 2027 at 05:36 UTC.

Using `https://ubuntu-pi.tail521c60.ts.net:8443/`, macOS system curl verified
the chain and received HTTP 200. Fresh Chrome with default certificate checks
reported a secure context and TLS 1.3. The served leaf fingerprint matched
`station.crt`. A camera WSS client using the system CA bundle received a JPEG.
The public certificate covers only the full Tailscale hostname. IP-address
URLs and clients pinned to the old self-signed leaf require a different
connection setup. The PlatformIO Python on this Mac had no default CA bundle;
using `/etc/ssl/cert.pem` successfully verified the public chain.

### Three-camera timestamp matching — December 1, 2026

At Station revision `ee65c4c`, an eight-second read-only sample of the Pi's
native camera snapshots observed 146 distinct forward frames, 116 overview
frames and 117 wrist frames. The observer polled the published native snapshot
at roughly 20 ms intervals and deduplicated each camera by capture sequence.
An offline match took one frame per role in timestamp order, consumed each
frame once, and discarded the oldest unmatched frame if the three-way span
exceeded the limit.

| Maximum span between earliest and latest frame | Complete triples observed |
|---|---:|
| Exact, 5, 10 or 15 ms | 0 |
| 20 ms | 29 |
| 25 ms | 62 |
| 33 ms | 85 |

The timestamps come from the Pi immediately after OpenCV returns each camera
read. This sample measures host-side frame alignment over one short interval.
Sensor exposure timing and sustained three-camera bundle rate remain
unverified. [Capture timestamp source](https://github.com/vincent-tvincent/soarm-station-runtime/blob/ee65c4cd48393269729d0a5988b84a516a38d50d/python/soarm_station/camera.py#L125-L143)

### External observation API — December 1, 2026

The Pi runs [fcbf583](https://github.com/vincent-tvincent/soarm-station-runtime/commit/fcbf58327d69f4e9d12c3e661dfe2a324f998aee).
An external client can call `GET /api/arms/arm1/observation?max_skew_ms=25&max_age_ms=250&wait_ms=300`
for one complete set of original camera JPEGs, measured joints and arm status.
The web gateway matches recent independent messages on demand. A subscribed
ROS client receives the same bundle on `/soarm_station/arms/arm1/observation`.
Single-camera JPEG and WebSocket reads still select the latest individual frames.
[Contract and example](https://github.com/vincent-tvincent/soarm-station-runtime/blob/fcbf58327d69f4e9d12c3e661dfe2a324f998aee/docs/web-api.md#time-matched-observations)

The Pi passed 125 matching, ROS serialization, route and camera tests. Live
testing recovered three decodable 640×480 JPEGs and matched their hashes and
the complete joint/status messages to the original ROS inputs. Twelve single-camera
reads returned twelve distinct stamps during concurrent bundled reads. Repeated
reads can return the same valid set; a best-effort depth-one ROS subscriber can
miss publications during bursts. Only the dashboard process was reloaded;
the native arm boot and controller session stayed the same.

From the Mac over Tailscale, three of six reads at a 25 ms spread and 300 ms wait
returned complete sets (17.65, 23.22 and 19.32 ms). Three returned HTTP 503
because a complete set was unavailable within those limits. The successful
requests took 0.73–1.09 s end to end including a fresh TLS connection, transfer
and image decoding. Frame spread and freshness at the Pi are distinct from
age on arrival at an external controller.

### Dashboard preview frame-rate diagnosis — December 1, 2026

The deployed dashboard opens one secure WebSocket (TCP) per camera. Its
`delivery=latest` mode sends one JPEG, waits for the browser to decode it
and return the application message `next`, then sends the next available
frame. The server polls for new frames up to 30 times per second.

An isolated Chrome session on the Mac measured all three 320×240 previews
over the same authenticated Tailscale path. The middle run changed only the
test session's delivery query, so both modes used the same WSS transport and
resolution. Counts are image-element updates per second over 12 seconds.

| Preview | Normal | Same TCP stream, per-frame wait disabled | Normal repeat |
|---|---:|---:|---:|
| Forward | 4.50 | 14.17 | 4.25 |
| Overview | 4.25 | 12.33 | 4.25 |
| Wrist | 4.25 | 12.00 | 4.17 |

All streams stayed on WSS. None fell back to HTTPS polling or reconnected
during measurement. Tailscale reported a Los Angeles DERP relay with ping
samples of 134–702 ms. On Pi loopback, the standard three-preview mode
delivered 14.03, 12.01 and 11.72 FPS respectively. Actual source delivery was
about 13–16 FPS despite 30 FPS negotiated. The external A/B identifies an
application-level round-trip bottleneck for the observed low frame rate. The
test counted delivered frames; glass-to-glass delay was not measured. The
deployed dashboard video transport and pacing settings were left in place.

### Continuous all-camera publisher and latest-set API — December 1, 2026

The Pi runs [753f6e7](https://github.com/vincent-tvincent/soarm-station-runtime/commit/753f6e76e7747fafc1f068a175789d5c65cf3069).
Its dedicated ROS node `/soarm_station/camera_sync_node` subscribes to the
individual compressed camera streams and publishes complete three-camera
packages on `/soarm_station/camera/synchronized`. External clients can retrieve
the last fresh publication with `GET /api/cameras/synchronized`. HTTP reads
neither create new sets nor consume them. The configured default maximum
timestamp spread is 25 ms. A GET's maximum age defaults to 250 ms.

In an eight-second interval without any HTTP calls, the independent ROS
subscriber received 62 successive complete sets (7.75 Hz). All 186 JPEGs,
camera IDs and source headers matched the individual feeds, with no frame
used twice. Median source spread was 20.47 ms and the maximum was 24.76 ms.
Of 14 subsequent GET requests, 11 returned packages identical to ROS messages
and three returned HTTP 503. Eight of the successful results were already
observed on ROS before those HTTP calls started. Individual reads and the
earlier per-arm observation endpoint remained operational. On the Pi 146
tests and four subtests passed.

Normal station launch now supervises the new node. To install it without
interrupting the running arm or camera owner, a transient user unit for this
launch runs the node until the original ROS launch PID exits. The next normal
launch starts it directly. The web gateway alone reloaded for the added route,
and the native arm runtime boot and controller session were preserved.
[API guide](https://github.com/vincent-tvincent/soarm-station-runtime/blob/753f6e76e7747fafc1f068a175789d5c65cf3069/docs/web-api.md#continuous-camera-frame-sets)

### WebRTC camera previews — December 1, 2026

The Pi runs [bafbf7a](https://github.com/vincent-tvincent/soarm-station-runtime/commit/bafbf7a3f13d93b3ba23a40f992bbe4a51098349).
Each camera negotiates its own receive-only browser video track over HTTPS
and sends media over ICE/UDP with DTLS-SRTP. A stalled or unreachable UDP
path falls back to a continuously pushed JPEG WebSocket. Both paths present
frames without per-frame application acknowledgments. The [caption update](https://github.com/vincent-tvincent/soarm-station-runtime/commit/f82da240b56afb4127e04b32017133f513b726de)
displays only FPS and resolution during normal playback. The gateway reloaded while the native arm owner and
controller session stayed live.

Chrome on the Mac verified nominated UDP host candidates, connected DTLS,
inbound VP8 packets and locally presented frames on all three cameras.
Signaling used the Tailscale HTTPS hostname. ICE chose the Pi's LAN address.
The earlier default JPEG preview traversed the relayed Tailscale route. These
readings therefore measure the complete user-facing change, including its
selected network path.

| 320 × 240 feed | Previous preview (FPS) | WebRTC window 1 (FPS) | WebRTC window 2 (FPS) |
|---|---:|---:|---:|
| Forward | 3.33 | 11.50 | 12.83 |
| Overview | 3.42 | 9.33 | 11.33 |
| Wrist | 3.42 | 10.42 | 12.17 |

Each window ran for 12 seconds. Each camera kept presenting video across
Equal, Primary and Floating layouts. Leaving Operations closed all three
peers. A separate Chrome test made the UDP candidates unreachable. All
three cameras recovered via WSS and the browser sent no application-level
frame acknowledgments. The Pi passed 59 focused backend tests and the Mac
passed 519 frontend tests. [Protocol and signaling](https://github.com/vincent-tvincent/soarm-station-runtime/blob/bafbf7a3f13d93b3ba23a40f992bbe4a51098349/docs/web-api.md#browser-camera-video-over-udp)

A separate eight-second Chrome run counted the browser compositor’s
`presentedFrames` (callbacks can cover multiple presented frames).
At 320×240 it presented 18.38 FPS forward, 14.00 FPS overview and 13.88 FPS
wrist. Changing the shared resolution to 160×120 replaced all three peers
and produced 160×120 UDP video on every feed.

A constrained Tailscale-only ICE check was also run in an isolated browser.
The first trial received video and then fell back to WSS. A second ten-second
trial sustained all three streams over selected UDP host candidates. After
filtering the Pi's host candidates to its Tailscale addresses, Chrome selected
IPv6 and counted 16.9, 13.6 and 13.7 presented FPS respectively. The test script
expected an IPv4 classification and flagged this run despite connected DTLS,
received/decoded RTP and no WSS fallback during that window. The two short
runs show the overlay path can carry UDP media and that its availability
varied. Tailscale can carry that application traffic through its own relay.
