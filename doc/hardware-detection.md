# SO-ARM-101 Hardware Detection

## Current split-host topology (September 3, 2026)

The Mac owns only the leader. Linux host
`blue-lobster-ms-7c77.tail521c60.ts.net` (`100.110.26.36`) owns the follower,
cameras, runtime, dashboard, and datasets. Its stable identities are:

- follower: `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B61036892-if00`;
- global: `/dev/v4l/by-id/usb-Arducam_Technology_Co.__Ltd._Arducam-5648-5MP-S-HDR_SN0001-video-index0`;
- wrist: `/dev/v4l/by-id/usb-CN02KX4NLG0004ABK00_USB_Camera_CN02KX4NLG0004ABK00-video-index0`.

The index1 nodes are secondary V4L interfaces, not capture identities. See
`doc/split-host-remote-control.md`. Historical macOS follower/camera notes
below remain diagnostic history but no longer describe active ownership.

The initial arm/global-camera mapping was verified on July 12, 2026. The wrist
camera identity was verified on July 27, 2026.

## Detected hardware

| Hardware | macOS device or identity | Status |
| --- | --- | --- |
| Follower arm | `/dev/cu.usbmodem5B610368921` | Connected and detected |
| Leader arm | `/dev/cu.usbmodem5B3D0428551` | Identified; unplugged during the verification scan |
| Global camera | `Arducam-5648-5MP-S-HDR`, serial `SN0001` | Known identity; verified July 12, 2026 |
| Wrist camera | `USB Camera`, serial `CN02KX4NLG0004ABK00`, USB `1e45:0209` | Connected and detected July 27, 2026 |

Camera roles are identified by the product and serial names above, never by a
saved OpenCV index. A July 28 dual-stream check caught an incorrect assumption
that index `0` was the global camera. That mapping has been removed: numeric
indices are temporary backend handles and can change after reconnecting a
camera, rebooting, or changing the set of available cameras.

On a Chinese-language macOS installation, AVFoundation localizes the wrist
camera product name from the USB-registry identity `USB Camera` to `USB相机`.
`stream_camera.py` treats these as aliases for the same named wrist device.

## Interactive UI video-source scan (August 4, 2026; superseded)

The physical interactive server enumerated the following current AVFoundation
sources before opening any camera or the follower:

| Temporary index | AVFoundation name | UI capture profile |
| --- | --- | --- |
| 0 | `Brio 100` | Native mode |
| 1 | `USB相机` | Verified 640x480 at 30 FPS |
| 2 | `Arducam-5648-5MP-S-HDR` | Verified 1280x720 at 30 FPS |
| 3 | `FaceTime高清相机` | Native mode |
| 4 | `“Vincent Pu (2)”的桌上视角相机` | Native mode |
| 5 | `“Vincent Pu (2)”的相机` | Native mode |
| 6 | `Capture screen 0` | Native mode |
| 7 | `Capture screen 1` | Native mode |

The setup page showed all eight sources in both role selectors. A browser smoke
test changed the global selection to `Brio 100` and the wrist selection to
`FaceTime高清相机`; both choices persisted through repeated 100-ms runtime
snapshots while the Arm control and both image requests remained disabled.
This verified source enumeration and selection only; those two alternate
cameras were not opened. Indices remain temporary and must be rediscovered on
every server launch.

A later live role check invalidated the assumption that an FFmpeg-listed
AVFoundation index can be passed directly to LeRobot's OpenCV camera backend.
The browser correctly preserved `global=Arducam [2]` and `wrist=USB相机 [1]`, but
OpenCV index 2 delivered the mounted wrist view while index 1 delivered the
global/room view. A separate OpenCV index-0 frame showed the Brio-facing view.
The labels were therefore wrong even though the browser-to-backend role keys
were internally consistent.

The interactive server no longer opens every camera for discovery or previews.
It asks AVFoundation only for device metadata, excludes screen and Desk View
entries, and lists neutral `OpenCV source N` slots. FFmpeg names are used only
to estimate the number of slots, never as an OpenCV name/index mapping. The
operator selects two sources and independent resolutions, clicks Connect once,
and identifies the roles from the two live panels. After connection, each
camera card can replace its own source or resolution without reconnecting the
follower or the other camera. A dead OpenCV read thread is isolated to that
feed instead of aborting arm control. `--camera-count=N` is an explicit
fallback when macOS metadata produces the wrong neutral slot count.
UVC vendor/product IDs remain authoritative for UVC controls.

### August 4 late-session index/profile failure

A later physical-UI run reconfirmed why an OpenCV index cannot be persisted as
a camera identity. With the follower disarmed, USB-registry inspection still
showed the Brio, Arducam (`SN0001`), and wrist `USB Camera`
(`CN02KX4NLG0004ABK00`) connected. Nevertheless, the active server observed:

- OpenCV source `0` produced a live 640x480 room view, not the wrist view;
- source `1` returned 640x360 frames while the selected role required 640x480,
  so LeRobot rejected the dimension mismatch and its read thread stopped;
- source `2` opened a read thread but every hardware read returned
  `status=False`, then connection timed out after the one-second warm-up;
- source `3` also returned 640x360 when configured for 640x480.

This was a capture-index/profile failure, not evidence that the wrist USB
device was unplugged. Stop the physical server before independent camera
discovery and identify the current wrist view again. Do not infer the role from
any earlier source number.

### August 5 live profile and recovery observation

In the current LeRobot 0.6 physical-runtime factory, `Native / camera default`
cannot be used for the initial robot connection because the official camera
configuration requires explicit `width` and `height`.  Start with an explicit
common profile such as 640x480, then change that camera independently if the
live feed proves a different mode is required.

For this session, OpenCV source `1` showed the global view and source `2` showed
the mounted wrist view at 640x480. These remain temporary handles, not stable
identities. Source `2` repeatedly returned `status=False` until its LeRobot
read thread stopped. While arm motion is enabled, the interactive runtime now
reports that feed as a camera issue and defers automatic disconnect/reconnect;
otherwise the synchronous recovery can monopolize serialized follower I/O and
cause unrelated motor observation or dispatch timeouts. Use **Apply wrist
only** to retry that feed when operationally appropriate. Camera retry and
role reassignment do not change the arm's torque state. A role-local retry in
this run still failed with `Timed out waiting for frame from camera
OpenCVCamera(2) after 1000 ms`; the follower stayed connected and torque stayed
enabled, confirming that the remaining source-2 fault is capture-side rather
than an arm-control or IK failure.

#### August 5 wrist freeze root cause and verified profile

The earlier capture-side diagnosis was narrowed further. With source 2 fully
released by the dashboard, both FFmpeg/AVFoundation and a direct OpenCV test
captured fresh frames from the mounted `USB Camera` (`1e45:0209`). The direct
OpenCV path reported its working native mode as 1920x1080 at 25 FPS and returned
30 valid frames out of 30. The device was therefore neither unplugged nor
firmware-stalled.

The failure was caused by the interactive camera factory forcing `fourcc=MJPG`
on macOS. AVFoundation rejected that pixel format, silently negotiated a
different 640x480 capture mode, and source 2 then opened but returned
`status=False` until LeRobot stopped its read thread. The runtime now leaves
FOURCC unset on macOS so AVFoundation chooses a supported native pixel format.
The physical server was restarted with global source 1 at 640x480 and wrist
source 2 at 1920x1080. Both feeds remained live for more than 30 seconds and
through a complete physical Fold transition, with no camera read, freshness,
or reconnect warning. Torque remained enabled after the transition and all six
actuators reported no protection fault.
The physical dashboard previously defaulted the wrist role to 1920x1080. A
later simultaneous-camera run showed that mode repeatedly returning
`status=False`, while 640x480 recovered and remained live with the new
self-reopening read thread. The fresh-server wrist default is therefore
640x480; each camera's selector remains independently editable.

The verified 1920x1080 wrist mode reports 25 FPS. Its role-specific capture
request is now capped at 25 FPS during initial connection and role-local
reconfiguration; requesting 30 FPS could open successfully and then degrade
into repeated AVFoundation `status=False` reads.

On August 5, a fresh physical connection observed source 1 returning `640x360`
while the role requested `640x480`; LeRobot stopped that camera read thread
because the frame shape did not match. That observation previously led to a
`640x360` global startup default. As of August 11, both camera roles instead
default to the requested common `640x480` profile. If a selected source cannot
provide it, connection fails visibly and the operator can choose a different
resolution for that role without changing torque or reconnecting the other
camera.

During the same correction, `uvc-util` identified the global Arducam as
`0x0c40:0x0454`. Its `auto-exposure-mode` was changed from manual value `1` to
automatic value `8`, and a readback returned `auto-exposure-mode = 8`.

On August 4, 2026, the documented sunlight profile was restored after the
global-camera gain was judged too high. Live readback confirmed automatic
exposure `8`, exposure priority `1`, gain `0`, saturation `64`, contrast `32`,
brightness `0`, gamma `100`, backlight compensation `1`, automatic white
balance, and autofocus. The instantaneous automatic readbacks were exposure
`2000`, white balance `4600 K`, and focus `570`; unlike the static profile
controls, those three values can change with the scene and illumination. The
physical UI was stopped before applying the profile so it could release both
cameras and disconnect the follower with torque off.

## Identification method

Initially, both arm controllers appeared as generic `USB Single Serial` devices. The leader arm was then unplugged and the remaining serial device was `/dev/cu.usbmodem5B610368921`. Therefore, the remaining device is the follower arm and `/dev/cu.usbmodem5B3D0428551` is the leader arm.

The Arducam was identified directly from its USB product name and serial number.

## Wrist camera scan (July 27, 2026)

The newly mounted wrist camera was detected in the macOS USB registry with:

- product name: `USB Camera`;
- USB serial: `CN02KX4NLG0004ABK00`;
- vendor/product ID: `1e45:0209`;
- USB location ID: `0x22100000`;
- negotiated USB link speed: 480 Mb/s (USB 2.0 high speed).

This is the stable identity to use when distinguishing the wrist camera from
other cameras. The OpenCV/LeRobot index and supported video profiles were not
verified in this scan because macOS denied Camera access to the Codex process.
Run the following from a terminal that has Camera permission:

```bash
lerobot-find-cameras opencv \
  --record-time-s 6 \
  --output-dir outputs/captured_images
```

Camera indices can change after reconnecting devices. Re-run discovery and
match the reported device name to the stable identities above; do not infer a
camera role from its numeric position.

## Wrist-mount geometry boundary (July 27, 2026)

The camera's electrical identity is verified, but the exact installed bracket
variant has not been identified. The official SO-ARM checkout contains several
different wrist-camera mount designs, and the stock SO-101 URDF/MJCF contains
none of their bracket, PCB, lens, connector, or cable geometry. Therefore a
stock-model MuJoCo pass cannot certify physical camera clearance. Identify the
installed mount and add its complete envelope before relying on simulated
collision checks for larger autonomous motion.

## Empirical camera/base-joint contact boundary (July 28, 2026)

The follower was manually placed at the observed boundary where the official
wrist camera touches the rotating base-joint assembly. A read-only low-level
LeRobot bus capture verified all six torque registers were disabled before
and after the pose read:

```text
[-2.549, -105.319, 95.780, 48.132, 91.121] degrees
gripper = 3.361
```

No torque, target, or configuration write was sent. The saved boundary is:

```text
calibration/wrist_camera/waveshare_follower_base_contact.json
```

The safety comparison uses the end-effector pose relative to `shoulder_link`,
the rotating frame after `shoulder_pan`, rather than world coordinates. This
makes the boundary invariant to base-joint rotation. Inside a 30 mm
neighborhood of the captured relative gripper location, a pose is rejected
when the gripper-frame `+Z` approach axis points farther downward than the
captured `38.593°` downward elevation and wrist roll is in the dangerous zone.

A second read-only capture on July 28, 2026 recorded the operator-designated
left/right-symmetric, non-interfering pose:

```text
[3.516, -101.011, 96.044, 72.044, 35.560] degrees
gripper = 3.361
```

All six torque registers were zero before and after, with zero target,
configuration, or torque writes.

After noticing the wrist joint's mechanical limiter, the operator manually
placed the arm at the other edge of the dangerous roll zone. A third
torque-off, zero-write capture recorded:

```text
[0.615, -105.407, 94.198, 77.231, 151.604] degrees
gripper = 3.361
```

The operator then rotated from that second edge back toward the previous danger
edge so the direction could be measured. A fourth torque-off, zero-write
capture recorded:

```text
[-0.264, -105.407, 94.637, 75.121, 35.033] degrees
gripper = 3.361
```

The signed wrist-roll change in the physical direction used was
`35.033° - 151.604° = -116.571°`. Therefore the two measured danger edges are
`+35.033°` and `+151.604°`, separated by `116.571°` on the shorter arc. The
original `+91.121°` camera-contact roll lies inside this interval; it is a
contact sample, not an arc endpoint. This replaces both earlier inferences.

The boundary now rejects only when all three conditions hold:

1. relative gripper position is within 30 mm of the contact position;
2. approach-axis downward elevation is greater than `38.593°`;
3. wrist roll lies on the inclusive shorter arc from `+35.033°` to
   `+151.604°`.

Orientation is not blanket-limited outside that localized conjunction.

This is one empirically supplied hazard rule, not a complete rigid-camera or
flexible-cable collision model. The file is bound to the current URDF and
follower calibration hashes and must be recaptured after either changes.
