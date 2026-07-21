# LeRobot Basic Commands for the Waveshare SO-ARM101

This is a local quick reference for the Waveshare SO-ARM101 leader, follower, and Arducam connected to this Mac. It matches the installed LeRobot `0.6.0` command-line interface.

## Known hardware mapping

| Device | Local identity |
| --- | --- |
| Leader arm | `/dev/cu.usbmodem5B3D0428551` |
| Follower arm | `/dev/cu.usbmodem5B610368921` |
| Camera | `Arducam-5648-5MP-S-HDR`, USB serial `SN0001` |
| Leader calibration ID | `waveshare_leader` |
| Follower calibration ID | `waveshare_follower` |

USB port names can change after reconnecting hardware. Recheck them before motor setup, calibration, recording, or replay if the commands stop connecting.

## Environment setup

Activate the existing environment:

```bash
cd "/Users/vincentpu/Library/CloudStorage/OneDrive-个人/so-arm"
source .venv/bin/activate
```

Install only SO-ARM motor-control support:

```bash
python -m pip install "lerobot[feetech]"
```

Install the complete command set needed for recording, replay, and dataset visualization:

```bash
python -m pip install "lerobot[core_scripts,feetech]"
```

The current environment has `lerobot[feetech]`, but `lerobot-record`, `lerobot-replay`, and `lerobot-dataset-viz` will require the `core_scripts` installation above.

Check the installed version:

```bash
python -c 'import importlib.metadata as m; print(m.version("lerobot"))'
```

## Command order for a new kit

```text
find ports
→ assign motor IDs
→ assemble and wire arms
→ calibrate follower and leader
→ test teleoperation
→ find and test camera
→ record demonstrations
→ visualize/replay dataset
→ train and evaluate a policy
```

## Common SO-ARM parameters

These parameters appear in several commands.

| Parameter | Meaning |
| --- | --- |
| `--robot.type=so101_follower` | Select the SO-101 follower implementation. Use this for the powered arm that executes motion. |
| `--robot.port=PATH` | Serial port for the follower controller. |
| `--robot.id=NAME` | Stable logical name used to find the follower calibration file. Use the same value during calibration, teleoperation, recording, and replay. |
| `--robot.calibration_dir=PATH` | Optional custom calibration directory. Omit it to use the LeRobot/Hugging Face cache. |
| `--robot.disable_torque_on_disconnect=true\|false` | Whether LeRobot disables follower torque when disconnecting. The normal safe default is `true`. |
| `--robot.max_relative_target=VALUE` | Optional safety limit on how far a target may change in one command, in degrees. It can be one number for all motors or a dictionary of motor-specific limits. The default is no relative limit. |
| `--robot.use_degrees=true\|false` | Represent joint positions in degrees. SO-101 defaults to `true`; keep it consistent across calibration, datasets, and policies. |
| `--robot.cameras=DICT` | Dictionary of cameras attached to the follower observation. See the camera section below. |
| `--teleop.type=so101_leader` | Select the SO-101 leader as the teleoperator. |
| `--teleop.port=PATH` | Serial port for the leader controller. |
| `--teleop.id=NAME` | Stable logical name used to find the leader calibration file. |
| `--teleop.calibration_dir=PATH` | Optional custom leader calibration directory. |
| `--teleop.use_degrees=true\|false` | Represent leader positions in degrees. Keep it `true` for this setup. |
| `--config_path=PATH` | Load parameters from a Draccus configuration file instead of specifying everything on the command line. |

Boolean values are written explicitly, such as `--display_data=true` or `--dataset.push_to_hub=false`.

## 1. Find an arm's serial port

```bash
lerobot-find-port
```

The command has no useful configuration parameters. It lists serial ports, asks you to unplug one controller, compares the new list, and reports the removed port. Reconnect the controller afterward.

On this Mac, prefer `/dev/cu.usbmodem...` for outgoing serial communication. The matching `/dev/tty.usbmodem...` device is the dial-in form.

## 2. Assign motor IDs and baud rate

Only perform initial motor setup when IDs have not been assigned. Each factory-default servo has ID 1, so connect exactly one servo to the controller at each prompt.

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

Relevant parameters:

| Parameter | Required? | Meaning |
| --- | --- | --- |
| `--robot.type` or `--teleop.type` | Yes | Choose whether the connected controller belongs to the follower or leader. Supply exactly one side, not both. |
| `--robot.port` or `--teleop.port` | Yes | Controller serial device. |
| `--robot.id` or `--teleop.id` | No | Not needed for ID assignment; it only supplies a logical device name. |
| `--config_path` | No | Alternative configuration-file input. |

SO-ARM joint IDs:

| Joint | ID |
| --- | ---: |
| `shoulder_pan` / base | 1 |
| `shoulder_lift` | 2 |
| `elbow_flex` | 3 |
| `wrist_flex` | 4 |
| `wrist_roll` | 5 |
| `gripper` | 6 |

Power off before connecting or disconnecting any three-wire servo cable.

## 3. Calibrate the arms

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

Relevant parameters:

| Parameter | Meaning |
| --- | --- |
| `--robot.type`, `--robot.port`, `--robot.id` | Calibrate the follower. |
| `--teleop.type`, `--teleop.port`, `--teleop.id` | Calibrate the leader. |
| `--*.calibration_dir=PATH` | Store/read calibration somewhere other than the default cache. |
| `--*.use_degrees=true` | Keep SO-101 position units in degrees. |

Choose exactly one device: `robot` or `teleop`. First place every joint near the midpoint of its safe mechanical range. After pressing Enter, move every requested joint through its entire safe range without forcing a hard stop.

Default calibration files are stored under:

```text
~/.cache/huggingface/lerobot/calibration/robots/
~/.cache/huggingface/lerobot/calibration/teleoperators/
```

## 4. Teleoperate the follower with the leader

```bash
lerobot-teleoperate \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921 \
  --robot.id=waveshare_follower \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.usbmodem5B3D0428551 \
  --teleop.id=waveshare_leader \
  --fps=60 \
  --display_data=false
```

Stop safely with `Ctrl+C`.

Teleoperation parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--fps=N` | `60` | Maximum control-loop frequency. It does not guarantee the requested rate if servo communication takes longer. |
| `--teleop_time_s=SECONDS` | unlimited | Stop automatically after this duration. Omit it to run until `Ctrl+C`. |
| `--display_data=true\|false` | `false` | Show camera images, joint observations, and actions in a visualization backend. Displaying data adds load. |
| `--display_mode=rerun\|foxglove` | `rerun` | Visualization backend used when display is enabled. |
| `--display_ip=ADDRESS` | local/default | Remote Rerun target, or Foxglove bind interface. Use `127.0.0.1` for local-only and `0.0.0.0` only when other machines must connect. |
| `--display_port=PORT` | backend default | Remote Rerun or Foxglove WebSocket port. |
| `--display_compressed_images=true\|false` | `false` | Send JPEG-compressed images to the viewer to reduce network bandwidth and increase encoding work. |
| Common `--robot.*` parameters | varies | Follower identity, port, safety, calibration, and camera configuration. |
| Common `--teleop.*` parameters | varies | Leader identity, port, and calibration configuration. |

To test a higher control frequency, raise it gradually:

```bash
--fps=75
```

Stability is more important than the requested value. `Incorrect status packet` and `There is no status packet` indicate a servo-bus/USB/power communication problem and may become more frequent at higher rates.

## 5. Discover cameras

```bash
lerobot-find-cameras opencv \
  --record-time-s 6 \
  --output-dir outputs/captured_images
```

Parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| positional `opencv` | all supported types | Search OpenCV/USB cameras. `realsense` selects RealSense cameras. Omitting the value checks every supported type. |
| `--record-time-s=SECONDS` | `6` | How long to attempt capturing frames from each detected camera. |
| `--output-dir=PATH` | `outputs/captured_images` | Directory where test images are saved. |

macOS must grant Camera access to the Terminal application under **System Settings > Privacy & Security > Camera**. Camera indices can change after rebooting or reconnecting devices.

## 6. Configure the Arducam in LeRobot

After `lerobot-find-cameras opencv` reports the Arducam index, use a camera dictionary. Replace `<ARDUCAM_INDEX>`:

```bash
--robot.cameras='{wrist: {type: opencv, index_or_path: <ARDUCAM_INDEX>, width: 1280, height: 720, fps: 30, fourcc: MJPG, backend: 1200}}'
```

OpenCV camera parameters:

| Key | Meaning |
| --- | --- |
| dictionary key `wrist` | Name stored in observations and datasets. Keep it consistent between recording and policy use. |
| `type: opencv` | Use LeRobot's OpenCV camera implementation. |
| `index_or_path` | Integer camera index, or a video-file path. |
| `width` | Requested image width. The camera may fall back if unsupported. |
| `height` | Requested image height. |
| `fps` | Requested camera frame rate. This is separate from teleoperation/dataset FPS. |
| `color_mode` | `rgb` or `bgr`; default is `rgb`. |
| `rotation` | `0`, `90`, `180`, or `-90` degrees. Default is `0`. |
| `warmup_s` | Seconds to read/discard frames while the camera stabilizes; default is `1`. |
| `fourcc` | Optional four-character capture format such as `MJPG` or `YUYV`. `MJPG` can reduce USB bandwidth at high resolution. |
| `backend` | OpenCV backend number. `1200` is AVFoundation on macOS; `0` lets OpenCV choose. |

Teleoperate with the wrist camera:

```bash
lerobot-teleoperate \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921 \
  --robot.id=waveshare_follower \
  --robot.cameras='{wrist: {type: opencv, index_or_path: <ARDUCAM_INDEX>, width: 1280, height: 720, fps: 30, fourcc: MJPG, backend: 1200}}' \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.usbmodem5B3D0428551 \
  --teleop.id=waveshare_leader \
  --fps=30 \
  --display_data=true
```

## 7. Local browser camera stream

This workspace includes `stream_camera.py`:

```bash
python stream_camera.py \
  --camera <ARDUCAM_INDEX> \
  --width 1280 \
  --height 720 \
  --fps 30 \
  --quality 70 \
  --port 8000
```

Open <http://127.0.0.1:8000> and stop with `Ctrl+C`.

Parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--camera=N` | `0` | OpenCV camera index. |
| `--width=N` | `1280` | Requested capture width. |
| `--height=N` | `720` | Requested capture height. |
| `--fps=N` | `30` | Requested capture frame rate. |
| `--quality=20..95` | `70` | JPEG quality for browser streaming. Lower values reduce encoding/network load without changing resolution. |
| `--port=N` | `8000` | Local HTTP port. |

Do not open the same camera simultaneously in this script and LeRobot unless the macOS camera backend supports sharing it.

## 8. Record a demonstration dataset

Install `lerobot[core_scripts,feetech]` first. Replace `<HF_USER>` and `<ARDUCAM_INDEX>`:

```bash
lerobot-record \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921 \
  --robot.id=waveshare_follower \
  --robot.cameras='{wrist: {type: opencv, index_or_path: <ARDUCAM_INDEX>, width: 1280, height: 720, fps: 30, fourcc: MJPG, backend: 1200}}' \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.usbmodem5B3D0428551 \
  --teleop.id=waveshare_leader \
  --dataset.repo_id=<HF_USER>/so101_wrist_task \
  --dataset.single_task="Pick up the object and place it in the target" \
  --dataset.fps=30 \
  --dataset.episode_time_s=60 \
  --dataset.reset_time_s=30 \
  --dataset.num_episodes=50 \
  --dataset.push_to_hub=false \
  --dataset.streaming_encoding=true \
  --display_data=true
```

Record-level parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--display_data` | `false` | Display observations/actions while recording. |
| `--display_mode` | `rerun` | `rerun` or `foxglove`. |
| `--display_ip` | local/default | Remote target or server bind address. |
| `--display_port` | backend default | Visualization port. |
| `--display_compressed_images` | `false` | Compress images sent to visualization. This does not define dataset video compression. |
| `--play_sounds` | `true` | Speak recording/reset events. |
| `--resume` | `false` | Continue an existing compatible dataset instead of creating a new one. |

Dataset parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--dataset.repo_id=OWNER/NAME` | empty/required in practice | Dataset identifier and default cache subdirectory. |
| `--dataset.single_task=TEXT` | empty | Short, accurate task description stored with every episode. |
| `--dataset.root=PATH` | HF cache | Explicit local dataset directory. |
| `--dataset.fps=N` | `30` | Dataset/control sampling rate. It should be sustainable by the robot and camera. |
| `--dataset.episode_time_s=SECONDS` | `60` | Maximum demonstration duration per episode. |
| `--dataset.reset_time_s=SECONDS` | `60` | Time allowed to reset objects between episodes. |
| `--dataset.num_episodes=N` | `50` | Number of episodes to collect. |
| `--dataset.video=true\|false` | `true` | Store camera frames as encoded video. |
| `--dataset.push_to_hub=true\|false` | `true` | Upload to Hugging Face after recording. Set `false` for local-only testing. |
| `--dataset.private=true\|false` | account/org default | Make an uploaded dataset private or public. Only relevant when pushing. |
| `--dataset.tags='[tag1,tag2]'` | none | Optional Hugging Face dataset tags. |
| `--dataset.num_image_writer_processes=N` | `0` | PNG writer subprocesses when not streaming. Start with zero. |
| `--dataset.num_image_writer_threads_per_camera=N` | `4` | PNG writer threads per camera. Too many can destabilize control FPS. |
| `--dataset.video_encoding_batch_size=N` | `1` | Episodes collected before batch video encoding. |
| `--dataset.streaming_encoding=true\|false` | `false` | Encode video during capture rather than first saving PNG frames. |
| `--dataset.encoder_queue_maxsize=N` | `30` | Maximum queued frames per camera during streaming encoding. |
| `--dataset.encoder_threads=N` | codec default | Threads used by each streaming encoder. Lower values reduce CPU use. |
| `--dataset.rgb_encoder.*` | encoder defaults | Advanced RGB video codec, quality, GOP, and related settings. Keep defaults until basic recording is reliable. |
| `--dataset.depth_encoder.*` | encoder defaults | Advanced depth-video encoder settings; not relevant to the RGB Arducam. |

Recording keyboard controls in the current workflow:

| Key | Action |
| --- | --- |
| Right Arrow | Finish the current episode/reset phase early and continue. |
| Left Arrow | Cancel and rerecord the current episode. |
| Escape | End the recording session cleanly and finalize the dataset. |

## 9. Replay a recorded episode

Replaying sends stored actions to the physical follower. Clamp the arm, clear the workspace, and keep access to power.

```bash
lerobot-replay \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.usbmodem5B610368921 \
  --robot.id=waveshare_follower \
  --dataset.repo_id=<HF_USER>/so101_wrist_task \
  --dataset.episode=0 \
  --play_sounds=true
```

Parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--dataset.repo_id=OWNER/NAME` | required | Dataset to load. |
| `--dataset.episode=N` | required | Zero-based episode number. |
| `--dataset.root=PATH` | HF cache | Explicit local dataset directory. |
| `--dataset.fps=N` | `30` in the config | Replay limit; stored dataset timing is used by the current implementation. |
| `--play_sounds=true\|false` | `true` | Speak replay events. |
| Common `--robot.*` | varies | Physical follower receiving the actions. Its calibration and joint convention must match the dataset. |

## 10. Visualize a dataset episode

```bash
lerobot-dataset-viz \
  --repo-id <HF_USER>/so101_wrist_task \
  --episode-index 0 \
  --display-mode rerun \
  --mode local
```

Parameters:

| Parameter | Default | Meaning |
| --- | ---: | --- |
| `--repo-id=OWNER/NAME` | required | Dataset identifier. |
| `--episode-index=N` | required | Zero-based episode to visualize. |
| `--root=PATH` | HF cache | Explicit local dataset root. |
| `--output-dir=PATH` | none | Directory for a saved `.rrd` when `--save 1` is used. |
| `--batch-size=N` | `32` | Frames loaded per DataLoader batch. |
| `--num-workers=N` | `4` | DataLoader worker processes. On macOS, lower this if multiprocessing causes trouble. |
| `--mode=local\|distant` | `local` | Launch locally, or serve a remote Rerun session. |
| `--web-port=N` | `9090` Rerun / `8765` Foxglove | Web or WebSocket port. |
| `--grpc-port=N` | `9876` | Rerun gRPC port in distant mode. |
| `--save=0\|1` | `0` | Save an `.rrd` instead of opening the viewer. |
| `--tolerance-s=SECONDS` | `1e-4` | Timestamp-vs-FPS validation tolerance. |
| `--display-compressed-images` | off | Display JPEG-compressed instead of raw images. This is a flag with no value. |
| `--display-mode=rerun\|foxglove` | `rerun` | Visualization system. |
| `--host=ADDRESS` | `127.0.0.1` | Foxglove bind address. |
| `--no-autoplay` | off | Prevent Foxglove playback from starting automatically. |

## Later-stage commands

These are part of LeRobot but are not hardware bring-up basics:

| Command | Purpose |
| --- | --- |
| `lerobot-train` | Train a policy. Parameters depend heavily on the selected policy (`act`, `smolvla`, and others), compute device, dataset, and checkpoint strategy. |
| `lerobot-eval` / `lerobot-rollout` | Run a trained policy and optionally record rollouts. This can move the physical robot autonomously. |
| `lerobot-info` | Inspect LeRobot/dataset information. |
| `lerobot-edit-dataset` | Edit dataset metadata or episodes. |
| `lerobot-find-joint-limits` | Interactively determine safe joint limits for supported robots. |

Always inspect version-specific options before using a later-stage command:

```bash
COMMAND --help
```

## Troubleshooting quick reference

| Message | Interpretation | First checks |
| --- | --- | --- |
| `Incorrect status packet` | A servo response was malformed or collided. | Reseat the three-wire chain, verify stable 12 V power, shorten questionable cables, reduce loop FPS. |
| `There is no status packet` | The servo bus did not respond. | Check controller-to-base cable, power, USB connection, and all servo LEDs. |
| Camera access denied | macOS privacy permission blocked OpenCV. | Enable the Terminal app in Privacy & Security > Camera. |
| Camera opens but is slow | Unsupported profile, encoding load, or buffering. | Confirm camera profile, try `fourcc: MJPG`, and lower JPEG quality without lowering capture resolution. |
| Calibration not found | The runtime `id` differs from the calibration `id`. | Reuse `waveshare_follower` and `waveshare_leader` exactly. |
| `datasets is required but not installed` | Only the Feetech extra is installed. | Install `python -m pip install "lerobot[core_scripts,feetech]"`. |

## References

- [LeRobot SO-101 guide](https://huggingface.co/docs/lerobot/en/so101)
- [LeRobot camera guide](https://huggingface.co/docs/lerobot/en/cameras)
- [LeRobot command cheat sheet](https://huggingface.co/docs/lerobot/en/cheat-sheet)
- [Waveshare SO-ARM100/101 guide](https://www.waveshare.com/wiki/SO-ARM100/101)
