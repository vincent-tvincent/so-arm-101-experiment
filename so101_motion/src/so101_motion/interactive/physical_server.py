"""Command-line entry point for confirmed physical interactive control."""

from __future__ import annotations

import argparse
import math
import os
import stat
import subprocess
import sys
from pathlib import Path
from typing import Mapping
from urllib.parse import urlparse

from .physical_bootstrap import PhysicalRuntimeBootstrap
from .physical_runtime import (
    CameraDeviceConfig,
    PhysicalRuntime,
    default_camera_fourcc,
    make_official_follower_factory,
)
from .leader_control import make_official_leader_factory
from .remote_leader import RemoteLeaderPoseSource, load_auth_token, validate_tailscale_ipv4
from .server import MAX_WEBSOCKET_MESSAGE_BYTES, create_app


CAMERA_RESOLUTION_OPTIONS: tuple[dict[str, object], ...] = (
    {"key": "native", "label": "Native / camera default", "width": None, "height": None},
    {"key": "320x240", "label": "320 x 240", "width": 320, "height": 240},
    {"key": "640x360", "label": "640 x 360", "width": 640, "height": 360},
    {"key": "640x480", "label": "640 x 480", "width": 640, "height": 480},
    {"key": "1280x720", "label": "1280 x 720", "width": 1280, "height": 720},
    {"key": "1920x1080", "label": "1920 x 1080", "width": 1920, "height": 1080},
    {"key": "2592x1944", "label": "2592 x 1944", "width": 2592, "height": 1944},
)
DEFAULT_CAMERA_RESOLUTIONS = {"global": "640x480", "wrist": "640x480"}
EXPECTED_FOLLOWER_SERIAL = "5B61036892"
EXPECTED_GLOBAL_CAMERA_SERIAL = "SN0001"
EXPECTED_WRIST_CAMERA_SERIAL = "CN02KX4NLG0004ABK00"


def _camera_catalog(
    devices: list[Mapping[str, object]],
) -> tuple[dict[str, object], ...]:
    """Build neutral browser labels for metadata-only OpenCV source slots.

    FFmpeg's AVFoundation list uses a different, unstable index order on this
    Mac. LeRobot ultimately opens OpenCV indices, so AVFoundation names must
    not be attached to these slots without opening the cameras.
    """
    catalog = []
    for device in devices:
        raw_id = device["id"]
        index = int(raw_id) if isinstance(raw_id, int) or str(raw_id).isdecimal() else str(raw_id)
        stable = isinstance(index, str)
        stable_name = Path(index).name if stable else ""
        if "SN0001" in stable_name or "Arducam-5648-5MP-S-HDR" in stable_name:
            display_name = f"Global · Arducam SN0001 · {stable_name}"
        elif "CN02KX4NLG0004ABK00" in stable_name:
            display_name = f"Wrist · USB Camera CN02KX4NLG0004ABK00 · {stable_name}"
        else:
            display_name = stable_name if stable else f"OpenCV source {index}"
        catalog.append(
            {
                "key": f"v4l2:{index}" if stable else f"opencv-{index}",
                "index": index,
                "name": display_name,
                "profile": "not opened during startup",
                "backend": str(device.get("backend_api", "OpenCV")),
            }
        )
    return tuple(catalog)


def _default_camera_selection(
    catalog: tuple[Mapping[str, object], ...],
    *,
    global_selector: str | None,
    wrist_selector: str | None,
    expected_global_serial: str = EXPECTED_GLOBAL_CAMERA_SERIAL,
    expected_wrist_serial: str = EXPECTED_WRIST_CAMERA_SERIAL,
) -> dict[str, str]:
    keys = [str(item["key"]) for item in catalog]

    def resolve(selector: str | None) -> str | None:
        if selector is None:
            return None
        candidate = f"opencv-{selector}" if selector.isdecimal() else selector
        if selector.startswith("/dev/v4l/by-id/"):
            candidate = f"v4l2:{selector}"
        return candidate if candidate in keys else None

    stable_catalog = any(key.startswith("v4l2:") for key in keys)

    def identity_key(serial: str, role: str) -> str:
        matches = [
            str(item["key"])
            for item in catalog
            if serial in str(item.get("index", ""))
        ]
        if len(matches) != 1:
            raise ValueError(
                f"expected exactly one stable {role} camera containing serial "
                f"{serial!r}; found {len(matches)}"
            )
        return matches[0]

    resolved_global = resolve(global_selector)
    resolved_wrist = resolve(wrist_selector)
    if stable_catalog:
        if global_selector is not None and resolved_global is None:
            raise ValueError(f"unknown stable global camera identity {global_selector!r}")
        if wrist_selector is not None and resolved_wrist is None:
            raise ValueError(f"unknown stable wrist camera identity {wrist_selector!r}")
        global_key = resolved_global or identity_key(expected_global_serial, "global")
        wrist_key = resolved_wrist or identity_key(expected_wrist_serial, "wrist")
        if expected_global_serial not in str(catalog[keys.index(global_key)]["index"]):
            raise ValueError("selected global camera does not match its expected serial")
        if expected_wrist_serial not in str(catalog[keys.index(wrist_key)]["index"]):
            raise ValueError("selected wrist camera does not match its expected serial")
    else:
        global_key = resolved_global or keys[0]
        wrist_key = resolved_wrist
    if wrist_key is None or wrist_key == global_key:
        wrist_key = next((key for key in keys if key != global_key), None)
    selection = {"global": global_key}
    if wrist_key is not None:
        selection["wrist"] = wrist_key
    return selection


def _selected_device_config(
    item: Mapping[str, object],
    *,
    role: str,
    verified_fps: float,
    resolution_key: str | None = None,
) -> CameraDeviceConfig:
    name = str(item["name"])
    raw_index = item["index"]
    index = int(raw_index) if isinstance(raw_index, int) or str(raw_index).isdecimal() else Path(str(raw_index))
    selected_key = resolution_key or DEFAULT_CAMERA_RESOLUTIONS[role]
    resolution = next(
        (
            option
            for option in CAMERA_RESOLUTION_OPTIONS
            if option["key"] == selected_key
        ),
        None,
    )
    if resolution is None:
        raise ValueError(f"unknown camera resolution {selected_key!r}")
    # The mounted 1e45:0209 wrist camera's verified 1920x1080 mode is 25 FPS.
    # Requesting the shared 30 FPS default at that resolution can open
    # successfully and then produce repeated status=False reads on AVFoundation.
    requested_capture_fps = max(1, int(round(float(verified_fps))))
    effective_fps = (
        min(requested_capture_fps, 25)
        if role == "wrist" and selected_key == "1920x1080"
        else requested_capture_fps
    )
    return CameraDeviceConfig(
        index=index,
        display_name=name,
        width=resolution["width"],
        height=resolution["height"],
        fps=effective_fps,
        fourcc=default_camera_fourcc(),
    )


def _metadata_only_camera_slots(
    avfoundation_devices: list[tuple[int, str]],
) -> list[dict[str, object]]:
    """Infer OpenCV's slot count without opening any camera.

    AVFoundation screen captures and Desk View are not entries in OpenCV's
    ``devicesWithMediaType:video`` array on the verified Mac. Device names are
    used only to exclude those virtual sources; their FFmpeg indices are never
    presented as OpenCV indices.
    """

    def is_opencv_camera(name: str) -> bool:
        folded = name.casefold()
        return not (
            folded.startswith("capture screen")
            or "desk view" in folded
            or "桌上视角" in name
        )

    count = sum(1 for _, name in avfoundation_devices if is_opencv_camera(name))
    return [
        {"id": index, "backend_api": "AVFOUNDATION"}
        for index in range(count)
    ]


def _discover_opencv_cameras(*, camera_count: int | None = None) -> list[dict[str, object]]:
    """Enumerate OpenCV slots from metadata without starting camera capture."""
    if sys.platform.startswith("linux"):
        if camera_count is not None:
            raise ValueError("--camera-count is macOS-only; Linux uses stable V4L2 by-id paths")
        return _discover_v4l2_cameras()

    from stream_camera import list_avfoundation_video_devices

    if camera_count is not None:
        if isinstance(camera_count, bool) or camera_count < 2:
            raise ValueError("camera_count must be at least two")
        return [
            {"id": index, "backend_api": "AVFOUNDATION"}
            for index in range(camera_count)
        ]
    return _metadata_only_camera_slots(list_avfoundation_video_devices())


def _discover_v4l2_cameras(
    root: Path = Path("/dev/v4l/by-id"),
) -> list[dict[str, object]]:
    """Return stable Linux capture identities, excluding secondary interfaces."""

    if not root.is_dir():
        return []
    devices = []
    for path in sorted(root.glob("*-video-index0")):
        devices.append(
            {
                "id": str(path),
                "backend_api": "V4L2",
                "stable_identity": True,
            }
        )
    return devices


def _default_workspace_root() -> Path:
    candidate = Path(__file__).resolve().parents[4]
    return candidate if (candidate / "so101_motion").exists() else Path.cwd().resolve()


def _tailscale_ipv4_addresses() -> set[str]:
    """Read locally assigned Tailscale addresses without accepting CGNAT alone."""

    commands = (
        ["tailscale", "ip", "-4"],
        ["ip", "-4", "-o", "addr", "show", "dev", "tailscale0"],
    )
    for command in commands:
        try:
            result = subprocess.run(
                command,
                check=True,
                capture_output=True,
                text=True,
                timeout=2.0,
            )
        except (OSError, subprocess.SubprocessError):
            continue
        addresses = set()
        for token in result.stdout.replace("/", " ").split():
            try:
                addresses.add(validate_tailscale_ipv4(token))
            except ValueError:
                continue
        if addresses:
            return addresses
    return set()


def _validate_local_tailscale_bind(value: str, assigned: set[str] | None = None) -> str:
    address = validate_tailscale_ipv4(value)
    available = _tailscale_ipv4_addresses() if assigned is None else set(assigned)
    if address not in available:
        raise ValueError(
            f"configured Tailscale bind {address} is not assigned to tailscale0; "
            f"locally reported addresses: {sorted(available)}"
        )
    return address


def _workspace_path(workspace: Path, value: Path | None, default: str | None = None) -> Path | None:
    path = Path(default) if value is None and default is not None else value
    if path is None:
        return None
    return path if path.is_absolute() else workspace / path


def _deployment_preflight(args, workspace: Path) -> list[str]:
    errors: list[str] = []
    serial = Path(args.serial_port)
    expected_follower = getattr(
        args, "expected_follower_usb_serial", EXPECTED_FOLLOWER_SERIAL
    )
    if sys.platform.startswith("linux"):
        if serial.parent != Path("/dev/serial/by-id") or expected_follower not in serial.name:
            errors.append(
                "follower must use the stable /dev/serial/by-id identity containing "
                f"{expected_follower!r}: {serial}"
            )
        errors.extend(
            _linux_character_device_errors(serial, "follower serial", index0=False)
        )
    elif not serial.exists():
        errors.append(f"follower serial path does not exist: {serial}")
    if serial.exists() and not os.access(serial, os.R_OK | os.W_OK):
        login_user = os.environ.get("USER", "blue-lobster")
        errors.append(
            f"follower serial path is not readable/writable: {serial}. "
            f"On Ubuntu run 'sudo usermod -aG dialout {login_user}', log out/in, then retry; "
            "do not chmod the device node."
        )
    for label, path in {
        "follower calibration": _workspace_path(workspace, args.calibration_dir, "calibration/so_follower"),
        "URDF": _workspace_path(workspace, args.urdf, "SO-ARM100/Simulation/SO101/so101_new_calib.urdf"),
        "wrist-camera boundary": _workspace_path(workspace, args.camera_boundary, "calibration/wrist_camera/waveshare_follower_base_contact.json"),
    }.items():
        expected = path / f"{args.robot_id}.json" if label == "follower calibration" else path
        if expected is None or not expected.exists():
            errors.append(f"{label} is missing: {expected}")
    if sys.platform.startswith("linux"):
        devices = _discover_v4l2_cameras()
        expected_global = getattr(
            args, "expected_global_camera_serial", EXPECTED_GLOBAL_CAMERA_SERIAL
        )
        expected_wrist = getattr(
            args, "expected_wrist_camera_serial", EXPECTED_WRIST_CAMERA_SERIAL
        )
        discovered = [str(item["id"]) for item in devices]

        def selected_path(selector, serial_number, role):
            if selector:
                value = str(selector)
                return Path(value.removeprefix("v4l2:"))
            matches = [Path(value) for value in discovered if serial_number in value]
            if len(matches) != 1:
                errors.append(
                    f"expected exactly one {role} camera containing serial "
                    f"{serial_number!r}; found {len(matches)}"
                )
                return None
            return matches[0]

        global_path = selected_path(
            getattr(args, "global_camera", None), expected_global, "global"
        )
        wrist_path = selected_path(
            getattr(args, "wrist_camera", None), expected_wrist, "wrist"
        )
        if global_path is not None:
            if expected_global not in global_path.name:
                errors.append("selected global camera does not match its expected serial")
            errors.extend(_linux_character_device_errors(global_path, "global camera", index0=True))
        if wrist_path is not None:
            if expected_wrist not in wrist_path.name:
                errors.append("selected wrist camera does not match its expected serial")
            errors.extend(_linux_character_device_errors(wrist_path, "wrist camera", index0=True))
        if global_path is not None and wrist_path is not None and global_path == wrist_path:
            errors.append("global and wrist camera identities must be distinct")
    for label, path in {
        "remote leader authentication token": args.remote_leader_auth_token_file,
        "remote UI authentication token": args.ui_auth_token_file,
    }.items():
        if path is not None:
            try:
                load_auth_token(path)
            except Exception as exc:
                errors.append(f"{label} is unusable: {type(exc).__name__}: {exc}")
    return errors


def _linux_character_device_errors(
    path: Path, label: str, *, index0: bool
) -> list[str]:
    errors = []
    required_parent = Path("/dev/v4l/by-id") if index0 else Path("/dev/serial/by-id")
    if path.parent != required_parent:
        errors.append(f"{label} must use a stable path under {required_parent}: {path}")
    if index0 and not path.name.endswith("-video-index0"):
        errors.append(f"{label} must use its video-index0 interface: {path}")
    if not path.is_symlink():
        errors.append(f"{label} stable identity is missing or is not a symlink: {path}")
        return errors
    try:
        target = path.resolve(strict=True)
    except (OSError, RuntimeError) as exc:
        errors.append(f"{label} stable symlink is broken: {path}: {exc}")
        return errors
    try:
        if not stat.S_ISCHR(target.stat().st_mode):
            errors.append(f"{label} does not resolve to a character device: {path} -> {target}")
    except OSError as exc:
        errors.append(f"{label} target cannot be inspected: {path}: {exc}")
    if not os.access(path, os.R_OK | os.W_OK):
        errors.append(f"{label} is not readable/writable: {path}")
    return errors


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run confirmed physical SO-101 keyboard teleoperation"
    )
    parser.add_argument("--serial-port", required=True)
    parser.add_argument(
        "--workspace-root", type=Path, default=_default_workspace_root(),
        help="explicit project root used to resolve every relative artifact path",
    )
    parser.add_argument("--robot-id", default="waveshare_follower")
    parser.add_argument("--expected-follower-usb-serial", default=EXPECTED_FOLLOWER_SERIAL)
    parser.add_argument("--expected-global-camera-serial", default=EXPECTED_GLOBAL_CAMERA_SERIAL)
    parser.add_argument("--expected-wrist-camera-serial", default=EXPECTED_WRIST_CAMERA_SERIAL)
    parser.add_argument(
        "--calibration-dir",
        type=Path,
        default=Path("calibration/so_follower"),
    )
    parser.add_argument(
        "--leader-port",
        help="optional SO-101 leader serial port; enables P source switching",
    )
    parser.add_argument("--leader-id", default="waveshare_leader")
    parser.add_argument(
        "--leader-calibration-dir",
        type=Path,
        default=Path("calibration/so_leader"),
    )
    parser.add_argument("--leader-pickup-tolerance-deg", type=float, default=15.0)
    parser.add_argument(
        "--leader-gripper-pickup-tolerance-units", type=float, default=20.0
    )
    parser.add_argument(
        "--global-camera",
        help="initial camera: stable V4L2 by-id path on Linux or OpenCV index on macOS",
    )
    parser.add_argument(
        "--wrist-camera",
        help="initial camera: stable V4L2 by-id path on Linux or OpenCV index on macOS",
    )
    parser.add_argument(
        "--camera-fps",
        type=float,
        default=30.0,
        help=(
            "best-effort camera capture, sampling, and browser-delivery target "
            "for both cameras (default: 30 FPS; dataset FPS is separate)"
        ),
    )
    parser.add_argument(
        "--camera-count",
        type=int,
        help=(
            "optional number of neutral OpenCV source slots to list without probing; "
            "macOS-only, normally inferred from AVFoundation metadata"
        ),
    )
    parser.add_argument(
        "--global-resolution",
        choices=tuple(str(item["key"]) for item in CAMERA_RESOLUTION_OPTIONS),
        default=DEFAULT_CAMERA_RESOLUTIONS["global"],
        help="initial global-camera resolution selection",
    )
    parser.add_argument(
        "--wrist-resolution",
        choices=tuple(str(item["key"]) for item in CAMERA_RESOLUTION_OPTIONS),
        default=DEFAULT_CAMERA_RESOLUTIONS["wrist"],
        help="initial wrist-camera resolution selection",
    )
    parser.add_argument(
        "--motor-io-retries",
        type=int,
        default=3,
        help="additional LeRobot retries for transient single-motor setup I/O",
    )
    parser.add_argument(
        "--max-relative-target",
        type=float,
        default=None,
        help=(
            "optional LeRobot per-command relative-target clamp in calibrated "
            "units; omitted by default to match official teleoperation"
        ),
    )
    parser.add_argument(
        "--urdf",
        type=Path,
        default=Path("SO-ARM100/Simulation/SO101/so101_new_calib.urdf"),
    )
    parser.add_argument(
        "--camera-boundary",
        type=Path,
        default=Path("calibration/wrist_camera/waveshare_follower_base_contact.json"),
    )
    parser.add_argument("--camera-extrinsic", type=Path)
    parser.add_argument("--camera-motion-envelope", type=Path)
    parser.add_argument("--telemetry-profile", type=Path)
    parser.add_argument("--home-preset", type=Path)
    parser.add_argument("--fold-preset", type=Path)
    parser.add_argument("--dataset-repo-id")
    parser.add_argument("--dataset-root", type=Path)
    parser.add_argument("--dataset-fps", type=int, default=15)
    parser.add_argument("--task", default="interactive SO-101 demonstration")
    parser.add_argument(
        "--scene",
        type=Path,
        default=None,
        help=(
            "optional MuJoCo scene for simulation replay; omitted by default so "
            "physical camera/follower connection is not blocked by MuJoCo startup"
        ),
    )
    parser.add_argument(
        "--robot-control-fps",
        "--control-rate",
        dest="robot_control_fps",
        type=float,
        default=60.0,
        help=(
            "best-effort follower observation/command target (default: 60 Hz; "
            "--control-rate is a compatibility alias)"
        ),
    )
    parser.add_argument(
        "--leader-poll-rate",
        type=float,
        default=260.0,
        help="independent leader serial polling target (default 260 Hz); minimum 240 Hz",
    )
    parser.add_argument("--ui-port", type=int, default=8765)
    parser.add_argument("--preflight-only", action="store_true")
    parser.add_argument("--remote-leader-bind-ip", help="Linux Tailscale IPv4 receiver bind")
    parser.add_argument("--remote-leader-sender-ip", help="allowed Mac Tailscale IPv4")
    parser.add_argument("--remote-leader-port", type=int, default=9876)
    parser.add_argument("--remote-leader-auth-token-file", type=Path)
    parser.add_argument("--remote-leader-freshness-ms", type=float, default=600.0)
    parser.add_argument("--remote-leader-heartbeat-ms", type=float, default=1500.0)
    parser.add_argument("--remote-leader-challenge-ms", type=float, default=500.0)
    parser.add_argument("--ui-bind-tailscale-ip", help="opt-in remote dashboard bind")
    parser.add_argument("--ui-allowed-origin", action="append", default=[])
    parser.add_argument("--ui-auth-token-file", type=Path)
    return parser


def main() -> int:
    args = _parser().parse_args()
    workspace = args.workspace_root.expanduser().resolve()
    if not workspace.is_dir():
        raise ValueError(f"workspace root does not exist: {workspace}")
    args.calibration_dir = _workspace_path(workspace, args.calibration_dir)
    args.leader_calibration_dir = _workspace_path(workspace, args.leader_calibration_dir)
    for name in (
        "urdf", "camera_boundary", "camera_extrinsic", "camera_motion_envelope",
        "telemetry_profile", "home_preset", "fold_preset", "dataset_root", "scene",
        "remote_leader_auth_token_file", "ui_auth_token_file",
    ):
        setattr(args, name, _workspace_path(workspace, getattr(args, name)))
    remote_fields = (
        args.remote_leader_bind_ip,
        args.remote_leader_sender_ip,
        args.remote_leader_auth_token_file,
    )
    if any(remote_fields) and not all(remote_fields):
        raise ValueError(
            "remote leader requires --remote-leader-bind-ip, "
            "--remote-leader-sender-ip, and --remote-leader-auth-token-file"
        )
    if args.leader_port and all(remote_fields):
        raise ValueError("local --leader-port and remote leader input are mutually exclusive")
    remote_timings = (
        args.remote_leader_freshness_ms,
        args.remote_leader_heartbeat_ms,
        args.remote_leader_challenge_ms,
    )
    if not all(math.isfinite(float(value)) for value in remote_timings):
        raise ValueError("remote leader timing thresholds must be finite")
    if not 0 < args.remote_leader_freshness_ms <= 2000:
        raise ValueError("remote leader freshness must be in (0, 2000] ms")
    if not args.remote_leader_freshness_ms <= args.remote_leader_heartbeat_ms <= 5000:
        raise ValueError("remote leader heartbeat must be between freshness and 5000 ms")
    if not 250 <= args.remote_leader_challenge_ms <= args.remote_leader_freshness_ms:
        raise ValueError(
            "remote leader challenge must be at least 250 ms and no larger "
            "than remote freshness"
        )
    if not 1 <= args.remote_leader_port <= 65535 or not 1 <= args.ui_port <= 65535:
        raise ValueError("remote leader and UI ports must be in [1, 65535]")
    ui_remote = args.ui_bind_tailscale_ip is not None
    if ui_remote:
        _validate_local_tailscale_bind(args.ui_bind_tailscale_ip)
        if not args.ui_allowed_origin or args.ui_auth_token_file is None:
            raise ValueError(
                "remote UI mode requires --ui-allowed-origin and --ui-auth-token-file"
            )
        expected_netloc = f"{args.ui_bind_tailscale_ip}:{args.ui_port}"
        for origin in args.ui_allowed_origin:
            if urlparse(origin).netloc != expected_netloc:
                raise ValueError(
                    "each remote UI allowed origin must exactly address the "
                    f"configured bind and port: http://{expected_netloc}"
                )
    elif args.ui_allowed_origin or args.ui_auth_token_file is not None:
        raise ValueError("UI origin/auth options require --ui-bind-tailscale-ip")
    if args.remote_leader_bind_ip:
        _validate_local_tailscale_bind(args.remote_leader_bind_ip)

    preflight_errors = _deployment_preflight(args, workspace)
    if args.preflight_only:
        if preflight_errors:
            print("SO-101 deployment preflight: FAIL")
            for error in preflight_errors:
                print(f"- {error}")
            return 2
        print("SO-101 deployment preflight: PASS (no device was opened)")
        return 0
    if preflight_errors:
        raise RuntimeError("deployment preflight failed:\n- " + "\n- ".join(preflight_errors))

    print("Enumerating OpenCV source slots without opening cameras...", flush=True)
    devices = _discover_opencv_cameras(camera_count=args.camera_count)
    if len(devices) < 2:
        raise RuntimeError(
            "at least two metadata-enumerated OpenCV video sources are required"
        )
    catalog = _camera_catalog(devices)
    print(
        f"Listed {len(catalog)} neutral OpenCV source slots; no camera was opened.",
        flush=True,
    )
    catalog_by_key = {str(item["key"]): dict(item) for item in catalog}
    if sys.platform.startswith("linux"):
        for role, selector in {
            "global": args.global_camera,
            "wrist": args.wrist_camera,
        }.items():
            if selector is None:
                continue
            key = f"v4l2:{selector}" if selector.startswith("/dev/v4l/by-id/") else selector
            if key not in catalog_by_key:
                raise ValueError(
                    f"{role} camera selector is not a discovered stable index0 V4L2 identity: {selector}"
                )
        if args.global_camera and args.wrist_camera and args.global_camera == args.wrist_camera:
            raise ValueError("global and wrist cameras must use different stable identities")
    default_selection = _default_camera_selection(
        catalog,
        global_selector=args.global_camera,
        wrist_selector=args.wrist_camera,
        expected_global_serial=args.expected_global_camera_serial,
        expected_wrist_serial=args.expected_wrist_camera_serial,
    )

    runtime: PhysicalRuntimeBootstrap | None = None

    def report_connection_progress(message: str) -> None:
        print(f"[physical setup] {message}", flush=True)
        if runtime is not None:
            runtime.report_connection_progress(message)

    def build_runtime(selection, resolutions):
        camera_devices = {
            role: _selected_device_config(
                catalog_by_key[key],
                role=role,
                verified_fps=args.camera_fps,
                resolution_key=resolutions[role],
            )
            for role, key in selection.items()
        }
        factory = make_official_follower_factory(
            port=args.serial_port,
            robot_id=args.robot_id,
            calibration_dir=args.calibration_dir.resolve(),
            camera_devices=camera_devices,
            motor_io_retries=args.motor_io_retries,
            max_relative_target=args.max_relative_target,
        )
        leader_factory = (
            None
            if not args.leader_port
            else make_official_leader_factory(
                port=args.leader_port,
                robot_id=args.leader_id,
                calibration_dir=args.leader_calibration_dir.resolve(),
            )
        )
        leader_source = None
        if args.remote_leader_bind_ip:
            leader_source = RemoteLeaderPoseSource(
                bind_ip=args.remote_leader_bind_ip,
                port=args.remote_leader_port,
                allowed_sender_ip=args.remote_leader_sender_ip,
                auth_token=load_auth_token(args.remote_leader_auth_token_file),
                expected_robot_id=args.leader_id,
                freshness_timeout_s=args.remote_leader_freshness_ms / 1000.0,
                heartbeat_timeout_s=args.remote_leader_heartbeat_ms / 1000.0,
                challenge_ttl_s=args.remote_leader_challenge_ms / 1000.0,
            )
        return PhysicalRuntime(
            urdf_path=args.urdf.resolve(),
            robot_factory=factory,
            leader_factory=leader_factory,
            leader_source=leader_source,
            connection_confirmed=True,
            camera_boundary_path=(
                args.camera_boundary.resolve() if args.camera_boundary else None
            ),
            camera_extrinsic_path=(
                args.camera_extrinsic.resolve() if args.camera_extrinsic else None
            ),
            telemetry_profile_path=(
                args.telemetry_profile.resolve() if args.telemetry_profile else None
            ),
            camera_motion_envelope_path=(
                args.camera_motion_envelope.resolve()
                if args.camera_motion_envelope
                else None
            ),
            home_preset_path=(
                args.home_preset.resolve() if args.home_preset else None
            ),
            fold_preset_path=(
                args.fold_preset.resolve() if args.fold_preset else None
            ),
            dataset_repo_id=args.dataset_repo_id,
            dataset_root=(args.dataset_root.resolve() if args.dataset_root else None),
            dataset_fps=args.dataset_fps,
            task=args.task,
            expected_robot_id=args.robot_id,
            required_camera_roles=("global", "wrist"),
            camera_catalog=catalog,
            camera_selection=selection,
            camera_resolution_options=CAMERA_RESOLUTION_OPTIONS,
            camera_resolution_selection=resolutions,
            motor_calibration_path=(
                args.calibration_dir / f"{args.robot_id}.json"
            ).resolve(),
            simulation_scene_path=(args.scene.resolve() if args.scene else None),
            control_rate_hz=args.robot_control_fps,
            camera_target_fps=args.camera_fps,
            leader_poll_rate_hz=args.leader_poll_rate,
            connection_progress=report_connection_progress,
            leader_pickup_tolerance_deg=args.leader_pickup_tolerance_deg,
            leader_gripper_pickup_tolerance_units=(
                args.leader_gripper_pickup_tolerance_units
            ),
        )

    runtime = PhysicalRuntimeBootstrap(
        camera_catalog=catalog,
        camera_resolution_options=CAMERA_RESOLUTION_OPTIONS,
        runtime_factory=build_runtime,
        default_selection=default_selection,
        default_resolution_selection={
            "global": args.global_resolution,
            "wrist": args.wrist_resolution,
        },
    )
    ui_bind = args.ui_bind_tailscale_ip or "127.0.0.1"
    ui_auth_token = (
        None if args.ui_auth_token_file is None else load_auth_token(args.ui_auth_token_file)
    )
    app = create_app(
        runtime,
        port=args.ui_port,
        allowed_origins=(tuple(args.ui_allowed_origin) if ui_remote else None),
        auth_token=ui_auth_token,
    )
    url = f"http://{ui_bind}:{args.ui_port}/"
    print(f"SO-101 physical UI: {url}")
    print("Select cameras in the browser before connecting the follower.")
    print("Torque remains OFF after connection; one explicit Arm button click is required for motion.")
    import uvicorn

    uvicorn.run(
        app,
        host=ui_bind,
        port=args.ui_port,
        log_level="info",
        access_log=False,
        ws_max_size=MAX_WEBSOCKET_MESSAGE_BYTES,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
