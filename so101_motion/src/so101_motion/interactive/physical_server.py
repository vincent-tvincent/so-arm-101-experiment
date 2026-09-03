"""Command-line entry point for confirmed physical interactive control."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Mapping

from .physical_bootstrap import PhysicalRuntimeBootstrap
from .physical_runtime import (
    CameraDeviceConfig,
    PhysicalRuntime,
    default_camera_fourcc,
    make_official_follower_factory,
)
from .leader_control import make_official_leader_factory
from .server import create_app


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
        index = int(device["id"])
        catalog.append(
            {
                "key": f"opencv-{index}",
                "index": index,
                "name": f"OpenCV source {index}",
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
) -> dict[str, str]:
    keys = [str(item["key"]) for item in catalog]

    def resolve(selector: str | None) -> str | None:
        if selector is None:
            return None
        candidate = f"opencv-{selector}" if selector.isdecimal() else selector
        return candidate if candidate in keys else None

    global_key = resolve(global_selector) or keys[0]
    wrist_key = resolve(wrist_selector)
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
    index = int(item["index"])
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
    from stream_camera import list_avfoundation_video_devices

    if camera_count is not None:
        if isinstance(camera_count, bool) or camera_count < 2:
            raise ValueError("camera_count must be at least two")
        return [
            {"id": index, "backend_api": "AVFOUNDATION"}
            for index in range(camera_count)
        ]
    return _metadata_only_camera_slots(list_avfoundation_video_devices())


def _parser() -> argparse.ArgumentParser:
    workspace = Path.cwd()
    parser = argparse.ArgumentParser(
        description="Run confirmed physical SO-101 keyboard teleoperation"
    )
    parser.add_argument("--serial-port", required=True)
    parser.add_argument("--robot-id", default="waveshare_follower")
    parser.add_argument(
        "--calibration-dir",
        type=Path,
        default=workspace / "calibration/so_follower",
    )
    parser.add_argument(
        "--leader-port",
        help="optional SO-101 leader serial port; enables P source switching",
    )
    parser.add_argument("--leader-id", default="waveshare_leader")
    parser.add_argument(
        "--leader-calibration-dir",
        type=Path,
        default=workspace / "calibration/so_leader",
    )
    parser.add_argument("--leader-pickup-tolerance-deg", type=float, default=15.0)
    parser.add_argument(
        "--leader-gripper-pickup-tolerance-units", type=float, default=20.0
    )
    parser.add_argument(
        "--global-camera",
        help="optional initial UI selection by exact OpenCV index",
    )
    parser.add_argument(
        "--wrist-camera",
        help="optional initial UI selection by exact OpenCV index",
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
            "normally inferred from AVFoundation metadata"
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
        default=workspace / "SO-ARM100/Simulation/SO101/so101_new_calib.urdf",
    )
    parser.add_argument(
        "--camera-boundary",
        type=Path,
        default=workspace / "calibration/wrist_camera/waveshare_follower_base_contact.json",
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
    return parser


def main() -> int:
    args = _parser().parse_args()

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
    default_selection = _default_camera_selection(
        catalog,
        global_selector=args.global_camera,
        wrist_selector=args.wrist_camera,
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
        return PhysicalRuntime(
            urdf_path=args.urdf.resolve(),
            robot_factory=factory,
            leader_factory=leader_factory,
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
    app = create_app(runtime, port=args.ui_port)
    url = f"http://127.0.0.1:{args.ui_port}/"
    print(f"SO-101 physical UI: {url}")
    print("Select cameras in the browser before connecting the follower.")
    print("Torque remains OFF after connection; one explicit Arm button click is required for motion.")
    import uvicorn

    uvicorn.run(
        app,
        host="127.0.0.1",
        port=args.ui_port,
        log_level="info",
        access_log=False,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
