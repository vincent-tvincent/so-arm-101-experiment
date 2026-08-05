#!/usr/bin/env python3
"""Serve one or more USB cameras as local MJPEG streams."""

from __future__ import annotations

import argparse
import html
import re
import signal
import shutil
import subprocess
import threading
import time
from collections import deque
from http import server
from typing import Protocol

import cv2


GLOBAL_CAMERA_NAME = "Arducam-5648-5MP-S-HDR"
WRIST_CAMERA_NAME = "USB Camera"
DEFAULT_RESOLUTION = (1280, 720)
GLOBAL_CAMERA_RESOLUTION = (1280, 720)
WRIST_CAMERA_RESOLUTION = (640, 480)
CAMERA_NAME_ALIASES = {
    WRIST_CAMERA_NAME: {WRIST_CAMERA_NAME, "USB相机"},
}
AVFOUNDATION_DEVICE_PATTERN = re.compile(r"\]\s+\[(\d+)\]\s+(.+?)\s*$")
RESOLUTION_PATTERN = re.compile(r"^(\d+)[xX](\d+)$")


class CameraStream(Protocol):
    label: str
    source_description: str

    def get_frame(
        self,
        after_sequence: int = -1,
        timeout: float = 2,
    ) -> tuple[int, bytes]: ...

    def close(self) -> None: ...


class Camera:
    def __init__(
        self,
        index: int,
        label: str,
        width: int,
        height: int,
        fps: int,
        quality: int,
    ) -> None:
        backend = cv2.CAP_AVFOUNDATION if hasattr(cv2, "CAP_AVFOUNDATION") else cv2.CAP_ANY
        self.capture = cv2.VideoCapture(index, backend)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.capture.set(cv2.CAP_PROP_FPS, fps)
        if not self.capture.isOpened():
            self.capture.release()
            raise RuntimeError(
                f"Cannot open {label!r} at temporary OpenCV index {index}. "
                "Allow Terminal camera access in macOS settings and make sure no "
                "other process is using this camera."
            )

        self.index = index
        self.label = label
        self.source_description = (
            f"temporary OpenCV index {index} at {width}x{height}"
        )
        self.frame: bytes | None = None
        self.sequence = 0
        self.error: str | None = None
        self.quality = quality
        self.condition = threading.Condition()
        self.running = True
        self.thread = threading.Thread(target=self._capture_loop, daemon=True)
        self.thread.start()

    def _capture_loop(self) -> None:
        while self.running:
            ok, image = self.capture.read()
            if not ok:
                time.sleep(0.05)
                continue
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok:
                with self.condition:
                    self.frame = encoded.tobytes()
                    self.sequence += 1
                    self.condition.notify_all()

    def get_frame(
        self,
        after_sequence: int = -1,
        timeout: float = 2,
    ) -> tuple[int, bytes]:
        with self.condition:
            self.condition.wait_for(
                lambda: self.error is not None
                or (self.frame is not None and self.sequence > after_sequence),
                timeout=timeout,
            )
            if self.error is not None:
                raise RuntimeError(self.error)
            if self.frame is None:
                raise RuntimeError(f"{self.label} opened but did not return a frame")
            return self.sequence, self.frame

    def close(self) -> None:
        self.running = False
        self.thread.join(timeout=1)
        self.capture.release()


def extract_jpeg_frames(buffer: bytearray) -> list[bytes]:
    frames: list[bytes] = []
    while True:
        start = buffer.find(b"\xff\xd8")
        if start < 0:
            if len(buffer) > 1:
                del buffer[:-1]
            break
        if start > 0:
            del buffer[:start]
        end = buffer.find(b"\xff\xd9", 2)
        if end < 0:
            break
        frames.append(bytes(buffer[: end + 2]))
        del buffer[: end + 2]
    return frames


class FFmpegCamera:
    def __init__(
        self,
        device_name: str,
        label: str,
        width: int,
        height: int,
        fps: int,
        quality: int,
        ffmpeg: str,
    ) -> None:
        executable = shutil.which(ffmpeg)
        if executable is None:
            raise RuntimeError(f"Cannot find FFmpeg executable {ffmpeg!r}")

        qscale = round(31 - (quality - 20) * 29 / 75)
        qscale = max(2, min(31, qscale))
        command = [
            executable,
            "-hide_banner",
            "-loglevel",
            "error",
            "-nostdin",
            "-f",
            "avfoundation",
            "-drop_late_frames",
            "true",
            "-framerate",
            str(fps),
            "-video_size",
            f"{width}x{height}",
            "-i",
            f"{device_name}:none",
            "-an",
            "-c:v",
            "mjpeg",
            "-q:v",
            str(qscale),
            "-f",
            "image2pipe",
            "pipe:1",
        ]
        self.process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            bufsize=0,
        )
        self.device_name = device_name
        self.label = label
        self.source_description = (
            f"AVFoundation device {device_name!r} at {width}x{height}"
        )
        self.frame: bytes | None = None
        self.sequence = 0
        self.error: str | None = None
        self.condition = threading.Condition()
        self.running = True
        self.stderr_lines: deque[str] = deque(maxlen=20)
        self.stderr_thread = threading.Thread(
            target=self._stderr_loop,
            daemon=True,
        )
        self.thread = threading.Thread(target=self._capture_loop, daemon=True)
        self.stderr_thread.start()
        self.thread.start()

    def _stderr_loop(self) -> None:
        if self.process.stderr is None:
            return
        for line in iter(self.process.stderr.readline, b""):
            text = line.decode(errors="replace").strip()
            if text:
                self.stderr_lines.append(text)

    def _capture_loop(self) -> None:
        if self.process.stdout is None:
            self._set_error(f"{self.label}: FFmpeg stdout is unavailable")
            return

        buffer = bytearray()
        while self.running:
            chunk = self.process.stdout.read(65536)
            if not chunk:
                if self.running:
                    self.stderr_thread.join(timeout=0.2)
                    details = " | ".join(self.stderr_lines)
                    message = f"{self.label}: FFmpeg stopped before returning frames"
                    if details:
                        message = f"{message}: {details}"
                    self._set_error(message)
                return
            buffer.extend(chunk)
            if len(buffer) > 32 * 1024 * 1024:
                self._set_error(f"{self.label}: invalid or oversized MJPEG frame")
                return
            for frame in extract_jpeg_frames(buffer):
                with self.condition:
                    self.frame = frame
                    self.sequence += 1
                    self.condition.notify_all()

    def _set_error(self, message: str) -> None:
        with self.condition:
            self.error = message
            self.condition.notify_all()

    def get_frame(
        self,
        after_sequence: int = -1,
        timeout: float = 2,
    ) -> tuple[int, bytes]:
        with self.condition:
            self.condition.wait_for(
                lambda: self.error is not None
                or (self.frame is not None and self.sequence > after_sequence),
                timeout=timeout,
            )
            if self.error is not None:
                raise RuntimeError(self.error)
            if self.frame is None:
                raise RuntimeError(
                    f"{self.label} did not return a frame within {timeout:g} seconds"
                )
            return self.sequence, self.frame

    def close(self) -> None:
        self.running = False
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=2)
        self.thread.join(timeout=1)
        self.stderr_thread.join(timeout=1)
        if self.process.stdout is not None:
            self.process.stdout.close()
        if self.process.stderr is not None:
            self.process.stderr.close()


def make_page(cameras: list[CameraStream]) -> bytes:
    cards = "".join(
        f"""<section>
<h2>{html.escape(camera.label)}</h2>
<img src="/stream/{slot}.mjpg" alt="{html.escape(camera.label)} live camera">
<p>{html.escape(camera.source_description)} · <a href="/snapshot/{slot}.jpg">snapshot</a></p>
</section>"""
        for slot, camera in enumerate(cameras)
    )
    return f"""<!doctype html>
<html><head><meta charset="utf-8"><title>SO-ARM Cameras</title>
<style>
body{{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}}
h1{{font-size:1.2rem;margin:.8rem}}
main{{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(560px,96vw),1fr));gap:12px;padding:0 12px 12px}}
section{{min-width:0;background:#191919;border:1px solid #444;border-radius:8px;padding:8px}}
h2{{font-size:1rem;margin:.25rem 0 .5rem}}
img{{display:block;width:100%;height:auto;max-height:82vh;object-fit:contain;background:#000}}
p{{font-size:.85rem;margin:.5rem 0 0;color:#bbb}}
a{{color:#8ac7ff}}
</style></head>
<body><h1>SO-ARM Cameras</h1><main>{cards}</main></body></html>""".encode()


def make_handler(cameras: list[CameraStream]) -> type[server.BaseHTTPRequestHandler]:
    streams = {f"/stream/{slot}.mjpg": camera for slot, camera in enumerate(cameras)}
    snapshots = {f"/snapshot/{slot}.jpg": camera for slot, camera in enumerate(cameras)}
    # Keep the original single-camera URLs as aliases for the first camera.
    streams["/stream.mjpg"] = cameras[0]
    snapshots["/snapshot.jpg"] = cameras[0]
    page = make_page(cameras)

    class CameraHandler(server.BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            path = self.path.partition("?")[0]
            if path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.end_headers()
                self.wfile.write(page)
            elif path in snapshots:
                camera = snapshots[path]
                try:
                    _, frame = camera.get_frame()
                except RuntimeError as exc:
                    self.send_error(503, str(exc))
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(frame)))
                self.end_headers()
                self.wfile.write(frame)
            elif path in streams:
                camera = streams[path]
                self.send_response(200)
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
                self.send_header("Pragma", "no-cache")
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                sequence = -1
                try:
                    while True:
                        sequence, frame = camera.get_frame(sequence)
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
                except RuntimeError as exc:
                    print(f"Stream stopped for {camera.label}: {exc}", flush=True)
            else:
                self.send_error(404)

        def log_message(self, format: str, *args: object) -> None:
            return

    return CameraHandler


def list_avfoundation_video_devices(ffmpeg: str = "ffmpeg") -> list[tuple[int, str]]:
    executable = shutil.which(ffmpeg)
    if executable is None:
        raise RuntimeError(
            f"Cannot find {ffmpeg!r}. Install FFmpeg or use the legacy "
            "'--camera INDEX ...' fallback after identifying the devices manually."
        )

    try:
        result = subprocess.run(
            [
                executable,
                "-hide_banner",
                "-f",
                "avfoundation",
                "-list_devices",
                "true",
                "-i",
                "",
            ],
            capture_output=True,
            text=True,
            timeout=10,
            check=False,
        )
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(
            "Timed out while asking AVFoundation for camera names. Check Terminal "
            "camera permission in System Settings > Privacy & Security > Camera."
        ) from exc

    devices: list[tuple[int, str]] = []
    reading_video_devices = False
    for line in f"{result.stderr}\n{result.stdout}".splitlines():
        if "AVFoundation video devices:" in line:
            reading_video_devices = True
            continue
        if "AVFoundation audio devices:" in line:
            reading_video_devices = False
            continue
        if not reading_video_devices:
            continue
        match = AVFOUNDATION_DEVICE_PATTERN.search(line)
        if match:
            devices.append((int(match.group(1)), match.group(2)))

    if not devices:
        raise RuntimeError(
            "AVFoundation did not report any named video devices. Allow Terminal "
            "camera access in System Settings > Privacy & Security > Camera."
        )
    return devices


def camera_name_aliases(name: str) -> set[str]:
    for canonical_name, aliases in CAMERA_NAME_ALIASES.items():
        accepted_names = aliases | {canonical_name}
        if name.casefold() in {
            accepted_name.casefold() for accepted_name in accepted_names
        }:
            return accepted_names
    return {name}


def camera_name_matches(actual_name: str, expected_name: str) -> bool:
    return actual_name.casefold() in {
        alias.casefold() for alias in camera_name_aliases(expected_name)
    }


def resolve_camera_names(
    requested_names: list[str],
    devices: list[tuple[int, str]],
) -> list[int]:
    resolved: list[int] = []
    available = ", ".join(f"{name!r}" for _, name in devices)
    for requested_name in requested_names:
        accepted_names = camera_name_aliases(requested_name)
        accepted_names_casefolded = {name.casefold() for name in accepted_names}
        exact_matches = [
            index
            for index, name in devices
            if name.casefold() in accepted_names_casefolded
        ]
        if len(exact_matches) != 1:
            if not exact_matches:
                raise RuntimeError(
                    f"Named camera {requested_name!r} was not found. "
                    f"AVFoundation reported: {available}"
                )
            raise RuntimeError(
                f"Camera name {requested_name!r} is ambiguous because "
                "AVFoundation reported it more than once."
            )
        resolved.append(exact_matches[0])

    if len(set(resolved)) != len(resolved):
        raise RuntimeError("Each requested camera name must resolve to a different device.")
    return resolved


def resolve_camera_selectors(
    selectors: list[str],
    devices: list[tuple[int, str]],
) -> tuple[list[int | str], list[str]]:
    named_selectors = [
        selector for selector in selectors if not selector.isdecimal()
    ]
    named_indices = iter(resolve_camera_names(named_selectors, devices))
    device_names = {index: name for index, name in devices}

    sources: list[int | str] = []
    labels: list[str] = []
    for selector in selectors:
        if selector.isdecimal():
            index = int(selector)
            sources.append(index)
            labels.append(f"Camera at temporary index {index}")
            continue

        index = next(named_indices)
        actual_name = device_names[index]
        sources.append(actual_name)
        if camera_name_matches(actual_name, GLOBAL_CAMERA_NAME):
            labels.append(f"Global camera — {actual_name}")
        elif camera_name_matches(actual_name, WRIST_CAMERA_NAME):
            labels.append(f"Wrist camera — {actual_name}")
        else:
            labels.append(f"Camera — {actual_name}")

    if len(set(sources)) != len(sources):
        raise RuntimeError("Each camera selector must resolve to a different device.")
    return sources, labels


def parse_resolution(value: str) -> tuple[int, int]:
    match = RESOLUTION_PATTERN.fullmatch(value)
    if match is None:
        raise argparse.ArgumentTypeError(
            f"invalid resolution {value!r}; use WIDTHxHEIGHT, for example 640x480"
        )
    width, height = (int(component) for component in match.groups())
    if width <= 0 or height <= 0:
        raise argparse.ArgumentTypeError("resolution dimensions must be positive")
    return width, height


def default_resolution_for_source(source: int | str) -> tuple[int, int]:
    if isinstance(source, str):
        if camera_name_matches(source, GLOBAL_CAMERA_NAME):
            return GLOBAL_CAMERA_RESOLUTION
        if camera_name_matches(source, WRIST_CAMERA_NAME):
            return WRIST_CAMERA_RESOLUTION
    return DEFAULT_RESOLUTION


def resolve_camera_resolutions(
    sources: list[int | str],
    requested_resolutions: list[tuple[int, int]] | None,
    width: int | None,
    height: int | None,
) -> list[tuple[int, int]]:
    if (width is None) != (height is None):
        raise ValueError("--width and --height must be supplied together")
    if requested_resolutions is not None and width is not None:
        raise ValueError("--resolution cannot be combined with --width/--height")

    if requested_resolutions is not None:
        if len(requested_resolutions) == 1:
            return requested_resolutions * len(sources)
        if len(requested_resolutions) != len(sources):
            raise ValueError(
                "provide one --resolution for all cameras or one per selected camera"
            )
        return requested_resolutions

    if width is not None and height is not None:
        if width <= 0 or height <= 0:
            raise ValueError("--width and --height must be positive")
        return [(width, height)] * len(sources)

    return [default_resolution_for_source(source) for source in sources]


def open_cameras(
    sources: list[int | str],
    labels: list[str],
    resolutions: list[tuple[int, int]],
    fps: int,
    quality: int,
    ffmpeg: str,
) -> list[CameraStream]:
    cameras: list[CameraStream] = []
    pending_camera: CameraStream | None = None
    try:
        for source, label, resolution in zip(
            sources,
            labels,
            resolutions,
            strict=True,
        ):
            width, height = resolution
            print(f"Opening {label} at {width}x{height}...", flush=True)
            if isinstance(source, int):
                pending_camera = Camera(
                    source,
                    label,
                    width,
                    height,
                    fps,
                    quality,
                )
            else:
                pending_camera = FFmpegCamera(
                    source,
                    label,
                    width,
                    height,
                    fps,
                    quality,
                    ffmpeg,
                )
            pending_camera.get_frame(timeout=8)
            print(f"First frame received from {label}.", flush=True)
            cameras.append(pending_camera)
            pending_camera = None
    except BaseException:
        if pending_camera is not None:
            pending_camera.close()
        for camera in cameras:
            camera.close()
        raise
    return cameras


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--camera",
        dest="camera_selectors",
        nargs="+",
        default=[GLOBAL_CAMERA_NAME, WRIST_CAMERA_NAME],
        metavar="DEVICE",
        help=(
            "Camera device name or temporary OpenCV index; accepts both forms "
            f"(default: {GLOBAL_CAMERA_NAME!r} {WRIST_CAMERA_NAME!r})"
        ),
    )
    parser.add_argument(
        "--ffmpeg",
        default="ffmpeg",
        help="FFmpeg executable used to enumerate and capture named devices",
    )
    parser.add_argument(
        "--label",
        dest="labels",
        action="append",
        metavar="TEXT",
        help="Camera label; repeat once per selected camera",
    )
    parser.add_argument(
        "--resolution",
        nargs="+",
        type=parse_resolution,
        metavar="WIDTHxHEIGHT",
        help=(
            "Capture resolution: provide one value for all cameras or one per "
            "selected camera"
        ),
    )
    parser.add_argument(
        "--width",
        type=int,
        help="Legacy shared capture width; use together with --height",
    )
    parser.add_argument(
        "--height",
        type=int,
        help="Legacy shared capture height; use together with --width",
    )
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--quality", type=int, default=70, choices=range(20, 96))
    parser.add_argument("--port", type=int, default=8000, help="Local HTTP port")
    args = parser.parse_args()

    named_selectors = [
        selector
        for selector in args.camera_selectors
        if not selector.isdecimal()
    ]
    try:
        devices = (
            list_avfoundation_video_devices(args.ffmpeg)
            if named_selectors
            else []
        )
        camera_sources, default_labels = resolve_camera_selectors(
            args.camera_selectors,
            devices,
        )
    except RuntimeError as exc:
        parser.exit(1, f"error: {exc}\n")

    if len(set(camera_sources)) != len(camera_sources):
        parser.error("camera selectors must resolve to unique devices")
    if args.labels is not None and len(args.labels) != len(camera_sources):
        parser.error("repeat --label exactly once for each selected camera")

    if args.labels is not None:
        labels = args.labels
    else:
        labels = default_labels

    try:
        resolutions = resolve_camera_resolutions(
            camera_sources,
            args.resolution,
            args.width,
            args.height,
        )
    except ValueError as exc:
        parser.error(str(exc))

    try:
        cameras = open_cameras(
            camera_sources,
            labels,
            resolutions,
            args.fps,
            args.quality,
            args.ffmpeg,
        )
    except RuntimeError as exc:
        parser.exit(1, f"error: {exc}\n")

    httpd: server.ThreadingHTTPServer | None = None
    try:
        active_httpd = server.ThreadingHTTPServer(
            ("127.0.0.1", args.port),
            make_handler(cameras),
        )
        httpd = active_httpd
        signal.signal(
            signal.SIGINT,
            lambda *_: threading.Thread(target=active_httpd.shutdown).start(),
        )
        summary = ", ".join(
            f"{camera.label} ({camera.source_description})" for camera in cameras
        )
        print(f"{summary} streaming at http://127.0.0.1:{args.port}")
        print("Press Ctrl+C to stop.")
        active_httpd.serve_forever()
    except OSError as exc:
        parser.exit(
            1,
            f"error: Cannot listen on http://127.0.0.1:{args.port}: {exc}\n",
        )
    finally:
        if httpd is not None:
            httpd.server_close()
        for camera in cameras:
            camera.close()


if __name__ == "__main__":
    main()
