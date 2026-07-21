#!/usr/bin/env python3
"""Serve a USB camera as a local MJPEG stream."""

from __future__ import annotations

import argparse
import signal
import threading
import time
from http import server

import cv2


class Camera:
    def __init__(self, index: int, width: int, height: int, fps: int, quality: int) -> None:
        backend = cv2.CAP_AVFOUNDATION if hasattr(cv2, "CAP_AVFOUNDATION") else cv2.CAP_ANY
        self.capture = cv2.VideoCapture(index, backend)
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.capture.set(cv2.CAP_PROP_FPS, fps)
        if not self.capture.isOpened():
            raise RuntimeError(
                f"Cannot open camera index {index}. Run 'lerobot-find-cameras opencv' "
                "to find the Arducam index and allow Terminal camera access in macOS settings."
            )

        self.frame: bytes | None = None
        self.sequence = 0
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

    def get_frame(self, after_sequence: int = -1) -> tuple[int, bytes]:
        with self.condition:
            self.condition.wait_for(
                lambda: self.frame is not None and self.sequence > after_sequence,
                timeout=2,
            )
            if self.frame is None:
                raise RuntimeError("Camera opened but did not return a frame")
            return self.sequence, self.frame

    def close(self) -> None:
        self.running = False
        self.thread.join(timeout=1)
        self.capture.release()


def make_handler(camera: Camera) -> type[server.BaseHTTPRequestHandler]:
    class CameraHandler(server.BaseHTTPRequestHandler):
        def do_GET(self) -> None:
            if self.path == "/":
                page = b"""<!doctype html>
<html><head><meta charset="utf-8"><title>SO-ARM Camera</title>
<style>body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}
h1{font-size:1.2rem}img{max-width:96vw;max-height:88vh;border:1px solid #444}</style></head>
<body><h1>SO-ARM Camera</h1><img src="/stream.mjpg" alt="Live camera"></body></html>"""
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.end_headers()
                self.wfile.write(page)
            elif self.path == "/snapshot.jpg":
                _, frame = camera.get_frame()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(frame)))
                self.end_headers()
                self.wfile.write(frame)
            elif self.path == "/stream.mjpg":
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
            else:
                self.send_error(404)

        def log_message(self, format: str, *args: object) -> None:
            return

    return CameraHandler


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", type=int, default=0, help="OpenCV camera index")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--quality", type=int, default=70, choices=range(20, 96))
    parser.add_argument("--port", type=int, default=8000, help="Local HTTP port")
    args = parser.parse_args()

    camera = Camera(args.camera, args.width, args.height, args.fps, args.quality)
    httpd = server.ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(camera))
    signal.signal(signal.SIGINT, lambda *_: threading.Thread(target=httpd.shutdown).start())
    print(f"Camera {args.camera} streaming at http://127.0.0.1:{args.port}")
    print("Press Ctrl+C to stop.")
    try:
        httpd.serve_forever()
    finally:
        httpd.server_close()
        camera.close()


if __name__ == "__main__":
    main()
