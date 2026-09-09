"""Persistent camera capture and bounded, role-local recovery (no motor I/O)."""

from __future__ import annotations

import logging
import time


LOGGER = logging.getLogger(__name__)
FIRST_FRAME_TIMEOUT_S = 2.0
READ_FAILURE_LIMIT = 10
INITIAL_RETRY_S = 0.5
MAX_RETRY_S = 8.0
STABLE_FRAME_COUNT = 30


def wait_for_camera_frame(camera, timeout_s: float = FIRST_FRAME_TIMEOUT_S):
    """Wait for startup/recovery, without cycling an otherwise open capture.

    Configuration errors and stopped workers fail immediately. Only an empty
    or stale startup cache, or a self-recovering camera between opens, is retried.
    Native driver calls can still block; this bounds the frame polling only.
    """
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            return camera.read_latest()
        except Exception as exc:
            transient = (
                isinstance(exc, TimeoutError)
                or "has not captured any frames yet" in str(exc).lower()
                or (
                    type(exc).__name__ == "DeviceNotConnectedError"
                    and getattr(camera, "manages_own_recovery", False)
                )
            )
            if not transient:
                raise
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(
                    f"{camera} produced no valid frame within {timeout_s:.1f}s"
                ) from exc
            time.sleep(min(0.02, remaining))


def recovering_camera_type(base_type):
    """Extend the official camera lifecycle; one worker owns capture recovery."""
    import cv2
    from lerobot.utils.errors import DeviceNotConnectedError

    class RecoveringOpenCVCamera(base_type):
        manages_own_recovery = True

        def connect(self, warmup: bool = True) -> None:
            if self.thread is not None and self.thread.is_alive():
                raise RuntimeError(f"{self} capture worker is already running")
            # Startup may be degraded; the executor explicitly waits for a
            # first frame when committing a transactional role replacement.
            try:
                super().connect(warmup=False)
            except BaseException:
                self.disconnect()
                raise

        def _clear_frames(self) -> None:
            with self.frame_lock:
                self.latest_frame = None
                self.latest_timestamp = None
                self.new_frame_event.clear()

        def _release_capture(self) -> None:
            capture = self.videocapture
            self._clear_frames()
            if capture is not None:
                capture.release()
            self.videocapture = None

        def read_latest(self, max_age_ms: int = 500):
            if self.stop_event is not None and self.stop_event.is_set():
                raise RuntimeError(f"{self} capture worker is stopping")
            return super().read_latest(max_age_ms=max_age_ms)

        def _stop_read_thread(self) -> None:
            if self.stop_event is not None:
                self.stop_event.set()
            if self.thread is not None and self.thread.is_alive():
                self.thread.join(timeout=2.0)
                if self.thread.is_alive():
                    # Keep the reference and stop flag. Never let replacement
                    # open a second owner while a driver read is still blocked.
                    raise TimeoutError(f"{self} capture worker has not stopped")
            super()._stop_read_thread()

        def disconnect(self) -> None:
            # Also handles a failed initial open and a camera between retries.
            self._stop_read_thread()
            self._release_capture()

        def _read_loop(self) -> None:
            stop = self.stop_event
            if stop is None:
                raise RuntimeError(f"{self}: stop_event is not initialized")
            failures = 0
            healthy_frames = 0
            retry_delay = INITIAL_RETRY_S
            try:
                while not stop.is_set():
                    try:
                        raw = self._read_from_hardware()
                        frame = self._postprocess_image(raw)
                        if stop.is_set():
                            break
                        captured_at = time.perf_counter()
                        with self.frame_lock:
                            self.latest_frame = frame
                            self.latest_timestamp = captured_at
                        self.new_frame_event.set()
                        failures = 0
                        healthy_frames += 1
                        # One intermittent frame must not reset a flapping
                        # device to rapid half-second reopen attempts.
                        if healthy_frames >= STABLE_FRAME_COUNT:
                            retry_delay = INITIAL_RETRY_S
                        continue
                    except Exception as exc:
                        healthy_frames = 0
                        failures += 1
                        if isinstance(exc, DeviceNotConnectedError):
                            failures = READ_FAILURE_LIMIT
                        if failures == 1 or failures == READ_FAILURE_LIMIT:
                            LOGGER.warning("%s capture failure: %s", self, exc)
                        if stop.is_set():
                            break
                        if failures < READ_FAILURE_LIMIT:
                            stop.wait(0.02)
                            continue

                    self._release_capture()
                    while not stop.wait(retry_delay):
                        retry_delay = min(MAX_RETRY_S, retry_delay * 2)
                        replacement = None
                        try:
                            replacement = cv2.VideoCapture(self.index_or_path, self.backend)
                            if stop.is_set():
                                if replacement is not None:
                                    replacement.release()
                                break
                            if not replacement.isOpened():
                                raise ConnectionError("camera reopen did not open")
                            self.videocapture = replacement
                            self._configure_capture_settings()
                            if stop.is_set():
                                self._release_capture()
                                break
                            failures = 0
                            LOGGER.info("Reopened %s; waiting for stable frames", self)
                            break
                        except Exception as exc:
                            if self.videocapture is replacement:
                                self._release_capture()
                            elif replacement is not None:
                                replacement.release()
                            LOGGER.warning("Could not reopen %s: %s", self, exc)
            finally:
                self._release_capture()

    return RecoveringOpenCVCamera
