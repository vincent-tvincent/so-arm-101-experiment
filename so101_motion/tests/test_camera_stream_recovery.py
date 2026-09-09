from __future__ import annotations

import threading
import time
import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from lerobot.utils.errors import DeviceNotConnectedError

from so101_motion.interactive.camera_recovery import (
    recovering_camera_type, wait_for_camera_frame,
)
from so101_motion.interactive.hardware_io import HardwareIOExecutor
from so101_motion.interactive.physical_runtime import _recovering_opencv_camera_type
from test_interactive_extended import _FakeRobot


class Stop:
    def __init__(self, cancel_after=None):
        self.stopped = False
        self.waits = []
        self.cancel_after = cancel_after

    def is_set(self):
        return self.stopped

    def set(self):
        self.stopped = True

    def wait(self, delay):
        self.waits.append(delay)
        if self.cancel_after is not None and len(self.waits) >= self.cancel_after:
            self.set()
        return self.stopped


class Capture:
    def __init__(self, opened=True, bad_config=False):
        self.opened = opened
        self.bad_config = bad_config
        self.releases = 0

    def isOpened(self):
        return self.opened

    def release(self):
        self.releases += 1
        self.opened = False


class BaseCamera:
    def __init__(self, actions=()):
        self.actions = deque(actions)
        self.videocapture = Capture()
        self.stop_event = Stop()
        self.thread = None
        self.frame_lock = threading.Lock()
        self.latest_frame = None
        self.latest_timestamp = None
        self.published = []
        self.new_frame_event = SimpleNamespace(
            set=lambda: self.published.append(self.latest_frame), clear=lambda: None,
        )
        self.index_or_path = "/dev/fake-stable-camera"
        self.backend = 0
        self.configurations = 0

    def connect(self, warmup=True):
        self.connect_warmup = warmup

    def _stop_read_thread(self):
        self.thread = None
        self.stop_event = None
        self.latest_frame = None
        self.latest_timestamp = None

    def _read_from_hardware(self):
        if not self.actions:
            self.stop_event.set()
            raise DeviceNotConnectedError("end test")
        action = self.actions.popleft()
        if isinstance(action, Exception):
            raise action
        if callable(action):
            return action(self)
        return action

    def _postprocess_image(self, frame):
        return frame

    def _configure_capture_settings(self):
        self.configurations += 1
        if self.videocapture.bad_config:
            raise ValueError("unsupported mode")


class CaptureRecoveryTests(unittest.TestCase):
    def camera(self, actions):
        return recovering_camera_type(BaseCamera)(actions)

    def test_healthy_capture_never_reopens_and_tolerates_one_bad_read(self):
        camera = self.camera([1, RuntimeError("bad frame"), 2, 3])
        initial = camera.videocapture
        with patch("cv2.VideoCapture") as open_capture:
            camera._read_loop()
        open_capture.assert_not_called()
        self.assertEqual(camera.published, [1, 2, 3])
        self.assertEqual(initial.releases, 1)  # Only explicit test stop.

    def test_disconnected_device_reenumerates_in_same_worker(self):
        camera = self.camera([DeviceNotConnectedError("unplugged"), 7])
        original = camera.videocapture
        replacement = Capture()
        with patch("cv2.VideoCapture", return_value=replacement) as open_capture:
            camera._read_loop()
        open_capture.assert_called_once_with(camera.index_or_path, camera.backend)
        self.assertEqual(camera.published, [7])
        self.assertEqual(camera.stop_event.waits, [.5])
        self.assertEqual(original.releases, 1)
        self.assertEqual(replacement.releases, 1)
        self.assertIsNone(camera.latest_frame)
        self.assertIsNone(camera.videocapture)

    def test_missing_device_retries_with_capped_backoff_and_clears_stale_cache(self):
        camera = self.camera([DeviceNotConnectedError("unplugged"), 8])
        camera.latest_frame = "old session"
        camera.latest_timestamp = 1
        captures = [Capture(False) for _ in range(5)] + [Capture()]
        def open_capture(*args):
            self.assertIsNone(camera.latest_frame)
            self.assertIsNone(camera.latest_timestamp)
            return captures[open_capture.calls.pop(0)]
        open_capture.calls = list(range(6))
        with patch("cv2.VideoCapture", side_effect=open_capture):
            camera._read_loop()
        self.assertEqual(camera.stop_event.waits, [.5, 1, 2, 4, 8, 8])
        self.assertEqual(camera.published, [8])
        self.assertTrue(all(c.releases == 1 for c in captures))

    def test_one_good_frame_does_not_reset_backoff(self):
        camera = self.camera([DeviceNotConnectedError("gone"), 1,
                              DeviceNotConnectedError("gone again"), 2])
        with patch("cv2.VideoCapture", side_effect=[Capture(), Capture()]):
            camera._read_loop()
        self.assertEqual(camera.stop_event.waits, [.5, 1])

    def test_stable_run_resets_backoff(self):
        camera = self.camera([DeviceNotConnectedError("gone"), *range(30),
                              DeviceNotConnectedError("gone again"), 31])
        with patch("cv2.VideoCapture", side_effect=[Capture(), Capture()]):
            camera._read_loop()
        self.assertEqual(camera.stop_event.waits, [.5, .5])

    def test_repeated_read_failures_reopen_after_threshold(self):
        camera = self.camera([*[RuntimeError("bad frame") for _ in range(10)], 1])
        with patch("cv2.VideoCapture", return_value=Capture()) as opened:
            camera._read_loop()
        self.assertEqual(opened.call_count, 1)
        self.assertEqual(camera.stop_event.waits, [.02] * 9 + [.5])

    def test_configuration_failure_releases_replacement_before_retry(self):
        camera = self.camera([DeviceNotConnectedError("gone"), 1])
        bad, good = Capture(bad_config=True), Capture()
        with patch("cv2.VideoCapture", side_effect=[bad, good]):
            camera._read_loop()
        self.assertEqual(bad.releases, 1)
        self.assertEqual(good.releases, 1)
        self.assertEqual(camera.stop_event.waits, [.5, 1])

    def test_stop_during_backoff_does_not_open(self):
        camera = self.camera([DeviceNotConnectedError("gone")])
        camera.stop_event = Stop(cancel_after=1)
        with patch("cv2.VideoCapture") as opened:
            camera._read_loop()
        opened.assert_not_called()

    def test_stop_during_open_releases_and_does_not_configure_or_publish(self):
        camera = self.camera([DeviceNotConnectedError("gone"), 1])
        replacement = Capture()
        def open_capture(*args):
            camera.stop_event.set()
            return replacement
        with patch("cv2.VideoCapture", side_effect=open_capture):
            camera._read_loop()
        self.assertEqual(replacement.releases, 1)
        self.assertEqual(camera.configurations, 0)
        self.assertEqual(camera.published, [])

    def test_stop_during_read_does_not_publish_late_frame(self):
        def late_frame(camera):
            camera.stop_event.set()
            return "late"
        camera = self.camera([late_frame])
        camera._read_loop()
        self.assertEqual(camera.published, [])

    def test_blocked_worker_cannot_be_forgotten_or_replaced(self):
        camera = self.camera([])
        worker = Mock()
        worker.is_alive.return_value = True
        camera.thread = worker
        with self.assertRaisesRegex(TimeoutError, "has not stopped"):
            camera.disconnect()
        self.assertIs(camera.thread, worker)
        self.assertTrue(camera.stop_event.is_set())
        self.assertEqual(camera.videocapture.releases, 0)
        with self.assertRaisesRegex(RuntimeError, "is stopping"):
            camera.read_latest()
        with self.assertRaisesRegex(RuntimeError, "already running"):
            camera.connect()

    def test_initial_configuration_failure_releases_handle(self):
        class BadBase(BaseCamera):
            def connect(self, warmup=True):
                raise ValueError("bad initial configuration")
        camera = recovering_camera_type(BadBase)()
        capture = camera.videocapture
        with self.assertRaisesRegex(ValueError, "bad initial"):
            camera.connect()
        self.assertEqual(capture.releases, 1)
        self.assertIsNone(camera.videocapture)

    def test_official_sdk_delayed_first_frame_and_disconnect_lifecycle(self):
        from lerobot.cameras.opencv import OpenCVCameraConfig
        captures = []
        class SlowCapture(Capture):
            def __init__(self, *args):
                super().__init__()
                self.first = True
                captures.append(self)
            def read(self):
                time.sleep(.25 if self.first else .01)
                self.first = False
                return True, np.zeros((4, 4, 3), dtype=np.uint8)
        with patch("cv2.VideoCapture", SlowCapture):
            camera = _recovering_opencv_camera_type()(
                OpenCVCameraConfig(index_or_path=0, width=4, height=4, fps=30)
            )
            with patch.object(camera, "_configure_capture_settings"):
                camera.connect()
                self.addCleanup(camera.disconnect)
                worker = camera.thread
                frame = wait_for_camera_frame(camera)
                self.assertEqual(frame.shape, (4, 4, 3))
                self.assertEqual(len(captures), 1)
                camera.disconnect()
                self.assertFalse(worker.is_alive())
                self.assertIsNone(camera.thread)
                self.assertIsNone(camera.latest_frame)
                self.assertEqual(captures[0].releases, 1)


class DelayedCamera:
    use_rgb = True
    thread = None
    def __init__(self, config, delay_reads=0):
        self.index_or_path = 2
        self.config = config
        self.delay_reads = delay_reads
        self.connects = 0
        self.disconnects = 0
        self.is_connected = True
    def connect(self):
        self.connects += 1
        self.is_connected = True
    def disconnect(self):
        self.disconnects += 1
        self.is_connected = False
    def read_latest(self):
        if self.delay_reads:
            self.delay_reads -= 1
            raise RuntimeError("has not captured any frames yet")
        return np.zeros((4, 4, 3), dtype=np.uint8)


class CameraReplacementTests(unittest.TestCase):
    def executor(self, old):
        calls = []
        robot = _FakeRobot(calls)
        peer = DelayedCamera("peer")
        robot.cameras = {"wrist": old, "global": peer}
        executor = HardwareIOExecutor(lambda: robot)
        executor.connect(connection_confirmed=True)
        self.addCleanup(executor.close)
        return executor, robot, peer, calls

    def test_slow_first_frame_commits_once_without_rollback_or_torque_change(self):
        old, new = DelayedCamera("old"), DelayedCamera("new", delay_reads=3)
        executor, robot, peer, calls = self.executor(old)
        before = list(calls)
        executor.submit_camera_reconfiguration("wrist", lambda: new).result(timeout=1)
        self.assertIs(robot.cameras["wrist"], new)
        self.assertEqual((old.disconnects, old.connects, new.connects, new.disconnects),
                         (1, 0, 1, 0))
        self.assertEqual((peer.connects, peer.disconnects), (0, 0))
        self.assertEqual(calls, before)

    def test_startup_timeout_rolls_back_once(self):
        old, new = DelayedCamera("old"), DelayedCamera("new", delay_reads=100000)
        executor, robot, peer, calls = self.executor(old)
        before = list(calls)
        with patch("so101_motion.interactive.hardware_io.wait_for_camera_frame",
                   side_effect=lambda c: wait_for_camera_frame(c, timeout_s=.03)):
            with self.assertRaisesRegex(TimeoutError, "no valid frame"):
                executor.submit_camera_reconfiguration("wrist", lambda: new).result(timeout=1)
        self.assertIs(robot.cameras["wrist"], old)
        self.assertEqual((old.disconnects, old.connects, new.connects, new.disconnects),
                         (1, 1, 1, 1))
        self.assertEqual(calls, before)

    def test_healthy_unchanged_apply_does_not_cycle_either_capture(self):
        old, new = DelayedCamera("same"), DelayedCamera("same")
        executor, robot, peer, calls = self.executor(old)
        executor.submit_camera_reconfiguration("wrist", lambda: new).result(timeout=1)
        self.assertIs(robot.cameras["wrist"], old)
        self.assertEqual((old.connects, old.disconnects, new.connects, new.disconnects), (0, 0, 0, 0))

    def test_identical_settings_can_still_repair_an_unhealthy_camera(self):
        old, new = DelayedCamera("same", delay_reads=1), DelayedCamera("same")
        executor, robot, peer, calls = self.executor(old)
        executor.submit_camera_reconfiguration("wrist", lambda: new).result(timeout=1)
        self.assertIs(robot.cameras["wrist"], new)
        self.assertEqual(old.disconnects, 1)

    def test_non_startup_error_fails_immediately(self):
        camera = DelayedCamera("bad")
        camera.read_latest = Mock(side_effect=RuntimeError("read thread is not running"))
        with self.assertRaisesRegex(RuntimeError, "read thread is not running"):
            wait_for_camera_frame(camera)
        camera.read_latest.assert_called_once()

    def test_failed_replacement_cleanup_blocks_rollback_and_subsequent_opens(self):
        class BlockedCamera(DelayedCamera):
            blocked = True
            def read_latest(self):
                raise RuntimeError("read thread is not running")
            def disconnect(self):
                if self.blocked:
                    raise TimeoutError("driver still owns capture")
                super().disconnect()
        old, blocked = DelayedCamera("old"), BlockedCamera("new")
        executor, robot, peer, calls = self.executor(old)
        before = list(calls)
        with self.assertRaisesRegex(RuntimeError, "previous capture was not reopened"):
            executor.submit_camera_reconfiguration("wrist", lambda: blocked).result(timeout=1)
        self.assertEqual(old.connects, 0)
        another = DelayedCamera("third")
        with self.assertRaisesRegex(RuntimeError, "no new capture opened"):
            executor.submit_camera_reconfiguration("wrist", lambda: another).result(timeout=1)
        self.assertEqual(another.connects, 0)
        self.assertEqual(calls, before)
        blocked.blocked = False
        executor.submit_camera_reconfiguration("wrist", lambda: another).result(timeout=1)
        self.assertEqual(blocked.disconnects, 1)
        self.assertIs(robot.cameras["wrist"], another)
        self.assertEqual(executor._camera_cleanup_pending, [])


if __name__ == "__main__":
    unittest.main()
