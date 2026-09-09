"""Single-owner serialized LeRobot follower, camera, and motor-bus I/O."""

from __future__ import annotations

import concurrent.futures
import itertools
import logging
import math
import queue
import threading
import time
from dataclasses import dataclass
from enum import Enum
from types import MappingProxyType
from typing import Any, Callable, Mapping

from ..models import ALL_JOINT_NAMES
from .camera_recovery import wait_for_camera_frame
from .motion_lease import MotionLease
from .observation import (
    CameraFrameEnvelope,
    FrameFreshness,
    ObservationEnvelope,
    ObservationFrameHub,
    TimestampSource,
)


LOGGER = logging.getLogger(__name__)


def _recoverable_camera_read_failure(exc: BaseException) -> bool:
    """Return whether reconnecting the same role can recover this read fault.

    LeRobot's OpenCV backend has two distinct stalled-capture modes: its read
    thread can terminate, or the thread can remain alive while its buffered
    frame timestamp stops advancing. The latter raises ``TimeoutError`` from
    ``read_latest()`` and previously never entered the reconnect path.
    """

    detail = str(exc).lower()
    return any(
        marker in detail
        for marker in (
            "read thread is not running",
            "latest frame is too old",
            "timed out waiting for frame",
            "has not captured any frames yet",
            "exceeded maximum consecutive read failures",
        )
    )


class IOCommandKind(str, Enum):
    CONNECT = "connect"
    DESCRIBE = "describe"
    OBSERVE = "observe"
    DISPATCH = "dispatch"
    TELEMETRY = "telemetry"
    TORQUE = "torque"
    RECONFIGURE_CAMERA = "reconfigure_camera"
    CLOSE = "close"


@dataclass(frozen=True, slots=True)
class PostClipDispatch:
    write_sequence: int
    requested: Mapping[str, float]
    effective_return: Mapping[str, float]
    write_started_monotonic_ns: int
    write_complete_monotonic_ns: int
    motion_epoch: int

    def __post_init__(self) -> None:
        object.__setattr__(self, "requested", MappingProxyType(dict(self.requested)))
        object.__setattr__(self, "effective_return", MappingProxyType(dict(self.effective_return)))


@dataclass(frozen=True, slots=True)
class NamedTelemetrySample:
    sequence: int
    register: str
    values: Mapping[str, float | int]
    sample_monotonic_ns: int

    def __post_init__(self) -> None:
        object.__setattr__(self, "values", MappingProxyType(dict(self.values)))


@dataclass(frozen=True, slots=True)
class HardwareDescription:
    robot_name: str
    robot_id: str | None
    observation_features: Mapping[str, object]
    action_features: Mapping[str, object]

    def __post_init__(self) -> None:
        object.__setattr__(self, "observation_features", MappingProxyType(dict(self.observation_features)))
        object.__setattr__(self, "action_features", MappingProxyType(dict(self.action_features)))


@dataclass(slots=True)
class _Request:
    priority: int
    order: int
    kind: IOCommandKind
    payload: object
    deadline_monotonic_ns: int | None
    future: concurrent.futures.Future[Any]


class HardwareIOExecutor:
    """The only object allowed to touch a physical follower or its bus.

    Requests execute in one worker thread.  Motion requests carry an epoch;
    invalidating the lease makes queued old-epoch writes harmless even if they
    were already submitted.
    """

    def __init__(
        self,
        robot_factory: Callable[[], Any],
        *,
        frame_hub: ObservationFrameHub | None = None,
        monotonic_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        self._robot_factory = robot_factory
        self.frame_hub = frame_hub or ObservationFrameHub()
        self._clock_ns = monotonic_ns
        self._requests: queue.PriorityQueue[tuple[int, int, _Request]] = queue.PriorityQueue()
        self._counter = itertools.count()
        self._thread: threading.Thread | None = None
        self._robot: Any | None = None
        self._closed = False
        self._connected = False
        self._observation_sequence = 0
        self._write_sequence = 0
        self._telemetry_sequence = 0
        self._camera_sequences: dict[str, int] = {}
        self._camera_recovery_after_ns: dict[str, int] = {}
        self._cached_cameras: dict[str, CameraFrameEnvelope] = {}
        self._cached_camera_errors: dict[str, str] = {}
        self._camera_cleanup_pending: list[Any] = []
        self.motion_lease = MotionLease()

    @property
    def connected(self) -> bool:
        return self._connected

    def _ensure_worker(self) -> None:
        if self._closed:
            raise RuntimeError("hardware executor is closed")
        if self._thread is None:
            self._thread = threading.Thread(
                target=self._worker,
                name="so101-hardware-io",
                daemon=True,
            )
            self._thread.start()

    def _submit(
        self,
        kind: IOCommandKind,
        payload: object = None,
        *,
        priority: int,
        deadline_monotonic_ns: int | None = None,
    ) -> concurrent.futures.Future[Any]:
        self._ensure_worker()
        future: concurrent.futures.Future[Any] = concurrent.futures.Future()
        order = next(self._counter)
        request = _Request(priority, order, kind, payload, deadline_monotonic_ns, future)
        self._requests.put((priority, order, request))
        return future

    def connect(
        self,
        *,
        connection_confirmed: bool,
        calibrate: bool = False,
        timeout_s: float = 10.0,
    ) -> None:
        if not connection_confirmed:
            raise PermissionError(
                "physical connection requires explicit confirmation because the official "
                "follower configures motors during connect"
            )
        future = self._submit(
            IOCommandKind.CONNECT,
            {"calibrate": bool(calibrate)},
            priority=0,
            deadline_monotonic_ns=self._clock_ns() + int(timeout_s * 1e9),
        )
        future.result(timeout=timeout_s + 1.0)

    def submit_observation(
        self,
        *,
        priority: int = 20,
        deadline_monotonic_ns: int | None = None,
        include_cameras: bool = True,
    ) -> concurrent.futures.Future[ObservationEnvelope]:
        return self._submit(
            IOCommandKind.OBSERVE,
            {"include_cameras": bool(include_cameras)},
            priority=priority,
            deadline_monotonic_ns=deadline_monotonic_ns,
        )

    def describe(self, *, timeout_s: float = 2.0) -> HardwareDescription:
        return self._submit(IOCommandKind.DESCRIBE, priority=0).result(timeout=timeout_s)

    def submit_sparse_dispatch(
        self,
        action: Mapping[str, float],
        *,
        owner: str,
        motion_lease_epoch: int,
        priority: int = 10,
        deadline_monotonic_ns: int | None = None,
    ) -> concurrent.futures.Future[PostClipDispatch]:
        normalized = {str(name): float(value) for name, value in action.items()}
        return self._submit(
            IOCommandKind.DISPATCH,
            {
                "action": normalized,
                "owner": owner,
                "epoch": motion_lease_epoch,
            },
            priority=priority,
            deadline_monotonic_ns=deadline_monotonic_ns,
        )

    def submit_named_telemetry(
        self,
        register: str,
        *,
        priority: int = 40,
        deadline_monotonic_ns: int | None = None,
    ) -> concurrent.futures.Future[NamedTelemetrySample]:
        if not register:
            raise ValueError("register cannot be empty")
        return self._submit(
            IOCommandKind.TELEMETRY,
            register,
            priority=priority,
            deadline_monotonic_ns=deadline_monotonic_ns,
        )

    def submit_torque_action(
        self,
        enabled: bool,
        *,
        priority: int = 0,
        deadline_monotonic_ns: int | None = None,
    ) -> concurrent.futures.Future[None]:
        return self._submit(
            IOCommandKind.TORQUE,
            bool(enabled),
            priority=priority,
            deadline_monotonic_ns=deadline_monotonic_ns,
        )

    def submit_camera_reconfiguration(
        self,
        role: str,
        camera_factory: Callable[[], Any],
        *,
        priority: int = 0,
    ) -> concurrent.futures.Future[None]:
        """Replace one camera through the serialized hardware owner.

        LeRobot exposes camera connect/read/disconnect primitives but no
        role-local hot-swap API, so the executor composes those official APIs
        without reconnecting the follower or any other camera.
        """

        if not role:
            raise ValueError("camera role cannot be empty")
        if not callable(camera_factory):
            raise TypeError("camera_factory must be callable")
        return self._submit(
            IOCommandKind.RECONFIGURE_CAMERA,
            {"role": str(role), "camera_factory": camera_factory},
            priority=priority,
        )

    def invalidate_motion_epoch_and_purge(self) -> int:
        invalidated = self.motion_lease.invalidate_and_release()
        kept: list[tuple[int, int, _Request]] = []
        while True:
            try:
                item = self._requests.get_nowait()
            except queue.Empty:
                break
            request = item[2]
            if request.kind is IOCommandKind.DISPATCH:
                request.future.set_exception(RuntimeError("motion request purged"))
            else:
                kept.append(item)
        for item in kept:
            self._requests.put(item)
        return invalidated.epoch

    def acquire_motion(self, owner: str) -> int:
        return self.motion_lease.acquire(owner).epoch

    def _require_robot(self) -> Any:
        if self._robot is None or not self._connected:
            raise RuntimeError("physical follower is not connected")
        return self._robot

    def _disconnect_robot_components(self) -> list[BaseException]:
        """Best-effort partial-connect cleanup using official component APIs."""

        robot = self._robot
        if robot is None:
            self._connected = False
            return []
        errors: list[BaseException] = []
        bus = getattr(robot, "bus", None)
        if bus is not None and bool(getattr(bus, "is_connected", False)):
            try:
                bus.disable_torque(num_retry=5)
            except BaseException as exc:
                errors.append(exc)
            try:
                bus.disconnect(disable_torque=False)
            except BaseException as exc:
                errors.append(exc)
        for camera in [*getattr(robot, "cameras", {}).values(), *self._camera_cleanup_pending]:
            if bool(getattr(camera, "is_connected", False)) or getattr(
                camera, "thread", None
            ) is not None:
                try:
                    camera.disconnect()
                except BaseException as exc:
                    errors.append(exc)
        self._camera_cleanup_pending.clear()
        self._connected = False
        self._robot = None
        return errors

    def _execute(self, request: _Request) -> Any:
        if (
            request.deadline_monotonic_ns is not None
            and self._clock_ns() > request.deadline_monotonic_ns
        ):
            raise TimeoutError(f"{request.kind.value} missed its I/O deadline")
        if request.kind is IOCommandKind.CONNECT:
            if self._connected:
                return None
            self._robot = self._robot_factory()
            try:
                self._robot.connect(calibrate=bool(request.payload["calibrate"]))
            except BaseException:
                for cleanup_error in self._disconnect_robot_components():
                    LOGGER.error(
                        "Physical follower cleanup after connect failure also failed: %s",
                        cleanup_error,
                    )
                raise
            self._connected = True
            return None
        robot = self._require_robot()
        if request.kind is IOCommandKind.DESCRIBE:
            return HardwareDescription(
                robot_name=str(robot.name),
                robot_id=getattr(robot, "id", None),
                observation_features=dict(robot.observation_features),
                action_features=dict(robot.action_features),
            )
        if request.kind is IOCommandKind.OBSERVE:
            started = self._clock_ns()
            # LeRobot's SOFollower.get_observation() couples motor and camera
            # reads: one dead camera raises before the valid motor state can be
            # returned. Use the same public bus/camera APIs independently so a
            # video fault cannot stop Cartesian control.
            self._observation_sequence += 1
            include_cameras = bool(
                request.payload is None
                or not isinstance(request.payload, Mapping)
                or request.payload.get("include_cameras", True)
            )
            cameras: dict[str, CameraFrameEnvelope] = dict(self._cached_cameras)
            camera_errors: dict[str, str] = dict(self._cached_camera_errors)
            if hasattr(robot, "cameras"):
                positions = dict(robot.bus.sync_read("Present_Position"))
                raw = {f"{motor}.pos": value for motor, value in positions.items()}
                joints = {name: float(positions[name]) for name in ALL_JOINT_NAMES}
                camera_items = []
                for role, camera in robot.cameras.items() if include_cameras else ():
                    if not getattr(camera, "use_rgb", True):
                        continue
                    try:
                        image = camera.read_latest()
                    except Exception as exc:
                        role_name = str(role)
                        detail = f"{type(exc).__name__}: {exc}"
                        # The official OpenCVCamera capture can either stop its
                        # thread or leave it alive with a permanently stale
                        # frame after a transient USB/AVFoundation failure.
                        # Reconnect only that role, with a cooldown, while
                        # leaving the motor bus, peer camera, motion lease, and
                        # torque untouched.
                        recoverable = _recoverable_camera_read_failure(exc)
                        self_recovering = bool(
                            getattr(camera, "manages_own_recovery", False)
                        )
                        now_ns = self._clock_ns()
                        motion_owner = self.motion_lease.snapshot().owner
                        if (
                            recoverable
                            and not self_recovering
                            and motion_owner is None
                            and now_ns >= self._camera_recovery_after_ns.get(role_name, 0)
                        ):
                            self._camera_recovery_after_ns[role_name] = now_ns + int(5e9)
                            try:
                                if bool(getattr(camera, "is_connected", False)) or getattr(
                                    camera, "thread", None
                                ) is not None:
                                    camera.disconnect()
                                camera.connect()
                                image = camera.read_latest()
                                LOGGER.warning(
                                    "Recovered %s camera after capture stalled; torque was unchanged",
                                    role_name,
                                )
                            except Exception as recovery_exc:
                                camera_errors[role_name] = (
                                    f"{detail}; reconnect failed: "
                                    f"{type(recovery_exc).__name__}: {recovery_exc}"
                                )
                                continue
                        else:
                            if recoverable and self_recovering:
                                detail += "; camera read thread is reopening capture independently"
                            elif recoverable and motion_owner is not None:
                                detail += (
                                    "; automatic reconnect deferred while arm motion "
                                    "is enabled; use Apply for this camera to retry"
                                )
                            camera_errors[role_name] = detail
                            continue
                    raw[role] = image
                    camera_items.append((role, image))
            else:
                # Small test doubles and older compatible Robot implementations
                # may expose only the combined public observation method.
                raw = dict(robot.get_observation())
                joints = {name: float(raw[f"{name}.pos"]) for name in ALL_JOINT_NAMES}
                motor_keys = {f"{name}.pos" for name in ALL_JOINT_NAMES}
                camera_items = [
                    (role, image)
                    for role, image in raw.items()
                    if role not in motor_keys
                    and not role.endswith("_depth")
                    and hasattr(image, "shape")
                ]
            for role, frame in cameras.items():
                raw[role] = frame.image
            for role, image in camera_items:
                completed = self._clock_ns()
                cameras[role] = CameraFrameEnvelope(
                    camera_role=role,
                    image=image,
                    # Official LeRobot 0.6 returns the exact image but no atomic
                    # source sequence/timestamp. Zero means unknown; do not
                    # fabricate freshness by incrementing per observation.
                    delivered_frame_sequence=0,
                    observation_sequence=self._observation_sequence,
                    read_complete_monotonic_ns=completed,
                    capture_host_monotonic_ns=None,
                    timestamp_source=TimestampSource.UNKNOWN,
                    freshness=FrameFreshness.UNKNOWN,
                )
                camera_errors.pop(str(role), None)
            if include_cameras:
                self._cached_cameras = dict(cameras)
                self._cached_camera_errors = dict(camera_errors)
            completed = self._clock_ns()
            envelope = ObservationEnvelope(
                sequence=self._observation_sequence,
                read_started_monotonic_ns=started,
                read_complete_monotonic_ns=completed,
                joint_positions=joints,
                raw_observation=raw,
                cameras=cameras,
                camera_errors=camera_errors,
                backend="physical",
            )
            self.frame_hub.publish(envelope)
            return envelope
        if request.kind is IOCommandKind.RECONFIGURE_CAMERA:
            # A failed replacement may still own a blocked native read. Keep
            # its reference and prohibit another open until cleanup succeeds.
            for pending in list(self._camera_cleanup_pending):
                try:
                    pending.disconnect()
                except BaseException as exc:
                    raise RuntimeError("Previous camera cleanup is incomplete; no new capture opened") from exc
                self._camera_cleanup_pending.remove(pending)
            role = str(request.payload["role"])
            old_camera = robot.cameras.get(role)
            new_camera = request.payload["camera_factory"]()
            old_source = getattr(old_camera, "index_or_path", object())
            new_source = getattr(new_camera, "index_or_path", object())
            same_source = old_camera is not None and old_source == new_source
            old_config = getattr(old_camera, "config", None)
            if same_source and old_config is not None and old_config == getattr(new_camera, "config", None):
                try:
                    old_camera.read_latest()
                except Exception:
                    pass  # An explicit Apply may retry an unhealthy same-source capture.
                else:
                    return None  # Healthy unchanged settings do not require a stream restart.
            if same_source and (
                bool(getattr(old_camera, "is_connected", False))
                or getattr(old_camera, "thread", None) is not None
            ):
                old_camera.disconnect()
            try:
                new_camera.connect()
                # Commit only after a usable frame, allowing bounded startup
                # latency without closing and reopening a healthy new capture.
                wait_for_camera_frame(new_camera)
            except BaseException:
                if bool(getattr(new_camera, "is_connected", False)) or getattr(
                    new_camera, "thread", None
                ) is not None:
                    try:
                        new_camera.disconnect()
                    except BaseException as cleanup_error:
                        LOGGER.error("Failed to clean up replacement camera: %s", cleanup_error)
                        self._camera_cleanup_pending.append(new_camera)
                        raise RuntimeError(
                            "Replacement camera cleanup failed; previous capture was not reopened"
                        ) from cleanup_error
                if same_source and old_camera is not None:
                    try:
                        old_camera.connect()
                    except BaseException as recovery_error:
                        LOGGER.error(
                            "Failed to restore %s camera after replacement failure: %s",
                            role,
                            recovery_error,
                        )
                raise
            if not same_source and old_camera is not None and (
                bool(getattr(old_camera, "is_connected", False))
                or getattr(old_camera, "thread", None) is not None
            ):
                try:
                    old_camera.disconnect()
                except BaseException:
                    # Do not leak the newly opened camera or publish a role
                    # change when the previous source could not be closed.
                    try:
                        new_camera.disconnect()
                    except BaseException as cleanup_error:
                        LOGGER.error(
                            "Failed to clean up replacement after old-camera disconnect failure: %s",
                            cleanup_error,
                        )
                        self._camera_cleanup_pending.append(new_camera)
                    if not bool(getattr(old_camera, "is_connected", False)):
                        try:
                            old_camera.connect()
                        except BaseException as recovery_error:
                            LOGGER.error(
                                "Failed to restore %s camera after disconnect failure: %s",
                                role,
                                recovery_error,
                            )
                    raise
            robot.cameras[role] = new_camera
            self._camera_sequences[role] = 0
            self._camera_recovery_after_ns.pop(role, None)
            self._cached_cameras.pop(role, None)
            self._cached_camera_errors.pop(role, None)
            return None
        if request.kind is IOCommandKind.DISPATCH:
            payload = request.payload
            self.motion_lease.require(owner=payload["owner"], epoch=payload["epoch"])
            started = self._clock_ns()
            returned = dict(robot.send_action(payload["action"]))
            completed = self._clock_ns()
            self.motion_lease.require(owner=payload["owner"], epoch=payload["epoch"])
            self._write_sequence += 1
            return PostClipDispatch(
                write_sequence=self._write_sequence,
                requested=payload["action"],
                effective_return={name: float(value) for name, value in returned.items()},
                write_started_monotonic_ns=started,
                write_complete_monotonic_ns=completed,
                motion_epoch=payload["epoch"],
            )
        if request.kind is IOCommandKind.TELEMETRY:
            values = robot.bus.sync_read(str(request.payload))
            self._telemetry_sequence += 1
            return NamedTelemetrySample(
                sequence=self._telemetry_sequence,
                register=str(request.payload),
                values=values,
                sample_monotonic_ns=self._clock_ns(),
            )
        if request.kind is IOCommandKind.TORQUE:
            if request.payload:
                robot.bus.enable_torque()
            else:
                robot.bus.disable_torque()
            return None
        raise RuntimeError(f"unsupported I/O command {request.kind}")

    def _worker(self) -> None:
        while True:
            _, _, request = self._requests.get()
            if request.kind is IOCommandKind.CLOSE:
                try:
                    cleanup_errors = self._disconnect_robot_components()
                    if cleanup_errors:
                        raise RuntimeError(
                            "physical cleanup failed: "
                            + "; ".join(str(exc) for exc in cleanup_errors)
                        )
                    request.future.set_result(None)
                except BaseException as exc:
                    request.future.set_exception(exc)
                return
            if request.future.cancelled():
                continue
            try:
                request.future.set_result(self._execute(request))
            except BaseException as exc:
                request.future.set_exception(exc)

    def close(self, *, timeout_s: float = 5.0) -> None:
        if self._closed:
            return
        self.invalidate_motion_epoch_and_purge()
        if self._thread is not None:
            future = self._submit(IOCommandKind.CLOSE, priority=-100)
            try:
                future.result(timeout=timeout_s)
            finally:
                self._thread.join(timeout=timeout_s)
                self._closed = True
        else:
            self._closed = True
