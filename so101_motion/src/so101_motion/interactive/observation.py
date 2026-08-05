"""Backend-neutral observation and camera frame envelopes."""

from __future__ import annotations

import time
from dataclasses import dataclass, field
from enum import Enum
from threading import Condition
from types import MappingProxyType
from typing import Any, Mapping

from ..models import ALL_JOINT_NAMES


class TimestampSource(str, Enum):
    ATOMIC_HOST_CAPTURE = "atomic_host_capture"
    READ_COMPLETE = "read_complete"
    UNKNOWN = "unknown"


class FrameFreshness(str, Enum):
    FRESH = "fresh"
    REPEATED = "repeated"
    STALE = "stale"
    UNKNOWN = "unknown"


@dataclass(frozen=True, slots=True)
class CameraFrameEnvelope:
    camera_role: str
    image: Any = field(repr=False, compare=False)
    delivered_frame_sequence: int
    observation_sequence: int
    read_complete_monotonic_ns: int
    capture_host_monotonic_ns: int | None = None
    timestamp_source: TimestampSource = TimestampSource.UNKNOWN
    freshness: FrameFreshness = FrameFreshness.UNKNOWN

    def __post_init__(self) -> None:
        if not self.camera_role:
            raise ValueError("camera_role cannot be empty")
        for name in (
            "delivered_frame_sequence",
            "observation_sequence",
            "read_complete_monotonic_ns",
        ):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} cannot be negative")
        if self.capture_host_monotonic_ns is not None and self.capture_host_monotonic_ns < 0:
            raise ValueError("capture_host_monotonic_ns cannot be negative")
        if not isinstance(self.timestamp_source, TimestampSource):
            object.__setattr__(self, "timestamp_source", TimestampSource(self.timestamp_source))
        if not isinstance(self.freshness, FrameFreshness):
            object.__setattr__(self, "freshness", FrameFreshness(self.freshness))

    def age_ns(self, now_ns: int | None = None) -> int | None:
        if self.capture_host_monotonic_ns is None:
            return None
        current = time.monotonic_ns() if now_ns is None else now_ns
        return max(0, current - self.capture_host_monotonic_ns)


@dataclass(frozen=True, slots=True)
class ObservationEnvelope:
    sequence: int
    read_started_monotonic_ns: int
    read_complete_monotonic_ns: int
    joint_positions: Mapping[str, float]
    raw_observation: Mapping[str, Any] = field(repr=False, compare=False)
    cameras: Mapping[str, CameraFrameEnvelope] = field(default_factory=dict, compare=False)
    backend: str = "unknown"
    camera_errors: Mapping[str, str] = field(default_factory=dict, compare=False)

    def __post_init__(self) -> None:
        if self.sequence < 0:
            raise ValueError("sequence cannot be negative")
        if self.read_started_monotonic_ns < 0 or self.read_complete_monotonic_ns < 0:
            raise ValueError("observation timestamps cannot be negative")
        missing = sorted(set(ALL_JOINT_NAMES) - set(self.joint_positions))
        if missing:
            raise ValueError(f"joint_positions is missing {missing}")
        object.__setattr__(
            self,
            "joint_positions",
            MappingProxyType({name: float(self.joint_positions[name]) for name in ALL_JOINT_NAMES}),
        )
        object.__setattr__(self, "raw_observation", MappingProxyType(dict(self.raw_observation)))
        object.__setattr__(self, "cameras", MappingProxyType(dict(self.cameras)))
        object.__setattr__(
            self,
            "camera_errors",
            MappingProxyType({str(role): str(error) for role, error in self.camera_errors.items()}),
        )


class ObservationFrameHub:
    """Latest-only, bounded fanout; slow consumers never back up control I/O."""

    def __init__(self) -> None:
        self._condition = Condition()
        self._latest: ObservationEnvelope | None = None

    def publish(self, observation: ObservationEnvelope) -> ObservationEnvelope:
        if not isinstance(observation, ObservationEnvelope):
            raise TypeError("observation must be an ObservationEnvelope")
        with self._condition:
            if self._latest is not None and observation.sequence <= self._latest.sequence:
                raise ValueError("observation sequences must increase")
            self._latest = observation
            self._condition.notify_all()
        return observation

    def latest(self) -> ObservationEnvelope | None:
        with self._condition:
            return self._latest

    def wait_after(
        self, sequence: int, *, timeout_s: float | None = None
    ) -> ObservationEnvelope | None:
        with self._condition:
            self._condition.wait_for(
                lambda: self._latest is not None and self._latest.sequence > sequence,
                timeout=timeout_s,
            )
            if self._latest is None or self._latest.sequence <= sequence:
                return None
            return self._latest
