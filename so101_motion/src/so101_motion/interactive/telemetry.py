"""Named SO-101 health classification with dwell, hysteresis, and staleness."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from types import MappingProxyType
from typing import Mapping

from ..models import ALL_JOINT_NAMES
from .artifacts import TelemetryProfile, TelemetryThreshold


DISPLAY_NAMES: Mapping[str, str] = MappingProxyType(
    {
        "shoulder_pan": "Base rotation",
        "shoulder_lift": "Shoulder lift",
        "elbow_flex": "Elbow",
        "wrist_flex": "Wrist pitch",
        "wrist_roll": "Wrist roll",
        "gripper": "Gripper jaw",
    }
)


class ServoHealthState(str, Enum):
    UNKNOWN = "UNKNOWN"
    NORMAL = "NORMAL"
    ELEVATED = "ELEVATED"
    CONTACT = "CONTACT"
    STALLED = "STALLED"
    OVERLOADED = "OVERLOADED"
    SERVO_FAULT = "SERVO_FAULT"
    THERMAL_OR_VOLTAGE_FAULT = "THERMAL_OR_VOLTAGE_FAULT"
    OFFLINE = "OFFLINE"
    STALE = "STALE"


@dataclass(frozen=True, slots=True)
class ServoSignals:
    joint_name: str
    sample_monotonic_ns: int
    position: float
    commanded: float
    velocity: float = 0.0
    load_raw: float | None = None
    current_raw: float | None = None
    temperature_c: float | None = None
    voltage_raw: float | None = None
    status_raw: int | None = None
    moving_raw: int | None = None
    torque_enabled: int | None = None
    read_ok: bool = True

    @property
    def tracking_error(self) -> float:
        return self.commanded - self.position


@dataclass(frozen=True, slots=True)
class ServoHealth:
    joint_name: str
    display_name: str
    state: ServoHealthState
    signals: ServoSignals
    sample_age_s: float
    classifier_version: str
    message: str


@dataclass(slots=True)
class _Latch:
    state: ServoHealthState = ServoHealthState.UNKNOWN
    candidate: ServoHealthState | None = None
    candidate_since_ns: int | None = None
    clear_since_ns: int | None = None


class ServoHealthClassifier:
    VERSION = "so101-health-v1"
    _STS3215_STATUS_FLAGS: Mapping[int, str] = MappingProxyType(
        {
            0: "voltage",
            1: "sensor",
            2: "temperature",
            3: "current",
            4: "angle",
            5: "overload",
        }
    )

    def __init__(self, profile: TelemetryProfile | None) -> None:
        self.profile = profile
        self._latches = {name: _Latch() for name in ALL_JOINT_NAMES}

    @staticmethod
    def _above(value: float | None, threshold: float | None) -> bool:
        return value is not None and threshold is not None and abs(value) >= threshold

    @classmethod
    def _status_fault(cls, signals: ServoSignals) -> ServoHealthState | None:
        if signals.status_raw is None:
            return None
        status = int(signals.status_raw) & 0x3F
        if status == 0:
            return None
        if status & ((1 << 3) | (1 << 5)):
            return ServoHealthState.OVERLOADED
        if status & ((1 << 0) | (1 << 2)):
            return ServoHealthState.THERMAL_OR_VOLTAGE_FAULT
        return ServoHealthState.SERVO_FAULT

    @classmethod
    def _status_message(cls, signals: ServoSignals) -> str:
        status = 0 if signals.status_raw is None else int(signals.status_raw) & 0x3F
        active = [name for bit, name in cls._STS3215_STATUS_FLAGS.items() if status & (1 << bit)]
        return "STS3215 protection status: " + ", ".join(active)

    def _instantaneous(
        self, signals: ServoSignals, threshold: TelemetryThreshold
    ) -> ServoHealthState:
        if not signals.read_ok:
            return ServoHealthState.OFFLINE
        status_fault = self._status_fault(signals)
        if status_fault is not None:
            return status_fault
        if (
            signals.temperature_c is not None
            and (
                (threshold.temperature_min_c is not None and signals.temperature_c < threshold.temperature_min_c)
                or (threshold.temperature_max_c is not None and signals.temperature_c > threshold.temperature_max_c)
            )
        ) or (
            signals.voltage_raw is not None
            and (
                (threshold.voltage_min_raw is not None and signals.voltage_raw < threshold.voltage_min_raw)
                or (threshold.voltage_max_raw is not None and signals.voltage_raw > threshold.voltage_max_raw)
            )
        ):
            return ServoHealthState.THERMAL_OR_VOLTAGE_FAULT
        status_overload = (
            self.profile is not None
            and self.profile.overload_status_mask is not None
            and signals.status_raw is not None
            and bool(signals.status_raw & self.profile.overload_status_mask)
        )
        critical_signal = self._above(signals.load_raw, threshold.load_critical) or self._above(
            signals.current_raw, threshold.current_critical
        )
        stalled = (
            abs(signals.tracking_error) >= threshold.tracking_error_critical
            and abs(signals.velocity) <= threshold.stall_velocity
        )
        if status_overload:
            return ServoHealthState.OVERLOADED
        if critical_signal and stalled:
            return ServoHealthState.STALLED
        if self._above(signals.load_raw, threshold.load_warn) or self._above(
            signals.current_raw, threshold.current_warn
        ):
            return ServoHealthState.ELEVATED
        return ServoHealthState.NORMAL

    def classify(self, signals: ServoSignals, *, now_monotonic_ns: int) -> ServoHealth:
        if signals.joint_name not in ALL_JOINT_NAMES:
            raise ValueError(f"unknown joint {signals.joint_name!r}")
        age_s = max(0.0, (now_monotonic_ns - signals.sample_monotonic_ns) / 1e9)
        if self.profile is None or not self.profile.validated:
            latch = self._latches[signals.joint_name]
            default_threshold = TelemetryThreshold()
            if age_s > default_threshold.max_age_s:
                latch.state = ServoHealthState.STALE
                return ServoHealth(
                    signals.joint_name,
                    DISPLAY_NAMES[signals.joint_name],
                    ServoHealthState.STALE,
                    signals,
                    age_s,
                    self.VERSION,
                    "Telemetry is stale",
                )
            instantaneous = (
                ServoHealthState.OFFLINE
                if not signals.read_ok
                else self._status_fault(signals) or ServoHealthState.NORMAL
            )
            if instantaneous is not ServoHealthState.NORMAL:
                latch.state = instantaneous
                latch.candidate = None
                latch.candidate_since_ns = None
            elif latch.state in {
                ServoHealthState.OFFLINE,
                ServoHealthState.OVERLOADED,
                ServoHealthState.SERVO_FAULT,
                ServoHealthState.THERMAL_OR_VOLTAGE_FAULT,
            }:
                if latch.candidate is not ServoHealthState.NORMAL:
                    latch.candidate = ServoHealthState.NORMAL
                    latch.candidate_since_ns = now_monotonic_ns
                elif (
                    latch.candidate_since_ns is not None
                    and (now_monotonic_ns - latch.candidate_since_ns) / 1e9
                    >= default_threshold.clear_dwell_s
                ):
                    latch.state = ServoHealthState.NORMAL
                    latch.candidate = None
                    latch.candidate_since_ns = None
            else:
                latch.state = ServoHealthState.NORMAL
            if latch.state is ServoHealthState.NORMAL:
                message = "Connected; servo reports no active protection fault"
            elif latch.state in {
                ServoHealthState.OVERLOADED,
                ServoHealthState.SERVO_FAULT,
                ServoHealthState.THERMAL_OR_VOLTAGE_FAULT,
            }:
                message = self._status_message(signals)
            else:
                message = "Repeated telemetry read failure"
            return ServoHealth(
                joint_name=signals.joint_name,
                display_name=DISPLAY_NAMES[signals.joint_name],
                state=latch.state,
                signals=signals,
                sample_age_s=age_s,
                classifier_version=self.VERSION,
                message=message,
            )
        threshold = self.profile.thresholds[signals.joint_name]
        if age_s > threshold.max_age_s:
            state = ServoHealthState.STALE
            self._latches[signals.joint_name].state = state
            return ServoHealth(
                signals.joint_name,
                DISPLAY_NAMES[signals.joint_name],
                state,
                signals,
                age_s,
                self.VERSION,
                "Telemetry is stale",
            )

        instantaneous = self._instantaneous(signals, threshold)
        latch = self._latches[signals.joint_name]
        if instantaneous in {
            ServoHealthState.OFFLINE,
            ServoHealthState.STALLED,
            ServoHealthState.OVERLOADED,
            ServoHealthState.SERVO_FAULT,
            ServoHealthState.THERMAL_OR_VOLTAGE_FAULT,
        }:
            dwell = threshold.overload_dwell_s
        elif instantaneous is ServoHealthState.ELEVATED:
            dwell = threshold.warning_dwell_s
        else:
            dwell = threshold.clear_dwell_s

        if instantaneous == latch.state:
            latch.candidate = None
            latch.candidate_since_ns = None
        elif latch.candidate != instantaneous:
            latch.candidate = instantaneous
            latch.candidate_since_ns = now_monotonic_ns
        elif latch.candidate_since_ns is not None and (
            now_monotonic_ns - latch.candidate_since_ns
        ) / 1e9 >= dwell:
            latch.state = instantaneous
            latch.candidate = None
            latch.candidate_since_ns = None

        if latch.state is ServoHealthState.UNKNOWN and instantaneous is ServoHealthState.NORMAL:
            latch.state = ServoHealthState.NORMAL
        message = {
            ServoHealthState.NORMAL: "Fresh telemetry is below configured thresholds",
            ServoHealthState.ELEVATED: "Sustained load/current warning",
            ServoHealthState.STALLED: "Sustained tracking error with critical load/current and near-zero motion",
            ServoHealthState.OVERLOADED: "Validated servo overload status is active",
            ServoHealthState.SERVO_FAULT: self._status_message(signals),
            ServoHealthState.OFFLINE: "Repeated telemetry read failure",
            ServoHealthState.UNKNOWN: "Classifier dwell has not completed",
        }.get(latch.state, latch.state.value)
        return ServoHealth(
            signals.joint_name,
            DISPLAY_NAMES[signals.joint_name],
            latch.state,
            signals,
            age_s,
            self.VERSION,
            message,
        )
