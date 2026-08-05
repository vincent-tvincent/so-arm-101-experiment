"""Visible-browser key routing with heartbeat and momentary speed boost."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Callable, Iterable, Mapping

import numpy as np

from .models import (
    ControlIntent,
    DiscreteEvent,
    JogProfile,
    JogProfileName,
)


DEFAULT_PROFILES: Mapping[JogProfileName, JogProfile] = {
    JogProfileName.FINE: JogProfile(
        JogProfileName.FINE,
        xyz_speed_m_s=0.005,
        orientation_speed_rad_s=math.radians(5.0),
        jaw_speed_units_s=5.0,
    ),
    JogProfileName.NORMAL: JogProfile(
        JogProfileName.NORMAL,
        xyz_speed_m_s=0.020,
        orientation_speed_rad_s=math.radians(15.0),
        jaw_speed_units_s=20.0,
    ),
    JogProfileName.COARSE: JogProfile(
        JogProfileName.COARSE,
        xyz_speed_m_s=0.040,
        orientation_speed_rad_s=math.radians(25.0),
        jaw_speed_units_s=40.0,
    ),
}


_PROFILE_KEYS = {
    "Digit1": JogProfileName.FINE,
    "Digit2": JogProfileName.NORMAL,
    "Digit3": JogProfileName.COARSE,
}

_MOTION_KEYS = {
    "KeyW",
    "KeyA",
    "KeyS",
    "KeyD",
    "KeyQ",
    "KeyE",
    "KeyI",
    "KeyK",
    "KeyJ",
    "KeyL",
    "KeyU",
    "KeyO",
}

_EVENT_KEYS = {
    "KeyM": DiscreteEvent.TOGGLE_POSITION_ONLY,
    "KeyP": DiscreteEvent.ALIGN_STRAIGHT_DOWN,
    "KeyR": DiscreteEvent.TOGGLE_DOWN_LOCK,
    "KeyC": DiscreteEvent.ALIGN_CAMERA_PLANE,
    "KeyT": DiscreteEvent.TOGGLE_CAMERA_LOCK,
    "BracketLeft": DiscreteEvent.WRIST_ROLL_REFERENCE_MINUS_90,
    "Backslash": DiscreteEvent.WRIST_ROLL_REFERENCE,
    "BracketRight": DiscreteEvent.WRIST_ROLL_REFERENCE_PLUS_90,
    "Space": DiscreteEvent.MARK_CRITICAL_POINT,
    "Backspace": DiscreteEvent.REMOVE_CRITICAL_POINT,
    "KeyG": DiscreteEvent.GENERATE_TRAJECTORIES,
    "ArrowUp": DiscreteEvent.SELECT_PREVIOUS_CANDIDATE,
    "ArrowDown": DiscreteEvent.SELECT_NEXT_CANDIDATE,
    "KeyV": DiscreteEvent.REPLAY_SIMULATION,
    "ArrowRight": DiscreteEvent.FINISH_EPISODE,
    "ArrowLeft": DiscreteEvent.DISCARD_EPISODE,
    "Escape": DiscreteEvent.SOFTWARE_ABORT,
}


@dataclass(frozen=True, slots=True)
class InputRouterConfig:
    require_deadman: bool = False
    heartbeat_timeout_s: float = 0.250
    control_frame_yaw_rad: float = 0.0
    default_profile: JogProfileName = JogProfileName.NORMAL

    def __post_init__(self) -> None:
        if not math.isfinite(float(self.heartbeat_timeout_s)) or self.heartbeat_timeout_s <= 0.0:
            raise ValueError("heartbeat_timeout_s must be positive and finite")
        if not math.isfinite(float(self.control_frame_yaw_rad)):
            raise ValueError("control_frame_yaw_rad must be finite")
        if not isinstance(self.default_profile, JogProfileName):
            object.__setattr__(
                self, "default_profile", JogProfileName(self.default_profile)
            )


class BrowserInputRouter:
    """Convert browser edge events into one fixed-clock :class:`ControlIntent`."""

    def __init__(
        self,
        config: InputRouterConfig | None = None,
        *,
        profiles: Mapping[JogProfileName, JogProfile] | None = None,
        clock_ns: Callable[[], int] = time.monotonic_ns,
    ) -> None:
        self.config = config or InputRouterConfig()
        self.profiles = dict(profiles or DEFAULT_PROFILES)
        missing = set(JogProfileName) - set(self.profiles)
        if missing:
            raise ValueError(f"profiles are missing {sorted(item.value for item in missing)}")
        self.clock_ns = clock_ns
        self._held: set[str] = set()
        self._pending_motion_taps: set[str] = set()
        self._pending_events: list[DiscreteEvent] = []
        self._last_client_sequence = -1
        self._intent_sequence = 0
        self._last_heartbeat_ns: int | None = None
        self._focused = False
        self._visible = False
        self._profile = self.config.default_profile

    @property
    def held_codes(self) -> tuple[str, ...]:
        return tuple(sorted(self._held))

    @property
    def active_profile(self) -> JogProfileName:
        return (
            JogProfileName.COARSE
            if "ShiftLeft" in self._held
            else self._profile
        )

    @property
    def selected_profile(self) -> JogProfileName:
        """Return the persistent 1/2/3 selection without a Shift override."""

        return self._profile

    @property
    def speed_boost_active(self) -> bool:
        return "ShiftLeft" in self._held

    def input_is_fresh(self, *, now_ns: int | None = None) -> bool:
        now = self.clock_ns() if now_ns is None else now_ns
        if isinstance(now, bool) or not isinstance(now, int) or now < 0:
            raise ValueError("now_ns must be a non-negative integer")
        return self._is_fresh(now)

    def _accept_sequence(self, sequence: int) -> bool:
        if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
            raise ValueError("sequence must be a non-negative integer")
        if sequence <= self._last_client_sequence:
            return False
        self._last_client_sequence = sequence
        return True

    def clear(self) -> None:
        self._held.clear()
        self._pending_motion_taps.clear()

    def queue_event(self, event: DiscreteEvent) -> None:
        """Queue one UI-originated discrete event for the next control tick."""

        if not isinstance(event, DiscreteEvent):
            raise TypeError("event must be a DiscreteEvent")
        self._pending_events.append(event)

    def reset_client(self) -> None:
        """Forget all state when a new browser receives the control lease."""

        self.clear()
        self._pending_events.clear()
        self._last_client_sequence = -1
        self._last_heartbeat_ns = None
        self._focused = False
        self._visible = False

    def heartbeat(
        self,
        *,
        sequence: int,
        focus: bool,
        visible: bool,
        received_monotonic_ns: int | None = None,
    ) -> bool:
        if not self._accept_sequence(sequence):
            return False
        now_ns = self.clock_ns() if received_monotonic_ns is None else received_monotonic_ns
        if isinstance(now_ns, bool) or now_ns < 0:
            raise ValueError("received_monotonic_ns must be non-negative")
        self._last_heartbeat_ns = int(now_ns)
        self._focused = bool(focus)
        self._visible = bool(visible)
        if not self._focused or not self._visible:
            self.clear()
        return True

    def key_down(self, code: str, *, sequence: int) -> bool:
        if not self._accept_sequence(sequence):
            return False
        if not isinstance(code, str) or not code:
            raise ValueError("code must be a non-empty string")
        if code in self._held:
            return True
        self._held.add(code)
        if code in _MOTION_KEYS and (
            "ShiftLeft" in self._held or not self.config.require_deadman
        ):
            # Preserve one control tick for a deliberate tap. Browsers can send
            # key-down and key-up between two server ticks; without this pulse,
            # quick but valid Shift+key input is silently lost.
            self._pending_motion_taps.add(code)
        if code in _PROFILE_KEYS:
            self._profile = _PROFILE_KEYS[code]
        event = _EVENT_KEYS.get(code)
        if event is not None:
            self._pending_events.append(event)
        if code == "KeyH":
            self._pending_events.append(
                DiscreteEvent.REQUEST_HOME
                if "ShiftLeft" in self._held
                else DiscreteEvent.REQUEST_HOME_PRESERVE_WRIST
            )
        if code == "KeyF" and "ControlLeft" in self._held:
            self._pending_events.append(DiscreteEvent.REQUEST_FOLD)
        return True

    def key_up(self, code: str, *, sequence: int) -> bool:
        if not self._accept_sequence(sequence):
            return False
        if not isinstance(code, str) or not code:
            raise ValueError("code must be a non-empty string")
        self._held.discard(code)
        return True

    def key_state_snapshot(
        self,
        pressed_codes: Iterable[str],
        *,
        sequence: int,
    ) -> bool:
        if not self._accept_sequence(sequence):
            return False
        pressed = set(pressed_codes)
        if any(not isinstance(code, str) or not code for code in pressed):
            raise ValueError("pressed_codes must contain non-empty strings")
        self._held = pressed
        for code, profile in _PROFILE_KEYS.items():
            if code in pressed:
                self._profile = profile
        return True

    def _is_fresh(self, now_ns: int) -> bool:
        if self._last_heartbeat_ns is None or not self._focused or not self._visible:
            return False
        age_s = (now_ns - self._last_heartbeat_ns) / 1_000_000_000.0
        return 0.0 <= age_s <= self.config.heartbeat_timeout_s

    def build_intent(self, *, now_ns: int | None = None) -> ControlIntent:
        now = self.clock_ns() if now_ns is None else now_ns
        if isinstance(now, bool) or not isinstance(now, int) or now < 0:
            raise ValueError("now_ns must be a non-negative integer")
        fresh = self._is_fresh(now)
        if not fresh:
            self.clear()
        tapped = set(self._pending_motion_taps)
        self._pending_motion_taps.clear()
        active_codes = self._held | tapped
        deadman = "ShiftLeft" in self._held
        motion_enabled = fresh and (
            deadman or bool(tapped) or not self.config.require_deadman
        )
        effective_profile = self.active_profile
        profile = self.profiles[effective_profile]

        direction_C = np.array(
            [
                float("KeyW" in active_codes) - float("KeyS" in active_codes),
                float("KeyA" in active_codes) - float("KeyD" in active_codes),
                float("KeyQ" in active_codes) - float("KeyE" in active_codes),
            ],
            dtype=float,
        )
        norm = float(np.linalg.norm(direction_C))
        if norm > 1.0:
            direction_C /= norm
        yaw = self.config.control_frame_yaw_rad
        rotation_WC = np.array(
            [
                [math.cos(yaw), -math.sin(yaw), 0.0],
                [math.sin(yaw), math.cos(yaw), 0.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=float,
        )
        translation = rotation_WC @ direction_C * profile.xyz_speed_m_s
        elevation_rate = profile.orientation_speed_rad_s * (
            float("KeyI" in active_codes) - float("KeyK" in active_codes)
        )
        roll_rate = profile.orientation_speed_rad_s * (
            float("KeyL" in active_codes) - float("KeyJ" in active_codes)
        )
        jaw_rate = profile.jaw_speed_units_s * (
            float("KeyU" in active_codes) - float("KeyO" in active_codes)
        )
        if not motion_enabled:
            translation[:] = 0.0
            elevation_rate = 0.0
            roll_rate = 0.0
            jaw_rate = 0.0

        events = tuple(self._pending_events)
        self._pending_events.clear()
        result = ControlIntent(
            sequence=self._intent_sequence,
            source_monotonic_ns=now,
            held_codes=self.held_codes,
            translation_velocity_W_m_s=tuple(float(value) for value in translation),
            elevation_rate_rad_s=elevation_rate,
            tool_roll_rate_rad_s=roll_rate,
            jaw_velocity_units_s=jaw_rate,
            profile=effective_profile,
            deadman_active=deadman,
            input_fresh=fresh,
            discrete_events=events,
        )
        self._intent_sequence += 1
        return result
