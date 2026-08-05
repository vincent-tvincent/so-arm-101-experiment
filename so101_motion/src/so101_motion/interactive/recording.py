"""LeRobot-native episode recording plus synchronized controller sidecars."""

from __future__ import annotations

import hashlib
import json
import time
import uuid
from dataclasses import asdict, dataclass, field
from pathlib import Path
from types import MappingProxyType
from typing import Any, Mapping

from ..models import ALL_JOINT_NAMES
from .artifacts import canonical_json
from .models import CommandDecision, ControlIntent, OrientationMode
from .observation import ObservationEnvelope


@dataclass(frozen=True, slots=True)
class CriticalPoint:
    id: str
    controller_event_sequence: int
    dataset_frame_index: int | None
    semantic_kind: str
    exactness: str
    position_tolerance_m: float
    orientation_tolerance_rad: float
    jaw_tolerance_units: float
    measured_joints: Mapping[str, float]
    commanded_joints: Mapping[str, float]
    measured_tcp_position_m: tuple[float, float, float]
    accepted_tcp_position_m: tuple[float, float, float]
    orientation_mode: OrientationMode
    camera_sequences: Mapping[str, int]
    artifact_hashes: Mapping[str, str]
    forced: bool = False

    def __post_init__(self) -> None:
        if self.exactness not in {"HARD", "SOFT"}:
            raise ValueError("exactness must be HARD or SOFT")
        object.__setattr__(self, "measured_joints", MappingProxyType(dict(self.measured_joints)))
        object.__setattr__(self, "commanded_joints", MappingProxyType(dict(self.commanded_joints)))
        object.__setattr__(self, "camera_sequences", MappingProxyType(dict(self.camera_sequences)))
        object.__setattr__(self, "artifact_hashes", MappingProxyType(dict(self.artifact_hashes)))

    def to_dict(self) -> dict[str, object]:
        return {
            "id": self.id,
            "controller_event_sequence": self.controller_event_sequence,
            "dataset_frame_index": self.dataset_frame_index,
            "semantic_kind": self.semantic_kind,
            "exactness": self.exactness,
            "position_tolerance_m": self.position_tolerance_m,
            "orientation_tolerance_rad": self.orientation_tolerance_rad,
            "jaw_tolerance_units": self.jaw_tolerance_units,
            "measured_joints": dict(self.measured_joints),
            "commanded_joints": dict(self.commanded_joints),
            "measured_tcp_position_m": list(self.measured_tcp_position_m),
            "accepted_tcp_position_m": list(self.accepted_tcp_position_m),
            "orientation_mode": self.orientation_mode.value,
            "camera_sequences": dict(self.camera_sequences),
            "artifact_hashes": dict(self.artifact_hashes),
            "forced": self.forced,
        }


@dataclass(frozen=True, slots=True)
class KeyframeSession:
    session_id: str
    task: str
    critical_points: tuple[CriticalPoint, ...]
    artifact_hashes: Mapping[str, str]

    def __post_init__(self) -> None:
        object.__setattr__(self, "artifact_hashes", MappingProxyType(dict(self.artifact_hashes)))

    @property
    def session_sha256(self) -> str:
        payload = {
            "session_id": self.session_id,
            "task": self.task,
            "critical_points": [item.to_dict() for item in self.critical_points],
            "artifact_hashes": dict(self.artifact_hashes),
        }
        return hashlib.sha256(canonical_json(payload).encode("utf-8")).hexdigest()


@dataclass(frozen=True, slots=True)
class EpisodeReference:
    session_id: str
    episode_index: int | None
    frame_count: int
    sidecar_path: str
    keyframe_session: KeyframeSession


def _intent_data(intent: ControlIntent) -> dict[str, object]:
    return {
        "sequence": intent.sequence,
        "source_monotonic_ns": intent.source_monotonic_ns,
        "held_codes": list(intent.held_codes),
        "translation_velocity_W_m_s": list(intent.translation_velocity_W_m_s),
        "elevation_rate_rad_s": intent.elevation_rate_rad_s,
        "tool_roll_rate_rad_s": intent.tool_roll_rate_rad_s,
        "jaw_velocity_units_s": intent.jaw_velocity_units_s,
        "profile": intent.profile.value,
        "deadman_active": intent.deadman_active,
        "input_fresh": intent.input_fresh,
        "discrete_events": [event.value for event in intent.discrete_events],
    }


def _decision_data(decision: CommandDecision) -> dict[str, object]:
    return {
        "accepted": decision.accepted,
        "reason_code": decision.reason_code.value,
        "message": decision.message,
        "desired_xyz_m": list(decision.user_desired_target.position_W_m),
        "accepted_xyz_m": list(decision.accepted_achievable_target.position_W_m),
        "orientation_mode": decision.accepted_achievable_target.orientation_mode.value,
        "accepted_quaternion_xyzw": list(
            decision.accepted_achievable_target.orientation_quaternion_xyzw
        ),
        "jaw_position": decision.accepted_achievable_target.jaw_position,
        "sparse_action": dict(decision.sparse_action),
        "position_error_m": (
            None if decision.resolved_pose is None else decision.resolved_pose.position_error_m
        ),
        "semantic_error_rad": (
            None if decision.resolved_pose is None else decision.resolved_pose.semantic_error_rad
        ),
    }


class LeRobotEpisodeRecorder:
    """Adapter around the official ``LeRobotDataset`` lifecycle.

    Feature ordering and image/state/action packing are delegated to LeRobot's
    public ``build_dataset_frame`` helper.  Extended timing and controller
    evidence is kept in a frame-indexed JSON sidecar.
    """

    def __init__(
        self,
        dataset: Any,
        *,
        sidecar_directory: str | Path,
        artifact_hashes: Mapping[str, str] | None = None,
    ) -> None:
        self.dataset = dataset
        self.sidecar_directory = Path(sidecar_directory).expanduser().resolve()
        self.artifact_hashes = dict(artifact_hashes or {})
        self._active = False
        self._session_id = ""
        self._task = ""
        self._events: list[dict[str, object]] = []
        self._critical_points: list[CriticalPoint] = []
        self._pending_marker: dict[str, object] | None = None
        self._frame_count = 0

    def start(self, task: str, configuration_snapshot: Mapping[str, object]) -> str:
        if self._active:
            raise RuntimeError("an episode is already active")
        if not task.strip():
            raise ValueError("task cannot be empty")
        self._session_id = uuid.uuid4().hex
        self._task = task.strip()
        self._events = [
            {
                "type": "session_start",
                "session_id": self._session_id,
                "monotonic_ns": time.monotonic_ns(),
                "configuration": dict(configuration_snapshot),
                "artifact_hashes": dict(self.artifact_hashes),
            }
        ]
        self._critical_points = []
        self._pending_marker = None
        self._frame_count = 0
        self._active = True
        return self._session_id

    def append_controller_event(
        self,
        sequence: int,
        intent: ControlIntent,
        decision: CommandDecision,
        *,
        observation_sequence: int | None,
        write_sequence: int | None,
        servo_health: Mapping[str, object] | None = None,
    ) -> None:
        if not self._active:
            return
        self._events.append(
            {
                "type": "controller_event",
                "sequence": sequence,
                "monotonic_ns": time.monotonic_ns(),
                "intent": _intent_data(intent),
                "decision": _decision_data(decision),
                "observation_sequence": observation_sequence,
                "write_sequence": write_sequence,
                "servo_health": dict(servo_health or {}),
            }
        )

    def request_critical_point(
        self,
        *,
        semantic_kind: str = "transit",
        exactness: str = "HARD",
        position_tolerance_m: float = 0.002,
        orientation_tolerance_rad: float = 0.05,
        jaw_tolerance_units: float = 2.0,
        forced: bool = False,
    ) -> None:
        if not self._active:
            raise RuntimeError("no episode is active")
        self._pending_marker = {
            "id": uuid.uuid4().hex,
            "semantic_kind": semantic_kind,
            "exactness": exactness,
            "position_tolerance_m": position_tolerance_m,
            "orientation_tolerance_rad": orientation_tolerance_rad,
            "jaw_tolerance_units": jaw_tolerance_units,
            "forced": forced,
        }

    def remove_latest_uncommitted_critical_point(self) -> bool:
        if self._pending_marker is not None:
            self._pending_marker = None
            return True
        return False

    def append_dataset_frame(
        self,
        observation: ObservationEnvelope,
        effective_dispatched_target: Mapping[str, float],
        *,
        controller_event_sequence: int,
        decision: CommandDecision,
        measured_tcp_position_m: tuple[float, float, float],
        write_sequence: int | None,
        write_keys: tuple[str, ...] = (),
        send_action_return: Mapping[str, float] | None = None,
    ) -> int:
        if not self._active:
            raise RuntimeError("no episode is active")
        from lerobot.utils.constants import ACTION, OBS_STR
        from lerobot.utils.feature_utils import build_dataset_frame

        full_action = {
            f"{name}.pos": float(effective_dispatched_target[name])
            for name in ALL_JOINT_NAMES
        }
        observation_frame = build_dataset_frame(
            self.dataset.features, dict(observation.raw_observation), prefix=OBS_STR
        )
        action_frame = build_dataset_frame(
            self.dataset.features, full_action, prefix=ACTION
        )
        self.dataset.add_frame({**observation_frame, **action_frame, "task": self._task})
        frame_index = self._frame_count
        self._frame_count += 1
        camera_sequences = {
            role: frame.delivered_frame_sequence for role, frame in observation.cameras.items()
        }
        sidecar = {
            "type": "dataset_frame",
            "frame_index": frame_index,
            "controller_event_sequence": controller_event_sequence,
            "observation_sequence": observation.sequence,
            "observation_read_complete_monotonic_ns": observation.read_complete_monotonic_ns,
            "camera_sequences": camera_sequences,
            "write_sequence": write_sequence,
            "write_performed": bool(write_keys),
            "write_keys": list(write_keys),
            "send_action_return": dict(send_action_return or {}),
            "effective_action": full_action,
            "measured_joints": dict(observation.joint_positions),
            "measured_tcp_position_m": list(measured_tcp_position_m),
            "decision": _decision_data(decision),
        }
        self._events.append(sidecar)
        if self._pending_marker is not None:
            accepted = decision.accepted and not self._pending_marker["forced"]
            if accepted or self._pending_marker["forced"]:
                target = decision.accepted_achievable_target
                point = CriticalPoint(
                    **self._pending_marker,
                    controller_event_sequence=controller_event_sequence,
                    dataset_frame_index=frame_index,
                    measured_joints=observation.joint_positions,
                    commanded_joints={name: full_action[f"{name}.pos"] for name in ALL_JOINT_NAMES},
                    measured_tcp_position_m=measured_tcp_position_m,
                    accepted_tcp_position_m=target.position_W_m,
                    orientation_mode=target.orientation_mode,
                    camera_sequences=camera_sequences,
                    artifact_hashes=self.artifact_hashes,
                )
                self._critical_points.append(point)
                self._events.append({"type": "critical_point", **point.to_dict()})
                self._pending_marker = None
        return frame_index

    def finish(self) -> EpisodeReference:
        if not self._active:
            raise RuntimeError("no episode is active")
        if self._frame_count == 0:
            raise RuntimeError("cannot save an episode with zero dataset frames")
        self.dataset.save_episode()
        episode_index = getattr(getattr(self.dataset, "meta", None), "total_episodes", None)
        if isinstance(episode_index, int):
            episode_index -= 1
        keyframes = KeyframeSession(
            self._session_id,
            self._task,
            tuple(self._critical_points),
            self.artifact_hashes,
        )
        self.sidecar_directory.mkdir(parents=True, exist_ok=True)
        sidecar_path = self.sidecar_directory / f"{self._session_id}.json"
        payload = {
            "schema_version": 1,
            "session_id": self._session_id,
            "task": self._task,
            "frame_count": self._frame_count,
            "artifact_hashes": dict(self.artifact_hashes),
            "critical_points": [item.to_dict() for item in self._critical_points],
            "keyframe_session_sha256": keyframes.session_sha256,
            "events": self._events,
        }
        sidecar_path.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        reference = EpisodeReference(
            self._session_id,
            episode_index,
            self._frame_count,
            str(sidecar_path),
            keyframes,
        )
        self._active = False
        return reference

    def abort(self, reason: str) -> None:
        if not self._active:
            return
        self.dataset.clear_episode_buffer(delete_images=True)
        self._events.append(
            {"type": "session_abort", "reason": reason, "monotonic_ns": time.monotonic_ns()}
        )
        self._active = False
