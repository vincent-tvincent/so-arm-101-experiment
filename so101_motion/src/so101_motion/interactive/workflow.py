"""Backend-neutral critical-point, generation, and candidate-selection state."""

from __future__ import annotations

import uuid
from typing import Mapping

from ..models import ALL_JOINT_NAMES, MotionLimits
from .generation import GenerationGrid, TrajectoryBundle, TrajectoryGenerator
from .models import InteractiveTarget
from .recording import CriticalPoint, KeyframeSession


class SessionWorkflow:
    def __init__(
        self,
        *,
        task: str = "interactive SO-101 demonstration",
        limits: MotionLimits | None = None,
        artifact_hashes: Mapping[str, str] | None = None,
    ) -> None:
        self.task = task
        self.session_id = uuid.uuid4().hex
        self.artifact_hashes = dict(artifact_hashes or {})
        self.generator = TrajectoryGenerator(limits or MotionLimits())
        self.critical_points: list[CriticalPoint] = []
        self.bundle: TrajectoryBundle | None = None
        self.selected_candidate_index = 0
        self.status_message = "Recording critical points"

    def mark(
        self,
        *,
        controller_event_sequence: int,
        measured_joints: Mapping[str, float],
        effective_target: Mapping[str, float],
        measured_tcp_position_m: tuple[float, float, float],
        accepted_target: InteractiveTarget,
        semantic_kind: str = "transit",
        exactness: str = "HARD",
    ) -> CriticalPoint:
        point = CriticalPoint(
            id=uuid.uuid4().hex,
            controller_event_sequence=controller_event_sequence,
            dataset_frame_index=None,
            semantic_kind=semantic_kind,
            exactness=exactness,
            position_tolerance_m=0.002,
            orientation_tolerance_rad=0.05,
            jaw_tolerance_units=2.0,
            measured_joints={name: float(measured_joints[name]) for name in ALL_JOINT_NAMES},
            commanded_joints={name: float(effective_target[name]) for name in ALL_JOINT_NAMES},
            measured_tcp_position_m=measured_tcp_position_m,
            accepted_tcp_position_m=accepted_target.position_W_m,
            orientation_mode=accepted_target.orientation_mode,
            camera_sequences={},
            artifact_hashes=self.artifact_hashes,
        )
        self.critical_points.append(point)
        self.bundle = None
        self.status_message = f"Critical point {len(self.critical_points)} recorded"
        return point

    def remove_latest(self) -> bool:
        if not self.critical_points:
            self.status_message = "No critical point to remove"
            return False
        self.critical_points.pop()
        self.bundle = None
        self.status_message = f"Removed point; {len(self.critical_points)} remain"
        return True

    def keyframe_session(self) -> KeyframeSession:
        return KeyframeSession(
            self.session_id,
            self.task,
            tuple(self.critical_points),
            self.artifact_hashes,
        )

    def generate(self, grid: GenerationGrid | None = None) -> TrajectoryBundle:
        self.bundle = self.generator.generate(self.keyframe_session(), grid)
        self.selected_candidate_index = 0
        self.status_message = (
            f"Generated {self.bundle.counters['accepted']} accepted candidates "
            f"({self.bundle.status})"
        )
        return self.bundle

    @property
    def accepted_candidates(self):
        if self.bundle is None:
            return ()
        return tuple(item for item in self.bundle.candidates if item.state == "accepted")

    @property
    def selected_candidate(self):
        accepted = self.accepted_candidates
        if not accepted:
            return None
        self.selected_candidate_index %= len(accepted)
        return accepted[self.selected_candidate_index]

    def select(self, direction: int) -> None:
        accepted = self.accepted_candidates
        if not accepted:
            self.status_message = "No accepted trajectory candidate"
            return
        self.selected_candidate_index = (self.selected_candidate_index + direction) % len(accepted)
        self.status_message = f"Selected {accepted[self.selected_candidate_index].candidate_id}"

    def discard(self) -> None:
        self.session_id = uuid.uuid4().hex
        self.critical_points.clear()
        self.bundle = None
        self.selected_candidate_index = 0
        self.status_message = "Episode discarded; recording restarted"

    def snapshot(self) -> dict[str, object]:
        selected = self.selected_candidate
        return {
            "session_id": self.session_id,
            "critical_point_count": len(self.critical_points),
            "bundle_status": None if self.bundle is None else self.bundle.status,
            "candidate_count": len(self.accepted_candidates),
            "selected_candidate_id": None if selected is None else selected.candidate_id,
            "status_message": self.status_message,
        }
