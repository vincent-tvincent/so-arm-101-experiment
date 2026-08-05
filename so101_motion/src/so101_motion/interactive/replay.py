"""Individually guarded simulation and executor-backed physical replay."""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Callable, Mapping

from ..models import ALL_JOINT_NAMES, MotionPlan
from .generation import TrajectoryBundle, TrajectoryCandidate, TrajectoryEvaluationLedger
from .hardware_io import HardwareIOExecutor
from .mujoco_session import PersistentMuJoCoSession


@dataclass(frozen=True, slots=True)
class ReplayEligibility:
    eligible: bool
    backend: str
    message: str


@dataclass(frozen=True, slots=True)
class ReplayReport:
    backend: str
    candidate_id: str
    success: bool
    samples_executed: int
    started_monotonic_ns: int
    completed_monotonic_ns: int
    message: str
    maximum_tracking_error: float | None = None


class ReplayCoordinator:
    def __init__(
        self,
        *,
        simulation: PersistentMuJoCoSession | None = None,
        hardware: HardwareIOExecutor | None = None,
        ledger: TrajectoryEvaluationLedger | None = None,
        start_tolerance: float = 1.0,
    ) -> None:
        self.simulation = simulation
        self.hardware = hardware
        self.ledger = ledger
        self.start_tolerance = float(start_tolerance)

    @staticmethod
    def _candidate(bundle: TrajectoryBundle, candidate_id: str) -> TrajectoryCandidate:
        try:
            candidate = next(item for item in bundle.candidates if item.candidate_id == candidate_id)
        except StopIteration as exc:
            raise ValueError("candidate is not present in the bundle") from exc
        if candidate.state != "accepted" or candidate.plan is None:
            raise ValueError("only accepted candidates can be replayed")
        return candidate

    def preflight(
        self,
        bundle: TrajectoryBundle,
        candidate_id: str,
        *,
        backend: str,
        measured_start: Mapping[str, float] | None = None,
        required_artifact_hashes: Mapping[str, str] | None = None,
        simulation_passed: bool = False,
        physical_safe: bool = False,
    ) -> ReplayEligibility:
        candidate = self._candidate(bundle, candidate_id)
        plan = candidate.plan
        assert plan is not None
        if backend not in {"simulation", "physical"}:
            return ReplayEligibility(False, backend, "unknown replay backend")
        if required_artifact_hashes is not None and any(
            bundle.artifact_hashes.get(name) != digest
            for name, digest in required_artifact_hashes.items()
        ):
            return ReplayEligibility(False, backend, "artifact hashes do not match")
        if measured_start is not None:
            expected = plan.samples[0].to_lerobot_action()
            errors = {
                name: abs(float(measured_start[name]) - expected[f"{name}.pos"])
                for name in ALL_JOINT_NAMES
            }
            if max(errors.values(), default=0.0) > self.start_tolerance:
                return ReplayEligibility(False, backend, f"start pose mismatch: {errors}")
        if backend == "physical":
            if self.hardware is None or not self.hardware.connected:
                return ReplayEligibility(False, backend, "physical executor is not connected")
            if not simulation_passed:
                return ReplayEligibility(False, backend, "simulation preflight has not passed")
            if not physical_safe:
                return ReplayEligibility(False, backend, "candidate is not approved physical-safe")
        elif self.simulation is None or not self.simulation.connected:
            return ReplayEligibility(False, backend, "simulation session is not connected")
        return ReplayEligibility(True, backend, "preflight passed")

    def replay_simulation(
        self,
        bundle: TrajectoryBundle,
        candidate_id: str,
        *,
        real_time: bool = True,
        reset_to_start: bool = True,
    ) -> ReplayReport:
        candidate = self._candidate(bundle, candidate_id)
        plan = candidate.plan
        assert plan is not None
        eligibility = self.preflight(bundle, candidate_id, backend="simulation")
        if not eligibility.eligible:
            raise RuntimeError(eligibility.message)
        assert self.simulation is not None
        if reset_to_start:
            start = {
                **dict(plan.samples[0].joint_positions_deg),
                "gripper": plan.samples[0].gripper_position,
            }
            self.simulation.reset_to_pose(start)
        lease = self.simulation.motion_lease.acquire("candidate_replay")
        started = time.monotonic_ns()
        executed = 0
        previous: dict[str, float] = {}
        try:
            wall_start = time.monotonic()
            for sample in plan.samples:
                action = sample.to_lerobot_action()
                sparse = {
                    name: value
                    for name, value in action.items()
                    if name not in previous or not math.isclose(previous[name], value, abs_tol=1e-12)
                }
                self.simulation.dispatch_sparse(
                    sparse,
                    owner="candidate_replay",
                    motion_lease_epoch=lease.epoch,
                )
                previous.update(action)
                executed += 1
                if real_time:
                    deadline = wall_start + sample.time_from_start_s
                    remaining = deadline - time.monotonic()
                    if remaining > 0:
                        time.sleep(remaining)
            measured = self.simulation.observe_joint_positions()
            final = plan.final_sample.to_lerobot_action()
            maximum_error = max(
                abs(measured[name] - final[f"{name}.pos"]) for name in ALL_JOINT_NAMES
            )
            report = ReplayReport(
                "simulation", candidate_id, True, executed, started, time.monotonic_ns(),
                "simulation replay completed", maximum_error,
            )
        except Exception as exc:
            report = ReplayReport(
                "simulation", candidate_id, False, executed, started, time.monotonic_ns(),
                f"{type(exc).__name__}: {exc}", None,
            )
        finally:
            self.simulation.motion_lease.invalidate_and_release()
        if self.ledger is not None:
            self.ledger.append(
                bundle, candidate_id, backend="simulation",
                verdict="PASS" if report.success else "FAIL",
                details={"message": report.message, "samples_executed": report.samples_executed},
            )
        return report

    def replay_hardware(
        self,
        bundle: TrajectoryBundle,
        candidate_id: str,
        *,
        typed_confirmation: str,
        simulation_passed: bool,
        physical_safe: bool,
        required_artifact_hashes: Mapping[str, str],
        abort_check: Callable[[], bool] | None = None,
    ) -> ReplayReport:
        expected_confirmation = f"REPLAY {candidate_id}"
        if typed_confirmation != expected_confirmation:
            raise PermissionError(f"type exactly {expected_confirmation!r} to replay physical hardware")
        candidate = self._candidate(bundle, candidate_id)
        plan = candidate.plan
        assert plan is not None and self.hardware is not None
        initial = self.hardware.submit_observation(priority=0).result(timeout=2.0)
        eligibility = self.preflight(
            bundle,
            candidate_id,
            backend="physical",
            measured_start=initial.joint_positions,
            required_artifact_hashes=required_artifact_hashes,
            simulation_passed=simulation_passed,
            physical_safe=physical_safe,
        )
        if not eligibility.eligible:
            raise RuntimeError(eligibility.message)
        epoch = self.hardware.acquire_motion("candidate_replay")
        started = time.monotonic_ns()
        executed = 0
        previous = {
            f"{name}.pos": float(initial.joint_positions[name]) for name in ALL_JOINT_NAMES
        }
        try:
            wall_start = time.monotonic()
            for sample in plan.samples:
                if abort_check is not None and abort_check():
                    raise RuntimeError("physical replay aborted by operator/freshness watchdog")
                deadline = wall_start + sample.time_from_start_s
                remaining = deadline - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                action = sample.to_lerobot_action()
                sparse = {
                    name: value
                    for name, value in action.items()
                    if not math.isclose(previous[name], value, abs_tol=1e-12)
                }
                if sparse:
                    dispatch = self.hardware.submit_sparse_dispatch(
                        sparse,
                        owner="candidate_replay",
                        motion_lease_epoch=epoch,
                        priority=5,
                        deadline_monotonic_ns=time.monotonic_ns() + int(0.2e9),
                    ).result(timeout=0.25)
                    if dict(dispatch.effective_return) != sparse:
                        raise RuntimeError("LeRobot altered a replay setpoint")
                    previous.update(dispatch.effective_return)
                executed += 1
            final_observation = self.hardware.submit_observation(priority=0).result(timeout=2.0)
            final = plan.final_sample.to_lerobot_action()
            maximum_error = max(
                abs(final_observation.joint_positions[name] - final[f"{name}.pos"])
                for name in ALL_JOINT_NAMES
            )
            report = ReplayReport(
                "physical", candidate_id, True, executed, started, time.monotonic_ns(),
                "physical replay completed", maximum_error,
            )
        except Exception as exc:
            report = ReplayReport(
                "physical", candidate_id, False, executed, started, time.monotonic_ns(),
                f"{type(exc).__name__}: {exc}", None,
            )
        finally:
            self.hardware.invalidate_motion_epoch_and_purge()
        if self.ledger is not None:
            self.ledger.append(
                bundle, candidate_id, backend="physical",
                verdict="PASS" if report.success else "FAIL",
                details={"message": report.message, "samples_executed": report.samples_executed},
            )
        return report
