"""Transactional live setpoint limiting for coordinated arm and jaw motion."""

from __future__ import annotations

import math
from dataclasses import dataclass
from types import MappingProxyType
from typing import Mapping, Sequence


def _finite(value: object, name: str) -> float:
    result = float(value)
    if isinstance(value, bool) or not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _positive(value: object, name: str) -> float:
    result = _finite(value, name)
    if result <= 0.0:
        raise ValueError(f"{name} must be positive")
    return result


@dataclass(frozen=True, slots=True)
class JointChordLimitResult:
    progress: float
    joint_positions: Mapping[str, float]
    joint_velocities: Mapping[str, float]
    limited: bool
    feasible: bool
    message: str = ""

    def __post_init__(self) -> None:
        progress = _finite(self.progress, "progress")
        if not 0.0 <= progress <= 1.0:
            raise ValueError("progress must be within [0, 1]")
        object.__setattr__(self, "progress", progress)
        object.__setattr__(
            self,
            "joint_positions",
            MappingProxyType(
                {
                    str(name): _finite(value, f"joint_positions.{name}")
                    for name, value in self.joint_positions.items()
                }
            ),
        )
        object.__setattr__(
            self,
            "joint_velocities",
            MappingProxyType(
                {
                    str(name): _finite(value, f"joint_velocities.{name}")
                    for name, value in self.joint_velocities.items()
                }
            ),
        )


class JointChordLimiter:
    """Limit one synchronized joint chord with one scalar progress value.

    A single scalar keeps every joint on the solved chord.  This avoids the
    orientation drift caused by independently clamping joint components.  The
    caller should re-solve its Cartesian/semantic target at the returned
    progress before dispatch, then call :meth:`commit` only after acceptance.
    """

    def __init__(
        self,
        joint_names: Sequence[str],
        *,
        max_speed: float | Mapping[str, float],
        max_acceleration: float | Mapping[str, float],
    ) -> None:
        self.joint_names = tuple(joint_names)
        if not self.joint_names or len(set(self.joint_names)) != len(self.joint_names):
            raise ValueError("joint_names must be non-empty and unique")
        self.max_speed = self._limits(max_speed, "max_speed")
        self.max_acceleration = self._limits(max_acceleration, "max_acceleration")
        self._committed_velocity = {name: 0.0 for name in self.joint_names}

    def _limits(
        self, values: float | Mapping[str, float], name: str
    ) -> Mapping[str, float]:
        if isinstance(values, Mapping):
            missing = sorted(set(self.joint_names) - set(values))
            extra = sorted(set(values) - set(self.joint_names))
            if missing or extra:
                raise ValueError(f"{name} has missing={missing}, unexpected={extra}")
            return MappingProxyType(
                {
                    joint_name: _positive(values[joint_name], f"{name}.{joint_name}")
                    for joint_name in self.joint_names
                }
            )
        scalar = _positive(values, name)
        return MappingProxyType({joint_name: scalar for joint_name in self.joint_names})

    @property
    def committed_velocity(self) -> Mapping[str, float]:
        return MappingProxyType(dict(self._committed_velocity))

    def reset(self) -> None:
        self._committed_velocity = {name: 0.0 for name in self.joint_names}

    def brake(self, *, dt_s: float) -> Mapping[str, float]:
        """Advance the virtual velocity state toward rest without a position write.

        The arm is driven with position setpoints, but the limiter remembers the
        velocity of the last accepted chord so it can constrain acceleration on
        the next chord.  A held-position tick must therefore also age that
        virtual velocity.  Otherwise the remembered velocity persists forever
        and every later command in the opposite direction is rejected.
        """

        dt = _positive(dt_s, "dt_s")
        braked: dict[str, float] = {}
        for name in self.joint_names:
            velocity = self._committed_velocity[name]
            maximum_change = self.max_acceleration[name] * dt
            if abs(velocity) <= maximum_change:
                braked[name] = 0.0
            else:
                braked[name] = velocity - math.copysign(maximum_change, velocity)
        self._committed_velocity = braked
        return MappingProxyType(dict(braked))

    def _pose(self, values: Mapping[str, float], name: str) -> dict[str, float]:
        missing = sorted(set(self.joint_names) - set(values))
        extra = sorted(set(values) - set(self.joint_names))
        if missing or extra:
            raise ValueError(f"{name} has missing={missing}, unexpected={extra}")
        return {
            joint_name: _finite(values[joint_name], f"{name}.{joint_name}")
            for joint_name in self.joint_names
        }

    def propose(
        self,
        start: Mapping[str, float],
        target: Mapping[str, float],
        *,
        dt_s: float,
    ) -> JointChordLimitResult:
        dt = _positive(dt_s, "dt_s")
        start_pose = self._pose(start, "start")
        target_pose = self._pose(target, "target")
        lower_progress = 0.0
        upper_progress = 1.0

        for name in self.joint_names:
            delta = target_pose[name] - start_pose[name]
            coefficient = delta / dt
            previous_velocity = self._committed_velocity[name]
            acceleration_delta = self.max_acceleration[name] * dt
            velocity_lower = max(
                -self.max_speed[name], previous_velocity - acceleration_delta
            )
            velocity_upper = min(
                self.max_speed[name], previous_velocity + acceleration_delta
            )
            if abs(coefficient) <= 1e-15:
                if not velocity_lower - 1e-12 <= 0.0 <= velocity_upper + 1e-12:
                    return JointChordLimitResult(
                        progress=0.0,
                        joint_positions=start_pose,
                        joint_velocities={name: 0.0 for name in self.joint_names},
                        limited=True,
                        feasible=False,
                        message=(
                            f"{name} cannot decelerate to zero while preserving "
                            "the requested joint chord"
                        ),
                    )
                continue
            first = velocity_lower / coefficient
            second = velocity_upper / coefficient
            lower_progress = max(lower_progress, min(first, second))
            upper_progress = min(upper_progress, max(first, second))

        lower_progress = max(0.0, lower_progress)
        upper_progress = min(1.0, upper_progress)
        if upper_progress + 1e-12 < lower_progress:
            return JointChordLimitResult(
                progress=0.0,
                joint_positions=start_pose,
                joint_velocities={name: 0.0 for name in self.joint_names},
                limited=True,
                feasible=False,
                message="no common progress satisfies every speed/acceleration limit",
            )

        progress = max(0.0, upper_progress)
        positions = {
            name: start_pose[name] + progress * (target_pose[name] - start_pose[name])
            for name in self.joint_names
        }
        velocities = {
            name: (positions[name] - start_pose[name]) / dt for name in self.joint_names
        }
        return JointChordLimitResult(
            progress=progress,
            joint_positions=positions,
            joint_velocities=velocities,
            limited=progress < 1.0 - 1e-12,
            feasible=True,
        )

    def commit(self, proposal: JointChordLimitResult) -> None:
        if not proposal.feasible:
            raise ValueError("cannot commit an infeasible proposal")
        if set(proposal.joint_velocities) != set(self.joint_names):
            raise ValueError("proposal joint names do not match this limiter")
        self._committed_velocity = {
            name: float(proposal.joint_velocities[name]) for name in self.joint_names
        }


@dataclass(frozen=True, slots=True)
class JawLimitResult:
    desired_position: float
    commanded_position: float
    commanded_velocity_units_s: float
    limited: bool


class JawTargetIntegrator:
    """Elapsed-time jaw accumulator with transactional commit semantics."""

    def __init__(
        self,
        *,
        open_endpoint_units: float,
        close_endpoint_units: float,
        max_speed_units_s: float,
        max_acceleration_units_s2: float,
        initial_position: float,
    ) -> None:
        self.open_endpoint_units = _finite(open_endpoint_units, "open_endpoint_units")
        self.close_endpoint_units = _finite(close_endpoint_units, "close_endpoint_units")
        if math.isclose(self.open_endpoint_units, self.close_endpoint_units, abs_tol=1e-12):
            raise ValueError("jaw endpoints must be different")
        lower = min(self.open_endpoint_units, self.close_endpoint_units)
        upper = max(self.open_endpoint_units, self.close_endpoint_units)
        if lower < 0.0 or upper > 100.0:
            raise ValueError("jaw endpoints must be within [0, 100]")
        self.max_speed_units_s = _positive(max_speed_units_s, "max_speed_units_s")
        self.max_acceleration_units_s2 = _positive(
            max_acceleration_units_s2, "max_acceleration_units_s2"
        )
        initial = _finite(initial_position, "initial_position")
        if not lower <= initial <= upper:
            raise ValueError("initial_position must be within the jaw endpoints")
        self._accepted_position = initial
        self._commanded_velocity = 0.0

    @property
    def accepted_position(self) -> float:
        return self._accepted_position

    @property
    def close_sign(self) -> int:
        return 1 if self.close_endpoint_units > self.open_endpoint_units else -1

    def propose(
        self,
        *,
        close_velocity_units_s: float,
        dt_s: float,
    ) -> JawLimitResult:
        dt = _positive(dt_s, "dt_s")
        requested_close_velocity = _finite(
            close_velocity_units_s, "close_velocity_units_s"
        )
        requested_close_velocity = max(
            -self.max_speed_units_s,
            min(self.max_speed_units_s, requested_close_velocity),
        )
        target_velocity = self.close_sign * requested_close_velocity
        max_velocity_change = self.max_acceleration_units_s2 * dt
        commanded_velocity = max(
            self._commanded_velocity - max_velocity_change,
            min(self._commanded_velocity + max_velocity_change, target_velocity),
        )
        desired = self._accepted_position + target_velocity * dt
        commanded = self._accepted_position + commanded_velocity * dt
        lower = min(self.open_endpoint_units, self.close_endpoint_units)
        upper = max(self.open_endpoint_units, self.close_endpoint_units)
        desired = max(lower, min(upper, desired))
        commanded = max(lower, min(upper, commanded))
        if math.isclose(commanded, lower, abs_tol=1e-12) and commanded_velocity < 0.0:
            commanded_velocity = 0.0
        if math.isclose(commanded, upper, abs_tol=1e-12) and commanded_velocity > 0.0:
            commanded_velocity = 0.0
        return JawLimitResult(
            desired_position=desired,
            commanded_position=commanded,
            commanded_velocity_units_s=commanded_velocity,
            limited=not math.isclose(commanded, desired, abs_tol=1e-12),
        )

    def commit(self, proposal: JawLimitResult) -> None:
        self._accepted_position = _finite(proposal.commanded_position, "commanded_position")
        self._commanded_velocity = _finite(
            proposal.commanded_velocity_units_s, "commanded_velocity_units_s"
        )

    def reset(self, measured_position: float) -> None:
        lower = min(self.open_endpoint_units, self.close_endpoint_units)
        upper = max(self.open_endpoint_units, self.close_endpoint_units)
        position = _finite(measured_position, "measured_position")
        if not lower <= position <= upper:
            raise ValueError("measured_position must be within the jaw endpoints")
        self._accepted_position = position
        self._commanded_velocity = 0.0
