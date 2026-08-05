"""Persistent MuJoCo session for interactive sparse setpoint dispatch."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Mapping

from ..models import ALL_JOINT_NAMES
from .motion_lease import MotionLease


class PersistentMuJoCoSession:
    """Own one MuJoCo model/data pair across many interactive control ticks."""

    def __init__(
        self,
        scene_path: str | Path,
        *,
        control_rate_hz: float = 30.0,
        motion_lease: MotionLease | None = None,
        mujoco_module: Any | None = None,
    ) -> None:
        self.scene_path = Path(scene_path).expanduser().resolve()
        if not self.scene_path.is_file():
            raise FileNotFoundError(f"MuJoCo scene not found: {self.scene_path}")
        if not math.isfinite(float(control_rate_hz)) or control_rate_hz <= 0.0:
            raise ValueError("control_rate_hz must be positive and finite")
        self.control_rate_hz = float(control_rate_hz)
        self.motion_lease = motion_lease or MotionLease()
        self._mujoco = mujoco_module
        self.model = None
        self.data = None
        self._actuator_ids: dict[str, int] = {}
        self._viewer = None
        self._renderer = None
        self._renderer_size: tuple[int, int] | None = None

    @property
    def connected(self) -> bool:
        return self.model is not None and self.data is not None

    def connect(self, *, viewer: bool = False) -> None:
        if self.connected:
            return
        if self._mujoco is None:
            import mujoco

            self._mujoco = mujoco
        self.model = self._mujoco.MjModel.from_xml_path(str(self.scene_path))
        self.data = self._mujoco.MjData(self.model)
        for name in ALL_JOINT_NAMES:
            actuator_id = int(
                self._mujoco.mj_name2id(
                    self.model,
                    self._mujoco.mjtObj.mjOBJ_ACTUATOR,
                    name,
                )
            )
            if actuator_id < 0:
                self.close()
                raise ValueError(f"MuJoCo model has no actuator named {name!r}")
            self._actuator_ids[name] = actuator_id
        if viewer:
            import mujoco.viewer

            self._viewer = mujoco.viewer.launch_passive(self.model, self.data)

    def _require_connected(self) -> None:
        if not self.connected:
            raise RuntimeError("MuJoCo session is not connected")

    def _feature_to_ctrl(self, name: str, value: float) -> tuple[int, float]:
        self._require_connected()
        if not name.endswith(".pos"):
            raise ValueError(f"unsupported action feature {name!r}")
        joint_name = name[:-4]
        if joint_name not in self._actuator_ids:
            raise ValueError(f"unknown SO-101 joint feature {name!r}")
        numeric = float(value)
        if not math.isfinite(numeric):
            raise ValueError(f"{name} must be finite")
        actuator_id = self._actuator_ids[joint_name]
        lower, upper = (
            float(item) for item in self.model.actuator_ctrlrange[actuator_id]
        )
        if joint_name == "gripper":
            if not 0.0 <= numeric <= 100.0:
                raise ValueError("gripper.pos must be within [0, 100]")
            ctrl = lower + (numeric / 100.0) * (upper - lower)
        else:
            ctrl = math.radians(numeric)
            if ctrl < lower - 1e-9 or ctrl > upper + 1e-9:
                raise ValueError(
                    f"{name}={numeric:.3f} deg is outside MuJoCo actuator range "
                    f"[{math.degrees(lower):.3f}, {math.degrees(upper):.3f}] deg"
                )
        return actuator_id, ctrl

    def reset_to_pose(self, positions: Mapping[str, float]) -> None:
        """Set initial simulation state once; this is not trajectory execution."""

        self._require_connected()
        missing = sorted(set(ALL_JOINT_NAMES) - set(positions))
        extra = sorted(set(positions) - set(ALL_JOINT_NAMES))
        if missing or extra:
            raise ValueError(f"positions has missing={missing}, unexpected={extra}")
        for joint_name in ALL_JOINT_NAMES:
            actuator_id, ctrl = self._feature_to_ctrl(
                f"{joint_name}.pos", float(positions[joint_name])
            )
            self.data.ctrl[actuator_id] = ctrl
            joint_id = int(self.model.actuator_trnid[actuator_id][0])
            qpos_address = int(self.model.jnt_qposadr[joint_id])
            dof_address = int(self.model.jnt_dofadr[joint_id])
            self.data.qpos[qpos_address] = ctrl
            self.data.qvel[dof_address] = 0.0
        self._mujoco.mj_forward(self.model, self.data)
        if self._viewer is not None:
            self._viewer.sync()

    def observe_joint_positions(self) -> dict[str, float]:
        self._require_connected()
        result: dict[str, float] = {}
        for joint_name, actuator_id in self._actuator_ids.items():
            joint_id = int(self.model.actuator_trnid[actuator_id][0])
            qpos_address = int(self.model.jnt_qposadr[joint_id])
            qpos = float(self.data.qpos[qpos_address])
            if joint_name == "gripper":
                lower, upper = (
                    float(item)
                    for item in self.model.actuator_ctrlrange[actuator_id]
                )
                result[joint_name] = (
                    100.0 * (qpos - lower) / (upper - lower)
                    if upper > lower
                    else 0.0
                )
            else:
                result[joint_name] = math.degrees(qpos)
        return result

    def dispatch_sparse(
        self,
        action: Mapping[str, float],
        *,
        owner: str,
        motion_lease_epoch: int,
    ) -> dict[str, float]:
        """Apply one validated sparse action and advance one control period."""

        self._require_connected()
        self.motion_lease.require(owner=owner, epoch=motion_lease_epoch)
        converted: list[tuple[str, float, int, float]] = []
        for feature_name, target in action.items():
            actuator_id, ctrl = self._feature_to_ctrl(feature_name, target)
            converted.append((feature_name, float(target), actuator_id, ctrl))
        self.motion_lease.require(owner=owner, epoch=motion_lease_epoch)
        for _, _, actuator_id, ctrl in converted:
            self.data.ctrl[actuator_id] = ctrl

        target_sim_time = float(self.data.time) + 1.0 / self.control_rate_hz
        while float(self.data.time) + 1e-12 < target_sim_time:
            self._mujoco.mj_step(self.model, self.data)
        if self._viewer is not None:
            if not self._viewer.is_running():
                raise RuntimeError("MuJoCo viewer closed")
            self._viewer.sync()
        return {feature_name: target for feature_name, target, _, _ in converted}

    def render_rgb(self, *, width: int = 640, height: int = 480):
        """Render the stock MuJoCo view for UI feedback.

        This is a model viewport, not a calibrated global or wrist camera.
        """

        self._require_connected()
        if isinstance(width, bool) or isinstance(height, bool) or width < 1 or height < 1:
            raise ValueError("render dimensions must be positive integers")
        if self._renderer is None:
            self._renderer = self._mujoco.Renderer(
                self.model, width=int(width), height=int(height)
            )
            self._renderer_size = (int(width), int(height))
        elif self._renderer_size != (int(width), int(height)):
            self._renderer.close()
            self._renderer = self._mujoco.Renderer(
                self.model, width=int(width), height=int(height)
            )
            self._renderer_size = (int(width), int(height))
        self._renderer.update_scene(self.data)
        return self._renderer.render().copy()

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
            self._renderer_size = None
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None
        self._actuator_ids.clear()
        self.data = None
        self.model = None

    def __enter__(self) -> "PersistentMuJoCoSession":
        self.connect()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
