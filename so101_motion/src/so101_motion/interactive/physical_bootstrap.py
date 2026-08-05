"""Live camera assignment and physical-runtime lifecycle supervision."""

from __future__ import annotations

import asyncio
import threading
from typing import Awaitable, Callable, Mapping

from .telemetry import DISPLAY_NAMES


class PhysicalRuntimeBootstrap:
    """Keep camera assignment available around a replaceable physical runtime."""

    def __init__(
        self,
        *,
        camera_catalog: tuple[Mapping[str, object], ...],
        camera_resolution_options: tuple[Mapping[str, object], ...],
        runtime_factory: Callable[[Mapping[str, str], Mapping[str, str]], object],
        default_selection: Mapping[str, str] | None = None,
        default_resolution_selection: Mapping[str, str] | None = None,
    ) -> None:
        if not camera_catalog:
            raise ValueError("camera_catalog cannot be empty")
        self.camera_catalog = tuple(dict(item) for item in camera_catalog)
        self._catalog_by_key = {
            str(item["key"]): dict(item) for item in self.camera_catalog
        }
        if len(self._catalog_by_key) != len(self.camera_catalog):
            raise ValueError("camera catalog keys must be unique")
        if not camera_resolution_options:
            raise ValueError("camera_resolution_options cannot be empty")
        self.camera_resolution_options = tuple(
            dict(item) for item in camera_resolution_options
        )
        self._resolution_by_key = {
            str(item["key"]): dict(item)
            for item in self.camera_resolution_options
        }
        if len(self._resolution_by_key) != len(self.camera_resolution_options):
            raise ValueError("camera resolution keys must be unique")
        self._runtime_factory = runtime_factory
        self._selection = dict(default_selection or {})
        self._resolution_selection = dict(default_resolution_selection or {})
        self._active_selection: dict[str, str] = {}
        self._active_resolution_selection: dict[str, str] = {}
        self._pending_configuration: (
            tuple[dict[str, str], dict[str, str]] | None
        ) = None
        self._delegate = None
        self._control_client_id: str | None = None
        self._connecting = False
        self._running = True
        self._lock = threading.RLock()
        self._last_decision: dict[str, object] = {
            "accepted": False,
            "reason_code": "CAMERA_SELECTION_REQUIRED",
            "message": "Select two cameras, then connect the follower.",
        }

    @property
    def control_client_id(self) -> str | None:
        return self._control_client_id

    def register_client(self, client_id: str) -> str:
        with self._lock:
            if self._control_client_id is None:
                self._control_client_id = client_id
                if self._delegate is not None:
                    self._delegate.register_client(client_id)
                return "control"
            return "observer"

    def release_client(self, client_id: str) -> None:
        with self._lock:
            if client_id != self._control_client_id:
                return
            if self._delegate is not None:
                self._delegate.release_client(client_id)
            self._control_client_id = None

    def _request_connection(
        self, client_id: str, message: Mapping[str, object]
    ) -> None:
        if client_id != self._control_client_id:
            raise PermissionError("only the control browser can connect hardware")
        selection = {
            "global": str(message.get("global_camera_key", "")),
            "wrist": str(message.get("wrist_camera_key", "")),
        }
        resolutions = {
            role: str(
                message.get(
                    f"{role}_camera_resolution",
                    self._resolution_selection.get(role, ""),
                )
            )
            for role in ("global", "wrist")
        }
        unknown = sorted(set(selection.values()) - set(self._catalog_by_key))
        if unknown or not all(selection.values()):
            self._last_decision = {
                "accepted": False,
                "reason_code": "CAMERA_SELECTION_INVALID",
                "message": f"Unknown camera selection: {unknown}",
            }
            return
        if selection["global"] == selection["wrist"]:
            self._last_decision = {
                "accepted": False,
                "reason_code": "CAMERA_SELECTION_DUPLICATE",
                "message": "Global and wrist panels must use different cameras.",
            }
            return
        unknown_resolutions = sorted(
            set(resolutions.values()) - set(self._resolution_by_key)
        )
        if unknown_resolutions or not all(resolutions.values()):
            self._last_decision = {
                "accepted": False,
                "reason_code": "CAMERA_RESOLUTION_INVALID",
                "message": f"Unknown camera resolution: {unknown_resolutions}",
            }
            return
        with self._lock:
            if self._connecting:
                return
            if (
                self._delegate is not None
                and selection == self._active_selection
                and resolutions == self._active_resolution_selection
            ):
                self._selection = selection
                self._resolution_selection = resolutions
                self._last_decision = {
                    "accepted": True,
                    "reason_code": "CAMERA_ASSIGNMENT_ACTIVE",
                    "message": "Those cameras and resolutions are already active.",
                }
                return
            replacing = self._delegate is not None
            self._selection = selection
            self._resolution_selection = resolutions
            self._pending_configuration = (selection, resolutions)
            self._last_decision = {
                "accepted": True,
                "reason_code": "REASSIGNING_CAMERAS" if replacing else "CONNECTING",
                "message": (
                    "Disarming and reconnecting with the new camera assignments..."
                    if replacing
                    else "Connecting the selected cameras and follower; torque will be turned off."
                ),
            }

    def report_connection_progress(self, message: str) -> None:
        """Publish a non-blocking construction stage while hardware is connecting."""

        with self._lock:
            if not self._connecting:
                return
            self._last_decision = {
                "accepted": True,
                "reason_code": "CONNECTING",
                "message": str(message),
            }

    def handle_control_message(
        self, client_id: str, message: Mapping[str, object]
    ) -> None:
        if message.get("type") == "connect_hardware":
            self._request_connection(client_id, message)
            return
        if message.get("type") == "reconfigure_camera" and self._delegate is not None:
            role = str(message.get("role", ""))
            source_key = str(message.get("camera_key", ""))
            resolution_key = str(message.get("camera_resolution", ""))
            self._delegate.handle_control_message(client_id, message)
            with self._lock:
                self._selection[role] = source_key
                self._resolution_selection[role] = resolution_key
                self._active_selection[role] = source_key
                self._active_resolution_selection[role] = resolution_key
            return
        if self._delegate is not None:
            self._delegate.handle_control_message(client_id, message)
            return
        if message.get("type") in {"heartbeat", "key_state_snapshot"}:
            return
        self._last_decision = {
            "accepted": False,
            "reason_code": "HARDWARE_NOT_CONNECTED",
            "message": "Select cameras and connect the follower before sending controls.",
        }

    def snapshot(self) -> dict[str, object]:
        with self._lock:
            return {
                "type": "session_snapshot",
                "backend": "physical_setup",
                "armed": False,
                "control_client_connected": self._control_client_id is not None,
                "input_fresh": False,
                "profile": "normal",
                "measured_joints": None,
                "measured_xyz_m": None,
                "accepted_xyz_m": None,
                "orientation_mode": None,
                "elevation_deg": None,
                "tool_roll_deg": None,
                "jaw_position": None,
                "active_keys": [],
                "last_decision": dict(self._last_decision),
                "physical_hardware_enabled": False,
                "camera_roles": [],
                "camera_errors": {},
                "camera_catalog": [dict(item) for item in self.camera_catalog],
                "camera_selection": dict(self._selection),
                "camera_resolution_options": [
                    dict(item) for item in self.camera_resolution_options
                ],
                "camera_resolution_selection": dict(self._resolution_selection),
                "camera_assignments": self._assignment_details(
                    self._selection, self._resolution_selection
                ),
                "camera_setup_connecting": self._connecting,
                "servo_health": {
                    name: {"display_name": display_name, "state": "OFFLINE"}
                    for name, display_name in DISPLAY_NAMES.items()
                },
                "workflow": {
                    "critical_point_count": 0,
                    "candidate_count": 0,
                    "selected_candidate_id": None,
                    "status_message": "Waiting for camera selection",
                },
                "simulation_passed_candidates": [],
                "physical_replay_active": False,
                "active_transition": None,
            }

    def _assignment_details(
        self,
        selection: Mapping[str, str],
        resolutions: Mapping[str, str],
    ) -> dict[str, dict[str, object]]:
        assignments: dict[str, dict[str, object]] = {}
        for role, key in selection.items():
            if key not in self._catalog_by_key:
                continue
            details = dict(self._catalog_by_key[key])
            resolution_key = resolutions.get(role)
            if resolution_key in self._resolution_by_key:
                resolution = dict(self._resolution_by_key[resolution_key])
                details["resolution"] = resolution_key
                details["width"] = resolution.get("width")
                details["height"] = resolution.get("height")
            assignments[role] = details
        return assignments

    async def run(
        self, publish: Callable[[dict[str, object]], Awaitable[None]]
    ) -> None:
        delegate_task: asyncio.Task[None] | None = None

        async def stop_delegate(delegate) -> None:
            nonlocal delegate_task
            if delegate is not None:
                await asyncio.to_thread(delegate.close)
            if delegate_task is not None:
                if not delegate_task.done():
                    delegate_task.cancel()
                try:
                    await delegate_task
                except asyncio.CancelledError:
                    pass
                delegate_task = None

        async def publish_if_current(delegate, snapshot: dict[str, object]) -> None:
            with self._lock:
                current = self._delegate is delegate and not self._connecting
            if current:
                await publish(snapshot)

        while self._running:
            with self._lock:
                pending_configuration = self._pending_configuration
                self._pending_configuration = None
                if pending_configuration is not None:
                    self._connecting = True
            if pending_configuration is None:
                with self._lock:
                    delegate = self._delegate
                if delegate is None:
                    await publish(self.snapshot())
                elif delegate_task is not None and delegate_task.done():
                    failure = None
                    try:
                        delegate_task.result()
                    except Exception as exc:
                        failure = exc
                    await asyncio.to_thread(delegate.close)
                    with self._lock:
                        if self._delegate is delegate:
                            self._delegate = None
                            self._active_selection = {}
                            self._active_resolution_selection = {}
                        self._last_decision = {
                            "accepted": False,
                            "reason_code": "PHYSICAL_RUNTIME_STOPPED",
                            "message": (
                                "Physical runtime ended; choose cameras to reconnect."
                                if failure is None
                                else f"{type(failure).__name__}: {failure}"
                            ),
                        }
                    delegate_task = None
                    await publish(self.snapshot())
                await asyncio.sleep(0.1)
                continue

            pending, pending_resolutions = pending_configuration

            with self._lock:
                previous_delegate = self._delegate
                self._delegate = None
            await publish(self.snapshot())
            await stop_delegate(previous_delegate)
            try:
                factory_task = asyncio.create_task(
                    asyncio.to_thread(
                        self._runtime_factory, pending, pending_resolutions
                    )
                )
                while not factory_task.done():
                    await publish(self.snapshot())
                    await asyncio.sleep(0.1)
                delegate = await factory_task
            except Exception as exc:
                with self._lock:
                    self._connecting = False
                    self._active_selection = {}
                    self._active_resolution_selection = {}
                    self._last_decision = {
                        "accepted": False,
                        "reason_code": "HARDWARE_CONNECT_FAILED",
                        "message": f"{type(exc).__name__}: {exc}",
                    }
                continue
            with self._lock:
                self._delegate = delegate
                self._active_selection = dict(pending)
                self._active_resolution_selection = dict(pending_resolutions)
                self._connecting = False
                control_client_id = self._control_client_id
            if control_client_id is not None:
                delegate.register_client(control_client_id)
            await publish(await asyncio.to_thread(delegate.snapshot))
            delegate_task = asyncio.create_task(
                delegate.run(
                    lambda snapshot, active=delegate: publish_if_current(
                        active, snapshot
                    )
                )
            )

        with self._lock:
            delegate = self._delegate
            self._delegate = None
        await stop_delegate(delegate)

    def render_jpeg(
        self,
        role: str | None = None,
        *,
        expected_source: str | None = None,
    ) -> bytes:
        with self._lock:
            delegate = self._delegate
            active_source = self._active_selection.get(str(role))
        if delegate is None:
            raise KeyError(f"camera role {role!r} is unavailable before connection")
        if expected_source is not None and expected_source != active_source:
            raise KeyError(
                f"camera role {role!r} is assigned to {active_source!r}, "
                f"not {expected_source!r}"
            )
        return delegate.render_jpeg(role, expected_source=expected_source)

    def close(self) -> None:
        with self._lock:
            self._running = False
            delegate = self._delegate
        if delegate is not None:
            delegate.close()
