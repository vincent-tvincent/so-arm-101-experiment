"""SO-101 operator-tool and wrist-camera frame mathematics."""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from lerobot.utils.rotation import Rotation


R_GT = np.diag([-1.0, -1.0, 1.0])
WORLD_Z = np.array([0.0, 0.0, 1.0], dtype=float)


def _rotation_matrix(value: Sequence[Sequence[float]], name: str) -> np.ndarray:
    result = np.asarray(value, dtype=float)
    if result.shape != (3, 3) or not np.all(np.isfinite(result)):
        raise ValueError(f"{name} must be a finite 3x3 matrix")
    if not np.allclose(result.T @ result, np.eye(3), atol=1e-7):
        raise ValueError(f"{name} must be orthonormal")
    if not math.isclose(float(np.linalg.det(result)), 1.0, abs_tol=1e-7):
        raise ValueError(f"{name} must be a proper rotation")
    return result


def wrap_angle_rad(value: float) -> float:
    if not math.isfinite(float(value)):
        raise ValueError("angle must be finite")
    return (float(value) + math.pi) % (2.0 * math.pi) - math.pi


def rotation_to_quaternion_xyzw(rotation: Sequence[Sequence[float]]) -> tuple[float, ...]:
    matrix = _rotation_matrix(rotation, "rotation")
    return tuple(float(value) for value in Rotation.from_matrix(matrix).as_quat())


def quaternion_xyzw_to_rotation(quaternion: Sequence[float]) -> np.ndarray:
    values = np.asarray(quaternion, dtype=float)
    if values.shape != (4,) or not np.all(np.isfinite(values)):
        raise ValueError("quaternion must contain four finite values")
    norm = float(np.linalg.norm(values))
    if norm <= 1e-12:
        raise ValueError("quaternion cannot be zero")
    return np.asarray(Rotation.from_quat(values / norm).as_matrix(), dtype=float)


def tool_to_gripper_rotation(tool_rotation_WT: Sequence[Sequence[float]]) -> np.ndarray:
    """Convert the operator tool frame into official ``gripper_frame_link``."""

    return _rotation_matrix(tool_rotation_WT, "tool_rotation_WT") @ R_GT.T


def gripper_to_tool_rotation(gripper_rotation_WG: Sequence[Sequence[float]]) -> np.ndarray:
    """Convert official ``gripper_frame_link`` orientation into tool axes."""

    return _rotation_matrix(gripper_rotation_WG, "gripper_rotation_WG") @ R_GT


def _zero_roll_axis(tool_z_W: np.ndarray, preferred_axis_W: np.ndarray | None) -> np.ndarray:
    references: list[np.ndarray] = []
    if preferred_axis_W is not None:
        preferred = np.asarray(preferred_axis_W, dtype=float)
        if preferred.shape != (3,) or not np.all(np.isfinite(preferred)):
            raise ValueError("preferred_zero_roll_axis_W must be a finite vector3")
        references.append(preferred)
    references.extend(
        [
            np.array([1.0, 0.0, 0.0]),
            np.array([0.0, 1.0, 0.0]),
            np.array([0.0, 0.0, 1.0]),
        ]
    )
    for reference in references:
        projected = reference - float(np.dot(reference, tool_z_W)) * tool_z_W
        norm = float(np.linalg.norm(projected))
        if norm > 1e-8:
            return projected / norm
    raise ValueError("could not construct a zero-roll axis")


def _rotate_about_axis(vector: np.ndarray, axis: np.ndarray, angle_rad: float) -> np.ndarray:
    cosine = math.cos(angle_rad)
    sine = math.sin(angle_rad)
    return (
        vector * cosine
        + np.cross(axis, vector) * sine
        + axis * float(np.dot(axis, vector)) * (1.0 - cosine)
    )


def tool_rotation_from_semantic(
    elevation_rad: float,
    tool_roll_rad: float,
    free_azimuth_rad: float,
    *,
    preferred_zero_roll_axis_W: Sequence[float] | None = None,
) -> np.ndarray:
    """Build ``R_WT`` from elevation, roll, and the solver-selected azimuth."""

    values = (elevation_rad, tool_roll_rad, free_azimuth_rad)
    if not all(math.isfinite(float(value)) for value in values):
        raise ValueError("semantic orientation values must be finite")
    if not -math.pi / 2.0 - 1e-9 <= elevation_rad <= math.pi / 2.0 + 1e-9:
        raise ValueError("elevation_rad must be within [-pi/2, pi/2]")

    horizontal = np.array(
        [math.cos(free_azimuth_rad), math.sin(free_azimuth_rad), 0.0],
        dtype=float,
    )
    tool_z = math.cos(elevation_rad) * horizontal + math.sin(elevation_rad) * WORLD_Z
    tool_z /= np.linalg.norm(tool_z)
    preferred = (
        None
        if preferred_zero_roll_axis_W is None
        else np.asarray(preferred_zero_roll_axis_W, dtype=float)
    )
    zero_roll_x = _zero_roll_axis(tool_z, preferred)
    tool_x = _rotate_about_axis(zero_roll_x, tool_z, tool_roll_rad)
    tool_x /= np.linalg.norm(tool_x)
    tool_y = np.cross(tool_z, tool_x)
    tool_y /= np.linalg.norm(tool_y)
    tool_x = np.cross(tool_y, tool_z)
    return np.column_stack((tool_x, tool_y, tool_z))


def semantic_from_tool_rotation(
    tool_rotation_WT: Sequence[Sequence[float]],
    *,
    previous_azimuth_rad: float = 0.0,
    preferred_zero_roll_axis_W: Sequence[float] | None = None,
) -> tuple[float, float, float]:
    """Extract elevation, continuous azimuth choice, and roll from ``R_WT``."""

    rotation = _rotation_matrix(tool_rotation_WT, "tool_rotation_WT")
    tool_x = rotation[:, 0]
    tool_z = rotation[:, 2]
    elevation = math.asin(float(np.clip(np.dot(tool_z, WORLD_Z), -1.0, 1.0)))
    horizontal_norm = math.hypot(float(tool_z[0]), float(tool_z[1]))
    if horizontal_norm <= 1e-8:
        azimuth = wrap_angle_rad(previous_azimuth_rad)
    else:
        azimuth = math.atan2(float(tool_z[1]), float(tool_z[0]))
    preferred = (
        None
        if preferred_zero_roll_axis_W is None
        else np.asarray(preferred_zero_roll_axis_W, dtype=float)
    )
    zero_roll_x = _zero_roll_axis(tool_z, preferred)
    sine = float(np.dot(np.cross(zero_roll_x, tool_x), tool_z))
    cosine = float(np.dot(zero_roll_x, tool_x))
    roll = math.atan2(sine, cosine)
    return elevation, wrap_angle_rad(roll), wrap_angle_rad(azimuth)


def camera_plane_error_rad(
    gripper_rotation_WG: Sequence[Sequence[float]],
    camera_rotation_GK: Sequence[Sequence[float]],
) -> tuple[float, int]:
    """Return plane-parallel error and signed optical-normal branch."""

    gripper = _rotation_matrix(gripper_rotation_WG, "gripper_rotation_WG")
    camera = _rotation_matrix(camera_rotation_GK, "camera_rotation_GK")
    optical_normal_W = gripper @ camera[:, 2]
    signed_dot = float(np.dot(optical_normal_W, WORLD_Z))
    error = math.acos(float(np.clip(abs(signed_dot), -1.0, 1.0)))
    branch = 1 if signed_dot >= 0.0 else -1
    return error, branch


def camera_plane_rotation(
    normal_sign: int,
    in_plane_yaw_rad: float,
) -> np.ndarray:
    """Construct ``R_WK`` with camera plane parallel to world XY.

    ``in_plane_yaw_rad`` remains the free IK dimension.  ``normal_sign`` keeps
    the camera on its selected look-up/look-down branch.
    """

    if normal_sign not in (-1, 1):
        raise ValueError("normal_sign must be -1 or 1")
    if not math.isfinite(float(in_plane_yaw_rad)):
        raise ValueError("in_plane_yaw_rad must be finite")
    camera_z = normal_sign * WORLD_Z
    camera_x = np.array(
        [math.cos(in_plane_yaw_rad), math.sin(in_plane_yaw_rad), 0.0],
        dtype=float,
    )
    camera_y = np.cross(camera_z, camera_x)
    camera_y /= np.linalg.norm(camera_y)
    camera_x = np.cross(camera_y, camera_z)
    return np.column_stack((camera_x, camera_y, camera_z))
