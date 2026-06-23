"""Geometry for ball-on-pillars support scene."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from welding.utils.math_utils import mat2quat


@dataclass(frozen=True)
class BallPillarParams:
    ball_center: tuple[float, float, float]
    ball_radius: float
    table_z: float
    pillar_radius: float = 0.018
    latitude_deg: float = -45.0
    pillar_tilt_deg: float = 45.0
    num_pillars: int = 4
    azimuth_offset_deg: float = 0.0
    """Extra horizontal distance (m) from contact ring to pillar foot on table."""
    base_outward_extra: float = 0.20


@dataclass(frozen=True)
class PillarInfo:
    index: int
    azimuth_deg: float
    contact: np.ndarray
    base: np.ndarray
    axis: np.ndarray


def _normalize(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n < 1e-9:
        raise ValueError("无法归一化零向量")
    return v / n


def _rotation_matrix_from_z_to_dir(direction: np.ndarray) -> np.ndarray:
    z = np.array([0.0, 0.0, 1.0])
    d = _normalize(direction)
    if np.allclose(d, z):
        return np.eye(3)
    if np.allclose(d, -z):
        return np.diag([1.0, -1.0, -1.0])
    v = np.cross(z, d)
    s = float(np.linalg.norm(v))
    c = float(np.dot(z, d))
    vx = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    return np.eye(3) + vx + vx @ vx * ((1.0 - c) / (s * s))


def compute_pillar_layout(params: BallPillarParams) -> tuple[np.ndarray, list[PillarInfo]]:
    center = np.asarray(params.ball_center, dtype=np.float64)
    radius = params.ball_radius
    lat = np.deg2rad(params.latitude_deg)

    horiz_scale = np.cos(lat)
    z_scale = np.sin(lat)
    pillars: list[PillarInfo] = []

    for i in range(params.num_pillars):
        az = np.deg2rad(params.azimuth_offset_deg + i * 360.0 / params.num_pillars)
        offset = radius * np.array([horiz_scale * np.cos(az), horiz_scale * np.sin(az), z_scale])
        contact = center + offset

        horiz_dir = np.array([np.cos(az), np.sin(az), 0.0])
        tilt = np.deg2rad(params.pillar_tilt_deg)
        axis = _normalize(
            horiz_dir * np.sin(tilt) + np.array([0.0, 0.0, np.cos(tilt)])
        )

        horizontal_reach = float(np.linalg.norm(contact[:2] - center[:2]))
        horiz_xy = horiz_dir[:2]
        base_z = params.table_z + params.pillar_radius
        base_horiz = horizontal_reach + params.base_outward_extra
        base_xy = center[:2] + horiz_xy * base_horiz
        base = np.array([base_xy[0], base_xy[1], base_z])

        pillars.append(
            PillarInfo(
                index=i,
                azimuth_deg=float(np.rad2deg(az)),
                contact=contact,
                base=base,
                axis=axis,
            )
        )

    return center, pillars


def seam_junction_ring(
    center: np.ndarray,
    ball_radius: float,
    contact: np.ndarray,
    pillar_axis: np.ndarray,
    ring_radius_m: float,
    samples: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Full 360° seam circle on the ball around a pillar contact (ball–pillar junction)."""
    axis = _normalize(pillar_axis)
    radial = _normalize(contact - center)
    t1 = np.cross(axis, radial)
    if float(np.linalg.norm(t1)) < 1e-6:
        t1 = np.cross(axis, np.array([0.0, 0.0, 1.0]))
    t1 = _normalize(t1)
    t2 = _normalize(np.cross(axis, t1))

    positions: list[np.ndarray] = []
    normals: list[np.ndarray] = []
    tangents: list[np.ndarray] = []

    for k in range(samples):
        theta = 2.0 * np.pi * k / samples
        offset = (np.cos(theta) * t1 + np.sin(theta) * t2) * ring_radius_m
        direction = _normalize(contact + offset - center)
        point = center + ball_radius * direction
        tangent = _normalize(np.cross(axis, direction))
        positions.append(point)
        normals.append(direction)
        tangents.append(tangent)

    return np.stack(positions), np.stack(normals), np.stack(tangents)


def seam_ring_on_sphere(
    center: np.ndarray,
    radius: float,
    contact: np.ndarray,
    pillar_axis: np.ndarray,
    circle_deg: float,
    samples: int,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Generate one closed seam ring (positions + outward normals + tangents)."""
    normal = _normalize(contact - center)
    tangent_ref = np.cross(normal, pillar_axis)
    if float(np.linalg.norm(tangent_ref)) < 1e-6:
        tangent_ref = np.cross(normal, np.array([0.0, 0.0, 1.0]))
    t1 = _normalize(tangent_ref)
    t2 = _normalize(np.cross(normal, t1))

    alpha = np.deg2rad(circle_deg)
    positions: list[np.ndarray] = []
    normals: list[np.ndarray] = []
    tangents: list[np.ndarray] = []

    for k in range(samples):
        theta = 2.0 * np.pi * k / samples
        local = np.cos(theta) * t1 + np.sin(theta) * t2
        direction = _normalize(normal * np.cos(alpha) + local * np.sin(alpha))
        point = center + radius * direction
        tangent = _normalize(np.cross(normal, direction))
        positions.append(point)
        normals.append(direction)
        tangents.append(tangent)

    return np.stack(positions), np.stack(normals), np.stack(tangents)


def pose_matrix(position: np.ndarray, normal: np.ndarray, tangent: np.ndarray) -> np.ndarray:
    z = _normalize(normal)
    x = _normalize(tangent - z * np.dot(tangent, z))
    y = np.cross(z, x)
    mat = np.eye(4)
    mat[:3, 0] = x
    mat[:3, 1] = y
    mat[:3, 2] = z
    mat[:3, 3] = position
    return mat


def quat_wxyz_from_matrix(rot: np.ndarray) -> list[float]:
    return mat2quat(rot).tolist()
