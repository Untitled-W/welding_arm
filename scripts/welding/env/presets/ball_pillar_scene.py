"""Add ball + slanted pillar support to MuJoCo spec."""
from __future__ import annotations

import mujoco
import numpy as np

from welding.config.schema import BallPillarPreset
from welding.env.presets.ball_pillar import (
    BallPillarParams,
    _rotation_matrix_from_z_to_dir,
    compute_pillar_layout,
    quat_wxyz_from_matrix,
)


def add_ball_pillar_support(spec: mujoco.MjSpec, preset: BallPillarPreset, table_z: float) -> None:
    params = BallPillarParams(
        ball_center=preset.ball_center,
        ball_radius=preset.ball_radius,
        table_z=table_z,
        pillar_radius=preset.pillar_radius,
        latitude_deg=preset.latitude_deg,
        pillar_tilt_deg=preset.pillar_tilt_deg,
        num_pillars=preset.num_pillars,
        azimuth_offset_deg=preset.azimuth_offset_deg,
        base_outward_extra=preset.base_outward_extra,
    )
    center, pillars = compute_pillar_layout(params)

    ball_body = spec.worldbody.add_body(name="support_ball", pos=center.tolist())
    ball_body.add_geom(
        name="support_ball_geom",
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=[preset.ball_radius * 0.88, preset.ball_radius * 0.88, preset.ball_radius * 0.88],
        rgba=[0.35, 0.55, 0.95, 1.0],
    )

    for pillar in pillars:
        vec = pillar.contact - pillar.base
        length = float(np.linalg.norm(vec))
        if length < 1e-4:
            continue
        direction = vec / length
        mid = (pillar.contact + pillar.base) * 0.5
        rot = _rotation_matrix_from_z_to_dir(direction)
        body = spec.worldbody.add_body(
            name=f"pillar_{pillar.index}",
            pos=mid.tolist(),
            quat=quat_wxyz_from_matrix(rot),
        )
        body.add_geom(
            name=f"pillar_{pillar.index}_geom",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            size=[preset.pillar_radius * 0.85, length * 0.5, preset.pillar_radius * 0.85],
            rgba=[0.62, 0.62, 0.68, 1.0],
        )

        spec.worldbody.add_site(
            name=f"pillar_{pillar.index}_contact",
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            pos=pillar.contact.tolist(),
            size=[0.008, 0.008, 0.008],
            rgba=[1.0, 0.45, 0.15, 0.85],
        )
