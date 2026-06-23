"""MuJoCo-based collision checking for motion planning."""
from __future__ import annotations

import mujoco
import numpy as np

from welding.planning.types import JointBinding


class CollisionChecker:
    """Check arm configurations against static scene geometry."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        binding: JointBinding,
        *,
        penetration_tolerance: float = 0.001,
        obstacle_geom_names: tuple[str, ...] | None = None,
    ) -> None:
        self.model = model
        self.data = data
        self.binding = binding
        self.penetration_tolerance = penetration_tolerance
        self._obstacle_geom_names = obstacle_geom_names
        self._static_geom_ids = self._collect_static_geom_ids()
        self._arm_geom_ids = self._collect_arm_geom_ids()

    def _collect_static_geom_ids(self) -> set[int]:
        if self._obstacle_geom_names is not None:
            ids: set[int] = set()
            for name in self._obstacle_geom_names:
                geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, name)
                if geom_id >= 0:
                    ids.add(geom_id)
            if ids:
                return ids

        ids: set[int] = set()
        for name in ("ground", "table"):
            geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, name)
            if geom_id >= 0:
                ids.add(geom_id)
        for geom_id in range(self.model.ngeom):
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
            if "_collision_" in name or name.startswith("pillar_") or name == "support_ball_geom":
                ids.add(geom_id)
        return ids

    def _collect_arm_geom_ids(self) -> set[int]:
        ids: set[int] = set()
        for geom_id in range(self.model.ngeom):
            if geom_id in self._static_geom_ids:
                continue
            name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
            if name.endswith("_visual") or self.model.geom_contype[geom_id] == 0:
                continue
            ids.add(geom_id)
        return ids

    def _apply_q(self, q: np.ndarray) -> None:
        for local_i, qpos_adr in enumerate(self.binding.qpos_indices):
            self.data.qpos[qpos_adr] = q[local_i]
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def is_within_limits(self, q: np.ndarray) -> bool:
        return bool(np.all(q >= self.binding.lower) and np.all(q <= self.binding.upper))

    def is_state_valid(self, q: np.ndarray) -> bool:
        if not self.is_within_limits(q):
            return False
        self._apply_q(q)
        mujoco.mj_collision(self.model, self.data)
        for i in range(self.data.ncon):
            contact = self.data.contact[i]
            g1, g2 = int(contact.geom1), int(contact.geom2)
            if (g1 in self._arm_geom_ids and g2 in self._static_geom_ids) or (
                g2 in self._arm_geom_ids and g1 in self._static_geom_ids
            ):
                if float(contact.dist) < -self.penetration_tolerance:
                    return False
        return True

    def is_edge_valid(self, q_from: np.ndarray, q_to: np.ndarray, resolution: int) -> bool:
        if resolution < 1:
            resolution = 1
        for alpha in np.linspace(0.0, 1.0, resolution + 1):
            q = q_from + alpha * (q_to - q_from)
            if not self.is_state_valid(q):
                return False
        return True
