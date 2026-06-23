"""Damped least-squares IK for end-effector pose tracking."""
from __future__ import annotations

import mujoco
import numpy as np

from welding.planning.types import JointBinding


def _normalize(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n < 1e-9:
        return v
    return v / n


class IkTracker:
    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        binding: JointBinding,
        ee_body_name: str = "hand",
        damping: float = 0.05,
        max_iters: int = 80,
        step_scale: float = 0.6,
    ) -> None:
        self.model = model
        self.data = data
        self.binding = binding
        self.damping = damping
        self.max_iters = max_iters
        self.step_scale = step_scale
        self.ee_body_id = self._resolve_body_id(ee_body_name)
        self.dof_indices = self._collect_dof_indices()

    def _resolve_body_id(self, name: str) -> int:
        for candidate in (name, f"/{name.lstrip('/')}", name.lstrip("/")):
            body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, candidate)
            if body_id >= 0:
                return body_id
        for body_id in range(self.model.nbody):
            bname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
            if bname.endswith(name) or bname.endswith(f"/{name}"):
                return body_id
        raise KeyError(f"找不到末端 body: {name}")

    def _collect_dof_indices(self) -> list[int]:
        indices: list[int] = []
        for name in self.binding.names:
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint_id < 0:
                for jid in range(self.model.njnt):
                    jname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, jid) or ""
                    if jname.endswith(name) or jname.endswith(f"/{name}"):
                        joint_id = jid
                        break
            if joint_id < 0:
                raise KeyError(f"IK 找不到关节 {name}")
            dof_adr = int(self.model.jnt_dofadr[joint_id])
            if self.model.jnt_type[joint_id] in (mujoco.mjtJoint.mjJNT_BALL, mujoco.mjtJoint.mjJNT_FREE):
                continue
            indices.append(dof_adr)
        return indices

    def _set_q(self, q: np.ndarray) -> None:
        for local_i, qpos_adr in enumerate(self.binding.qpos_indices):
            self.data.qpos[qpos_adr] = q[local_i]
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def _orientation_error(self, target_z: np.ndarray, target_x: np.ndarray) -> np.ndarray:
        rot = self.data.xmat[self.ee_body_id].reshape(3, 3)
        z = rot[:, 2]
        x = rot[:, 0]
        err = np.cross(z, _normalize(target_z)) + 0.35 * np.cross(x, _normalize(target_x))
        return err

    def solve_pose(
        self,
        target_pos: np.ndarray,
        target_z: np.ndarray,
        target_x: np.ndarray,
        seed_q: np.ndarray | None = None,
    ) -> np.ndarray | None:
        q = seed_q.copy() if seed_q is not None else np.array(
            [self.data.qpos[i] for i in self.binding.qpos_indices], dtype=np.float64
        )
        target_z = _normalize(target_z)
        target_x = _normalize(target_x - target_z * np.dot(target_x, target_z))

        for _ in range(self.max_iters):
            self._set_q(q)
            pos = self.data.xpos[self.ee_body_id]
            err_pos = target_pos - pos
            err_ori = self._orientation_error(target_z, target_x)
            err = np.concatenate([err_pos, err_ori])
            if float(np.linalg.norm(err)) < 1e-3:
                return q

            jacp = np.zeros((3, self.model.nv))
            jacr = np.zeros((3, self.model.nv))
            mujoco.mj_jacBody(self.model, self.data, jacp, jacr, self.ee_body_id)
            j_full = np.vstack([jacp, jacr])[:, self.dof_indices]
            jj = j_full @ j_full.T + (self.damping**2) * np.eye(6)
            dq = j_full.T @ np.linalg.solve(jj, err)
            q = q + self.step_scale * dq
            q = np.clip(q, self.binding.lower, self.binding.upper)

        self._set_q(q)
        pos = self.data.xpos[self.ee_body_id]
        if float(np.linalg.norm(target_pos - pos)) > 0.015:
            return None
        return q
