"""Position-actuator interface for smooth MuJoCo arm control."""
from __future__ import annotations

import mujoco
import numpy as np

from welding.env.playback_ui import PLAYBACK_ACTUATOR_NAME
from welding.planning.types import JointBinding


class ArmController:
    """Drive arm joints through MuJoCo actuators (ctrl), not direct qpos writes."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, binding: JointBinding) -> None:
        self.model = model
        self.data = data
        self.binding = binding
        self._ctrl_indices = self._map_joint_actuators()
        self._playback_act_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, PLAYBACK_ACTUATOR_NAME
        )
        self._fixed_ctrl = self._snapshot_non_arm_ctrl()

    def _resolve_joint_id(self, name: str) -> int:
        candidates = (name, f"/{name.lstrip('/')}", name.lstrip("/"))
        for candidate in candidates:
            joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, candidate)
            if joint_id >= 0:
                return joint_id
        for joint_id in range(self.model.njnt):
            jname = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_JOINT, joint_id) or ""
            if jname.endswith(name) or jname.endswith(f"/{name}"):
                return joint_id
        raise KeyError(f"找不到关节 '{name}' 对应的 actuator")

    def _map_joint_actuators(self) -> list[int]:
        joint_to_actuator: dict[int, int] = {}
        for act_id in range(self.model.nu):
            joint_id = int(self.model.actuator_trnid[act_id, 0])
            if joint_id >= 0:
                joint_to_actuator[joint_id] = act_id

        ctrl_indices: list[int] = []
        for name in self.binding.names:
            joint_id = self._resolve_joint_id(name)
            act_id = joint_to_actuator.get(joint_id, -1)
            if act_id < 0:
                raise KeyError(f"关节 '{name}' 没有 position actuator，无法使用控制器执行")
            ctrl_indices.append(act_id)
        return ctrl_indices

    def _snapshot_non_arm_ctrl(self) -> dict[int, float]:
        arm_acts = set(self._ctrl_indices)
        fixed: dict[int, float] = {}
        for act_id in range(self.model.nu):
            if act_id in arm_acts or act_id == self._playback_act_id:
                continue
            fixed[act_id] = float(self.data.ctrl[act_id])
        return fixed

    def _apply_fixed_ctrl(self) -> None:
        for act_id, value in self._fixed_ctrl.items():
            self.data.ctrl[act_id] = value

    def read_arm_q(self) -> np.ndarray:
        return np.array([self.data.qpos[i] for i in self.binding.qpos_indices], dtype=np.float64)

    def sync_from_state(self) -> None:
        """Align ctrl targets with current qpos (call after initialize)."""
        for local_i, qpos_adr in enumerate(self.binding.qpos_indices):
            self.data.ctrl[self._ctrl_indices[local_i]] = float(self.data.qpos[qpos_adr])
        self._fixed_ctrl = self._snapshot_non_arm_ctrl()

    def set_arm_targets(self, q: np.ndarray) -> None:
        q = np.asarray(q, dtype=np.float64)
        for local_i, value in enumerate(q):
            self.data.ctrl[self._ctrl_indices[local_i]] = float(value)
        self._apply_fixed_ctrl()

    def hold_and_step(self, steps: int) -> None:
        """Hold current ctrl targets and advance physics."""
        for _ in range(steps):
            self._apply_fixed_ctrl()
            mujoco.mj_step(self.model, self.data)
