"""Simulation world: model/data + joint binding + collision helpers."""
from __future__ import annotations

import mujoco
import numpy as np

from grasp.robot_registry import RobotConfig
from grasp.scene_builder import reset_robot
from welding.config.schema import JointGoalTask, PipelineConfig, SeamTraceTask
from welding.env.builder import build_simulation
from welding.planning.collision import CollisionChecker
from welding.planning.types import JointBinding, PlanRequest, PlanResult


class SimulationWorld:
    """MuJoCo world built from pipeline config."""

    def __init__(self, config: PipelineConfig) -> None:
        self.config = config
        self.model, self.data, self.robot_cfg = build_simulation(config)
        self.binding = self._build_joint_binding(config.planning.joint_names)
        self._initialized = False
        self._start_q: np.ndarray | None = None

    @classmethod
    def from_config(cls, config: PipelineConfig) -> SimulationWorld:
        return cls(config)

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
        raise KeyError(f"模型中找不到关节 '{name}'")

    def _build_joint_binding(self, joint_names: tuple[str, ...]) -> JointBinding:
        qpos_indices: list[int] = []
        lower: list[float] = []
        upper: list[float] = []
        for name in joint_names:
            joint_id = self._resolve_joint_id(name)
            qpos_indices.append(int(self.model.jnt_qposadr[joint_id]))
            if self.model.jnt_limited[joint_id]:
                lower.append(float(self.model.jnt_range[joint_id, 0]))
                upper.append(float(self.model.jnt_range[joint_id, 1]))
            else:
                lower.append(-np.pi * 2)
                upper.append(np.pi * 2)
        return JointBinding(
            names=joint_names,
            qpos_indices=tuple(qpos_indices),
            lower=np.array(lower, dtype=np.float64),
            upper=np.array(upper, dtype=np.float64),
        )

    def _qpos_from_task_spec(self, qpos_map: dict[str, float]) -> np.ndarray:
        q = np.zeros(len(self.binding.names), dtype=np.float64)
        for i, name in enumerate(self.binding.names):
            if name not in qpos_map:
                raise KeyError(f"关节配置缺少 '{name}'")
            q[i] = qpos_map[name]
        return q

    def _settle_objects_hold_arm(self, steps: int) -> None:
        if steps <= 0:
            return
        arm_q = self.get_arm_q().copy()
        for _ in range(steps):
            mujoco.mj_step(self.model, self.data)
            self.set_arm_q(arm_q)

    def initialize(self) -> np.ndarray:
        """Reset robot to start pose, optionally settle free objects, then freeze arm."""
        reset_robot(self.model, self.data, self.robot_cfg)

        task = self.config.task
        if task.start_qpos is not None:
            start_q = self._qpos_from_task_spec(task.start_qpos)
            self.set_arm_q(start_q)
        else:
            start_q = self.get_arm_q()

        self._settle_objects_hold_arm(self.config.init.settle_steps)
        self.set_arm_q(start_q)
        self._start_q = start_q.copy()
        self._initialized = True
        return self._start_q

    def get_start_q(self) -> np.ndarray:
        if self._start_q is None:
            raise RuntimeError("尚未 initialize()，无法获取起点关节角")
        return self._start_q.copy()

    def get_arm_q(self) -> np.ndarray:
        return np.array([self.data.qpos[i] for i in self.binding.qpos_indices], dtype=np.float64)

    def set_arm_q(self, q: np.ndarray) -> None:
        for local_i, qpos_adr in enumerate(self.binding.qpos_indices):
            self.data.qpos[qpos_adr] = q[local_i]
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def make_collision_checker(self) -> CollisionChecker:
        planning = self.config.planning
        scene = self.config.scene
        obstacle_names: tuple[str, ...] | None = None
        if scene.preset == "ball_pillar_support":
            obstacle_names = ("support_ball_geom",)
            for geom_id in range(self.model.ngeom):
                name = mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
                if name.startswith("pillar_") and name.endswith("_geom"):
                    obstacle_names = obstacle_names + (name,)
        return CollisionChecker(
            self.model,
            self.data,
            self.binding,
            penetration_tolerance=planning.penetration_tolerance,
            obstacle_geom_names=obstacle_names,
        )

    def build_plan_request(self) -> PlanRequest:
        if not self._initialized:
            self.initialize()

        task = self.config.task
        if not isinstance(task, JointGoalTask):
            raise ValueError("build_plan_request 仅适用于 joint_goal 任务")

        start_q = self.get_start_q()
        goal_q = self._qpos_from_task_spec(task.goal_qpos)
        return PlanRequest(start_q=start_q, goal_q=goal_q, binding=self.binding)

    def plan_task(self, planner) -> PlanResult:
        if not self._initialized:
            self.initialize()

        task = self.config.task
        if isinstance(task, JointGoalTask):
            request = self.build_plan_request()
            checker = self.make_collision_checker()
            return planner.plan(request, checker)

        if isinstance(task, SeamTraceTask):
            from welding.tasks.seam_trace import plan_seam_trace

            scene = self.config.scene
            if scene.preset != "ball_pillar_support" or scene.preset_params is None:
                raise ValueError("seam_trace 任务需要 scene.preset=ball_pillar_support")
            table = scene.layout.table
            table_top_z = table.center[2] + table.half_size[2]
            return plan_seam_trace(self, task, scene.preset_params, table_top_z)

        raise ValueError(f"未知任务类型: {task}")
