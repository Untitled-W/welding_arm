"""Orchestrate config -> env -> plan -> execute."""
from __future__ import annotations

from pathlib import Path

import numpy as np

from welding.bridge.world import SimulationWorld
from welding.config.loader import load_pipeline_config
from welding.config.schema import PipelineConfig
from welding.planning.registry import create_planner
from welding.planning.types import PlanResult
from welding.runtime.executor import TrajectoryExecutor
from welding.runtime.trajectory_viz import preview_trajectory as show_trajectory_preview


class PlanExecutePipeline:
    """End-to-end pipeline driven by a YAML config file."""

    def __init__(self, config: PipelineConfig) -> None:
        self.config = config
        self.world = SimulationWorld.from_config(config)
        self.planner = create_planner(config.planning)
        self.executor = TrajectoryExecutor(config.execution, self.world.robot_cfg)

    @classmethod
    def from_yaml(cls, path: str | Path) -> PlanExecutePipeline:
        return cls(load_pipeline_config(path))

    def plan(self) -> PlanResult:
        return self.world.plan_task(self.planner)

    def run(
        self,
        *,
        headless: bool = False,
        plan_only: bool = False,
        preview_trajectory: bool = False,
    ) -> PlanResult:
        print(f"[pipeline] 场景: {self.config.name}")
        print(f"[pipeline] 机器人: {self.config.scene.robot.id}")
        print(f"[pipeline] 任务: {self.config.task.type}")
        print(f"[pipeline] 规划器: {self.config.planning.algorithm}")

        start_q = self.world.initialize()
        print(f"[pipeline] 已初始化起点关节角 (rad): {np.array2string(start_q, precision=3)}")

        result = self.plan()
        if not result.success:
            print(f"[pipeline] 规划失败: {result.message}")
            return result

        print(
            f"[pipeline] 规划成功: planner={result.planner_name}, "
            f"waypoints={len(result.waypoints)}, iterations={result.iterations}"
        )
        if plan_only and not preview_trajectory:
            return result

        if preview_trajectory:
            print("[pipeline] 打开轨迹预览（橙色=路径，青色=采样点）")
            show_trajectory_preview(
                self.world,
                result.waypoints,
                self.world.robot_cfg,
                path_segments=result.path_segments or None,
                mode=self.config.execution.path_viz_mode,  # type: ignore[arg-type]
            )
            return result

        self.executor.execute(self.world, result, headless=headless)
        print("[pipeline] 执行完成")
        return result
