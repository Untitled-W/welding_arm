"""Straight-line interpolation in joint space."""
from __future__ import annotations

import numpy as np

from welding.planning.collision import CollisionChecker
from welding.planning.types import PlanRequest, PlanResult


class LinearJointPlanner:
    name = "linear_joint"

    def __init__(self, num_waypoints: int = 40, collision_resolution: int = 5) -> None:
        self.num_waypoints = num_waypoints
        self.collision_resolution = collision_resolution

    def plan(self, request: PlanRequest, checker: CollisionChecker) -> PlanResult:
        if not checker.is_state_valid(request.start_q):
            return PlanResult(success=False, message="起点配置无效或碰撞", planner_name=self.name)
        if not checker.is_state_valid(request.goal_q):
            return PlanResult(success=False, message="目标配置无效或碰撞", planner_name=self.name)

        waypoints: list[np.ndarray] = []
        for alpha in np.linspace(0.0, 1.0, self.num_waypoints):
            q = request.start_q + alpha * (request.goal_q - request.start_q)
            if not checker.is_state_valid(q):
                return PlanResult(
                    success=False,
                    message="线性插值路径中途碰撞",
                    planner_name=self.name,
                    waypoints=waypoints,
                )
            waypoints.append(q.copy())

        return PlanResult(success=True, waypoints=waypoints, planner_name=self.name)
