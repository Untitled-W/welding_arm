"""Planner factory."""
from __future__ import annotations

from welding.config.schema import PlanningConfig
from welding.planning.base import MotionPlanner
from welding.planning.linear_joint import LinearJointPlanner
from welding.planning.rrt_connect import RRTConnectPlanner

PLANNER_ALIASES = {
    "linear": "linear_joint",
    "linear_joint": "linear_joint",
    "rrt": "rrt_connect",
    "rrt_connect": "rrt_connect",
}


def create_planner(config: PlanningConfig) -> MotionPlanner:
    algorithm = PLANNER_ALIASES.get(config.algorithm, config.algorithm)
    if algorithm == "linear_joint":
        return LinearJointPlanner(collision_resolution=config.collision_check_resolution)
    if algorithm == "rrt_connect":
        return RRTConnectPlanner(
            step_size=config.step_size,
            max_iterations=config.max_iterations,
            goal_bias=config.goal_bias,
            collision_resolution=config.collision_check_resolution,
        )
    known = ", ".join(sorted(set(PLANNER_ALIASES.values())))
    raise ValueError(f"未知 planning.algorithm='{config.algorithm}'，可选: {known}")
