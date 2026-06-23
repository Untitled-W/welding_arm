"""Joint-space path helpers: densify, bridge planning, collision-safe append."""
from __future__ import annotations

import numpy as np

from welding.planning.base import MotionPlanner
from welding.planning.collision import CollisionChecker
from welding.planning.types import JointBinding, PlanRequest


def joint_distance(q_from: np.ndarray, q_to: np.ndarray) -> float:
    return float(np.linalg.norm(q_to - q_from))


def densify_waypoints(waypoints: list[np.ndarray], max_joint_step: float) -> list[np.ndarray]:
    if max_joint_step <= 0 or len(waypoints) <= 1:
        return [q.copy() for q in waypoints]

    dense: list[np.ndarray] = [waypoints[0].copy()]
    for q_next in waypoints[1:]:
        q_prev = dense[-1]
        dist = joint_distance(q_prev, q_next)
        if dist <= max_joint_step:
            dense.append(q_next.copy())
            continue
        n = int(np.ceil(dist / max_joint_step))
        for i in range(1, n + 1):
            alpha = i / n
            dense.append(q_prev + alpha * (q_next - q_prev))
    return dense


def plan_bridge(
    start_q: np.ndarray,
    goal_q: np.ndarray,
    binding: JointBinding,
    planner: MotionPlanner,
    checker: CollisionChecker,
) -> tuple[bool, list[np.ndarray], str]:
    """Plan a collision-free joint path; never fall back to a direct jump."""
    request = PlanRequest(start_q=start_q.copy(), goal_q=goal_q.copy(), binding=binding)
    result = planner.plan(request, checker)
    if not result.success:
        return False, [], result.message or "桥接规划失败"
    if len(result.waypoints) < 2:
        return False, [], "桥接路径为空"
    return True, result.waypoints, ""


def append_segment(
    waypoints: list[np.ndarray],
    goal_q: np.ndarray,
    binding: JointBinding,
    planner: MotionPlanner,
    checker: CollisionChecker,
    *,
    long_distance_threshold: float,
    collision_resolution: int,
    force_plan: bool = False,
) -> tuple[bool, str, str]:
    """Append goal_q using RRT for long moves or invalid short edges."""
    goal_q = np.asarray(goal_q, dtype=np.float64)
    start_q = waypoints[-1]
    dist = joint_distance(start_q, goal_q)

    if force_plan or dist > long_distance_threshold:
        ok, path, msg = plan_bridge(start_q, goal_q, binding, planner, checker)
        if not ok:
            return False, msg, "transfer"
        waypoints.extend(path[1:])
        return True, "", "transfer"

    if not checker.is_state_valid(goal_q):
        return False, "目标配置碰撞或越界", "seam"

    if not checker.is_edge_valid(start_q, goal_q, collision_resolution):
        ok, path, msg = plan_bridge(start_q, goal_q, binding, planner, checker)
        if not ok:
            return False, f"短边碰撞且 RRT 失败: {msg}", "transfer"
        waypoints.extend(path[1:])
        return True, "", "transfer"

    waypoints.append(goal_q.copy())
    return True, "", "seam"
