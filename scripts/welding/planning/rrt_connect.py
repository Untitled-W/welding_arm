"""RRT-Connect in joint space with MuJoCo collision checking."""
from __future__ import annotations

import numpy as np

from welding.planning.collision import CollisionChecker
from welding.planning.types import PlanRequest, PlanResult


def _steer(q_from: np.ndarray, q_to: np.ndarray, step_size: float) -> np.ndarray:
    delta = q_to - q_from
    dist = float(np.linalg.norm(delta))
    if dist <= step_size:
        return q_to.copy()
    return q_from + delta * (step_size / dist)


class RRTConnectPlanner:
    name = "rrt_connect"

    def __init__(
        self,
        step_size: float = 0.1,
        max_iterations: int = 3000,
        goal_bias: float = 0.1,
        collision_resolution: int = 5,
    ) -> None:
        self.step_size = step_size
        self.max_iterations = max_iterations
        self.goal_bias = goal_bias
        self.collision_resolution = collision_resolution

    def plan(self, request: PlanRequest, checker: CollisionChecker) -> PlanResult:
        start = request.start_q.copy()
        goal = request.goal_q.copy()

        if not checker.is_state_valid(start):
            return PlanResult(success=False, message="起点配置无效或碰撞", planner_name=self.name)
        if not checker.is_state_valid(goal):
            return PlanResult(success=False, message="目标配置无效或碰撞", planner_name=self.name)

        tree_a: list[np.ndarray] = [start]
        parent_a: list[int] = [-1]
        tree_b: list[np.ndarray] = [goal]
        parent_b: list[int] = [-1]

        def nearest(tree: list[np.ndarray], sample: np.ndarray) -> int:
            dists = [float(np.linalg.norm(node - sample)) for node in tree]
            return int(np.argmin(dists))

        def extend(tree: list[np.ndarray], parent: list[int], q_target: np.ndarray) -> tuple[bool, int]:
            idx = nearest(tree, q_target)
            q_new = _steer(tree[idx], q_target, self.step_size)
            if not checker.is_edge_valid(tree[idx], q_new, self.collision_resolution):
                return False, idx
            tree.append(q_new)
            parent.append(idx)
            return True, len(tree) - 1

        def connect(tree: list[np.ndarray], parent: list[int], q_target: np.ndarray) -> int | None:
            idx = nearest(tree, q_target)
            while True:
                q_new = _steer(tree[idx], q_target, self.step_size)
                if not checker.is_edge_valid(tree[idx], q_new, self.collision_resolution):
                    return None
                tree.append(q_new)
                parent.append(idx)
                idx = len(tree) - 1
                if np.allclose(q_new, q_target, atol=1e-3):
                    return idx

        for iteration in range(self.max_iterations):
            if np.random.random() < self.goal_bias:
                sample = goal.copy()
            else:
                sample = np.random.uniform(request.binding.lower, request.binding.upper)

            added, new_idx_a = extend(tree_a, parent_a, sample)
            if added:
                hit = connect(tree_b, parent_b, tree_a[new_idx_a])
                if hit is not None:
                    path_a = self._reconstruct(tree_a, parent_a, new_idx_a)
                    path_b = self._reconstruct(tree_b, parent_b, hit)
                    path_b.reverse()
                    waypoints = path_a + path_b[1:]
                    return PlanResult(
                        success=True,
                        waypoints=waypoints,
                        planner_name=self.name,
                        iterations=iteration + 1,
                    )

            tree_a, tree_b = tree_b, tree_a
            parent_a, parent_b = parent_b, parent_a

        return PlanResult(
            success=False,
            message=f"RRT-Connect 在 {self.max_iterations} 次迭代内未找到路径",
            planner_name=self.name,
            iterations=self.max_iterations,
        )

    @staticmethod
    def _reconstruct(tree: list[np.ndarray], parent: list[int], idx: int) -> list[np.ndarray]:
        path: list[np.ndarray] = []
        while idx >= 0:
            path.append(tree[idx])
            idx = parent[idx]
        path.reverse()
        return path
