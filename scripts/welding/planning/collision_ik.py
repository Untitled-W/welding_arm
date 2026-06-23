"""Collision-aware IK helpers."""
from __future__ import annotations

import numpy as np

from welding.planning.collision import CollisionChecker
from welding.planning.ik_tracker import IkTracker


def solve_collision_free_pose(
    tracker: IkTracker,
    checker: CollisionChecker,
    target_pos: np.ndarray,
    target_z: np.ndarray,
    target_x: np.ndarray,
    seed_q: np.ndarray,
    *,
    max_attempts: int = 20,
    seed_noise: float = 0.4,
    normal: np.ndarray | None = None,
    tcp_offset_sweep: float = 0.06,
    tcp_offset_steps: int = 4,
) -> np.ndarray | None:
    lower = tracker.binding.lower
    upper = tracker.binding.upper
    rng = np.random.default_rng(hash(seed_q.tobytes()) & 0xFFFFFFFF)

    offsets = [0.0]
    if normal is not None and tcp_offset_sweep > 0 and tcp_offset_steps > 0:
        for step in range(1, tcp_offset_steps + 1):
            offsets.append(tcp_offset_sweep * step / tcp_offset_steps)

    for extra in offsets:
        pos = target_pos if normal is None else target_pos + normal * extra
        seeds: list[np.ndarray] = [seed_q.copy()]
        for _ in range(max_attempts - 1):
            noise = rng.uniform(-seed_noise, seed_noise, size=seed_q.shape)
            seeds.append(np.clip(seed_q + noise, lower, upper))

        for attempt_seed in seeds:
            q = tracker.solve_pose(pos, target_z, target_x, seed_q=attempt_seed)
            if q is not None and checker.is_state_valid(q):
                return q
    return None
