"""Planning request/result types."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class JointBinding:
    names: tuple[str, ...]
    qpos_indices: tuple[int, ...]
    lower: np.ndarray
    upper: np.ndarray


@dataclass(frozen=True)
class PlanRequest:
    start_q: np.ndarray
    goal_q: np.ndarray
    binding: JointBinding


@dataclass(frozen=True)
class PathSegment:
    """Waypoint index range [start, end] with semantic kind for visualization."""

    kind: str  # "seam" | "transfer"
    start: int
    end: int


@dataclass
class PlanResult:
    success: bool
    waypoints: list[np.ndarray] = field(default_factory=list)
    message: str = ""
    planner_name: str = ""
    iterations: int = 0
    path_segments: list[PathSegment] = field(default_factory=list)
