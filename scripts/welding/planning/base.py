"""Motion planner interface."""
from __future__ import annotations

from typing import Protocol

from welding.planning.collision import CollisionChecker
from welding.planning.types import PlanRequest, PlanResult


class MotionPlanner(Protocol):
    name: str

    def plan(self, request: PlanRequest, checker: CollisionChecker) -> PlanResult: ...
