"""Configuration schema for scene / task / planning / execution."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any


@dataclass(frozen=True)
class PoseSpec:
    position: tuple[float, float, float]
    euler_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class TableLayout:
    center: tuple[float, float, float]
    half_size: tuple[float, float, float]


@dataclass(frozen=True)
class ObjectSpec:
    name: str
    asset: str
    pose: PoseSpec


@dataclass(frozen=True)
class RobotSpec:
    id: str


@dataclass(frozen=True)
class SceneLayout:
    table: TableLayout


@dataclass(frozen=True)
class BallPillarPreset:
    ball_center: tuple[float, float, float]
    ball_radius: float
    pillar_radius: float = 0.018
    latitude_deg: float = -45.0
    pillar_tilt_deg: float = 45.0
    num_pillars: int = 4
    azimuth_offset_deg: float = 0.0
    base_outward_extra: float = 0.20


@dataclass(frozen=True)
class SceneConfig:
    robot: RobotSpec
    layout: SceneLayout
    objects: tuple[ObjectSpec, ...] = ()
    preset: str | None = None
    preset_params: BallPillarPreset | None = None


@dataclass(frozen=True)
class InitConfig:
    """Robot/scene initialization before planning."""

    settle_steps: int = 30


@dataclass(frozen=True)
class JointGoalTask:
    type: str
    goal_qpos: dict[str, float]
    start_qpos: dict[str, float] | None = None


@dataclass(frozen=True)
class SeamTraceTask:
    type: str
    start_qpos: dict[str, float] | None = None
    num_closest_pillars: int = 2
    """Arc radius (m) of the 360° ball–pillar junction circle; None → use pillar_radius."""
    seam_ring_radius_m: float | None = None
    samples_per_circle: int = 32
    tcp_offset: float = 0.02
    ee_body: str = "hand"
    return_to_start: bool = True
    require_full_circle: bool = True


TaskConfig = JointGoalTask | SeamTraceTask


@dataclass(frozen=True)
class PlanningConfig:
    algorithm: str
    joint_names: tuple[str, ...]
    step_size: float = 0.1
    max_iterations: int = 3000
    goal_bias: float = 0.1
    collision_check_resolution: int = 5
    """Joint-space distance above which RRT is required instead of direct edge."""
    long_distance_threshold: float = 0.12
    """Optional higher iteration budget for seam transfers / bridges."""
    bridge_max_iterations: int | None = None
    """Reject contacts only when penetration depth exceeds this value (m)."""
    penetration_tolerance: float = 0.001


@dataclass(frozen=True)
class ExecutionConfig:
    steps_per_waypoint: int = 8
    gui: bool = True
    settle_steps: int = 50
    """Max joint-space step when densifying trajectory for ctrl tracking."""
    densify_max_joint_step: float = 0.025
    """Physics steps to hold start pose via actuators before moving."""
    ctrl_settle_steps: int = 60
    """Draw planned TCP path in MuJoCo viewer."""
    show_planned_path: bool = True
    """seam_only | transfer_only | full"""
    path_viz_mode: str = "full"
    """Initial Control-panel slider position (1.0 = nominal speed)."""
    playback_speed: float = 1.0


@dataclass(frozen=True)
class PipelineConfig:
    version: int
    name: str
    scene: SceneConfig
    init: InitConfig
    task: TaskConfig
    planning: PlanningConfig
    execution: ExecutionConfig
    raw: dict[str, Any] = field(default_factory=dict, repr=False)
