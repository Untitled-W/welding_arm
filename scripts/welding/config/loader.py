"""Load pipeline YAML into typed configuration objects."""
from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml

from welding.config.schema import (
    BallPillarPreset,
    ExecutionConfig,
    InitConfig,
    JointGoalTask,
    ObjectSpec,
    PipelineConfig,
    PlanningConfig,
    PoseSpec,
    RobotSpec,
    SceneConfig,
    SceneLayout,
    SeamTraceTask,
    TableLayout,
    TaskConfig,
)


def _vec3(value: Any, field_name: str) -> tuple[float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{field_name} 必须是长度为 3 的列表")
    return float(value[0]), float(value[1]), float(value[2])


def _parse_pose(data: dict[str, Any]) -> PoseSpec:
    pos = _vec3(data.get("position", [0.0, 0.0, 0.0]), "pose.position")
    euler = data.get("euler_deg", [0.0, 0.0, 0.0])
    return PoseSpec(position=pos, euler_deg=_vec3(euler, "pose.euler_deg"))


def _parse_ball_pillar_preset(data: dict[str, Any]) -> BallPillarPreset:
    center = _vec3(data.get("ball_center", [0.75, 0.0, 0.58]), "preset_params.ball_center")
    return BallPillarPreset(
        ball_center=center,
        ball_radius=float(data.get("ball_radius", 0.12)),
        pillar_radius=float(data.get("pillar_radius", 0.018)),
        latitude_deg=float(data.get("latitude_deg", -45.0)),
        pillar_tilt_deg=float(data.get("pillar_tilt_deg", 45.0)),
        num_pillars=int(data.get("num_pillars", 4)),
        azimuth_offset_deg=float(data.get("azimuth_offset_deg", 0.0)),
        base_outward_extra=float(data.get("base_outward_extra", 0.20)),
    )


def _parse_scene(data: dict[str, Any]) -> SceneConfig:
    robot_raw = data.get("robot", {})
    robot = RobotSpec(id=str(robot_raw.get("id", "galbot")))

    layout_raw = data.get("layout", {})
    table_raw = layout_raw.get("table", {})
    table = TableLayout(
        center=_vec3(table_raw.get("center", [0.8, 0.0, 0.225]), "layout.table.center"),
        half_size=_vec3(table_raw.get("half_size", [0.6, 1.0, 0.05]), "layout.table.half_size"),
    )
    layout = SceneLayout(table=table)

    objects: list[ObjectSpec] = []
    for item in data.get("objects", []):
        objects.append(
            ObjectSpec(
                name=str(item["name"]),
                asset=str(item.get("asset", item["name"])),
                pose=_parse_pose(item.get("pose", {})),
            )
        )

    preset = data.get("preset")
    preset_params = None
    if preset:
        preset_params = _parse_ball_pillar_preset(data.get("preset_params", {}))

    return SceneConfig(
        robot=robot,
        layout=layout,
        objects=tuple(objects),
        preset=str(preset) if preset else None,
        preset_params=preset_params,
    )


def _parse_task(data: dict[str, Any]) -> TaskConfig:
    task_type = str(data.get("type", "joint_goal"))
    start_raw = data.get("start_qpos")
    start_qpos = None if not start_raw else {str(k): float(v) for k, v in start_raw.items()}

    if task_type == "joint_goal":
        goal_raw = data.get("goal_qpos")
        if not goal_raw:
            raise ValueError("task.goal_qpos 不能为空")
        goal_qpos = {str(k): float(v) for k, v in goal_raw.items()}
        return JointGoalTask(type=task_type, goal_qpos=goal_qpos, start_qpos=start_qpos)

    if task_type == "seam_trace":
        radius_raw = data.get("seam_ring_radius_m")
        if radius_raw is None and ("seam_ring_tilt_deg" in data or "seam_circle_deg" in data):
            print(
                "[config] 警告: seam_ring_tilt_deg / seam_circle_deg 已废弃，"
                "接缝环改为柱-球接触处的 360° 圆周；未指定 seam_ring_radius_m 时使用 pillar_radius"
            )
        return SeamTraceTask(
            type=task_type,
            start_qpos=start_qpos,
            num_closest_pillars=int(data.get("num_closest_pillars", 2)),
            seam_ring_radius_m=float(radius_raw) if radius_raw is not None else None,
            samples_per_circle=int(data.get("samples_per_circle", 32)),
            tcp_offset=float(data.get("tcp_offset", 0.02)),
            ee_body=str(data.get("ee_body", "hand")),
            return_to_start=bool(data.get("return_to_start", True)),
            require_full_circle=bool(data.get("require_full_circle", True)),
        )

    raise ValueError(f"未知 task.type='{task_type}'")


def _parse_init(data: dict[str, Any]) -> InitConfig:
    return InitConfig(settle_steps=int(data.get("settle_steps", 30)))


def _parse_planning(data: dict[str, Any]) -> PlanningConfig:
    joint_names = tuple(str(j) for j in data.get("joint_names", []))
    if not joint_names:
        raise ValueError("planning.joint_names 不能为空")
    bridge_raw = data.get("bridge_max_iterations")
    return PlanningConfig(
        algorithm=str(data.get("algorithm", "rrt_connect")),
        joint_names=joint_names,
        step_size=float(data.get("step_size", 0.1)),
        max_iterations=int(data.get("max_iterations", 3000)),
        goal_bias=float(data.get("goal_bias", 0.1)),
        collision_check_resolution=int(data.get("collision_check_resolution", 5)),
        long_distance_threshold=float(data.get("long_distance_threshold", 0.12)),
        bridge_max_iterations=int(bridge_raw) if bridge_raw is not None else None,
        penetration_tolerance=float(data.get("penetration_tolerance", 0.001)),
    )


def _parse_execution(data: dict[str, Any]) -> ExecutionConfig:
    return ExecutionConfig(
        steps_per_waypoint=int(data.get("steps_per_waypoint", 8)),
        gui=bool(data.get("gui", True)),
        settle_steps=int(data.get("settle_steps", 50)),
        densify_max_joint_step=float(data.get("densify_max_joint_step", 0.025)),
        ctrl_settle_steps=int(data.get("ctrl_settle_steps", 60)),
        show_planned_path=bool(data.get("show_planned_path", True)),
        path_viz_mode=str(data.get("path_viz_mode", "full")),
        playback_speed=float(data.get("playback_speed", 1.0)),
    )


def load_pipeline_config(path: str | Path) -> PipelineConfig:
    config_path = Path(path).resolve()
    if not config_path.is_file():
        raise FileNotFoundError(f"配置文件不存在: {config_path}")

    with config_path.open("r", encoding="utf-8") as fh:
        raw = yaml.safe_load(fh)
    if not isinstance(raw, dict):
        raise ValueError(f"配置文件格式错误: {config_path}")

    version = int(raw.get("version", 1))
    name = str(raw.get("name", config_path.stem))

    return PipelineConfig(
        version=version,
        name=name,
        scene=_parse_scene(raw.get("scene", {})),
        init=_parse_init(raw.get("init", {})),
        task=_parse_task(raw.get("task", {})),
        planning=_parse_planning(raw.get("planning", {})),
        execution=_parse_execution(raw.get("execution", {})),
        raw=raw,
    )
