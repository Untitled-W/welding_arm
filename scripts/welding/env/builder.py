"""Config-driven MuJoCo scene construction."""
from __future__ import annotations

import os
from pathlib import Path

import mujoco
import numpy as np

from grasp.constants import ASSETS_DIR
from grasp.menagerie_paths import ensure_menagerie_root, resolve_menagerie_xml
from grasp.robot_loader import load_robot_spec
from grasp.robot_registry import RobotConfig, RobotKind, get_robot_config
from grasp.scene_builder import list_decompose_meshes, reset_robot
from welding.config.schema import PipelineConfig, PoseSpec
from welding.env.playback_ui import add_playback_speed_control
from welding.env.presets.ball_pillar_scene import add_ball_pillar_support
from welding.utils.math_utils import mat2quat, pose_spec_to_matrix


def _quat_wxyz(rot: np.ndarray) -> list[float]:
    return mat2quat(rot).tolist()


def _add_ground(spec: mujoco.MjSpec) -> None:
    spec.worldbody.add_geom(
        name="ground",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.0, 0.0, -0.05],
        size=[1.0, 1.0, 0.05],
        rgba=[0.55, 0.55, 0.55, 1.0],
    )


def _add_table(spec: mujoco.MjSpec, center: tuple[float, float, float], half_size: tuple[float, float, float]) -> None:
    spec.worldbody.add_geom(
        name="table",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=list(center),
        size=list(half_size),
        rgba=[0.72, 0.55, 0.35, 1.0],
    )


def _add_object(spec: mujoco.MjSpec, obj_name: str, asset: str, pose: PoseSpec) -> None:
    obj_pose = pose_spec_to_matrix(pose.position, pose.euler_deg)
    decompose_paths = list_decompose_meshes(asset)
    visual_mesh = ASSETS_DIR / "obj" / asset / "single.obj"

    body = spec.worldbody.add_body(
        name=obj_name,
        pos=obj_pose[:3, 3].tolist(),
        quat=_quat_wxyz(obj_pose[:3, :3]),
    )
    body.add_freejoint()

    if visual_mesh.is_file():
        mesh_name = f"{obj_name}_visual"
        spec.add_mesh(name=mesh_name, file=str(visual_mesh.resolve()))
        body.add_geom(
            name=mesh_name,
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=mesh_name,
            contype=0,
            conaffinity=0,
            group=1,
            rgba=[1.0, 1.0, 1.0, 1.0],
        )

    for i, mesh_path in enumerate(decompose_paths):
        mesh_name = f"{obj_name}_collision_{i}"
        spec.add_mesh(name=mesh_name, file=str(mesh_path.resolve()))
        body.add_geom(
            name=mesh_name,
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=mesh_name,
            condim=6,
            rgba=[0.75, 0.75, 0.75, 1.0],
        )


def build_scene_spec(config: PipelineConfig) -> tuple[mujoco.MjSpec, RobotConfig]:
    scene_cfg = config.scene
    robot_cfg = get_robot_config(scene_cfg.robot.id)
    robot_spec = load_robot_spec(robot_cfg)

    spec = mujoco.MjSpec()
    spec.modelname = config.name
    spec.compiler.degree = False
    spec.compiler.autolimits = True
    spec.option.impratio = 30

    _add_ground(spec)
    table = scene_cfg.layout.table
    _add_table(spec, table.center, table.half_size)
    table_top_z = table.center[2] + table.half_size[2]

    if scene_cfg.preset == "ball_pillar_support":
        if scene_cfg.preset_params is None:
            raise ValueError("scene.preset=ball_pillar_support 需要 preset_params")
        add_ball_pillar_support(spec, scene_cfg.preset_params, table_top_z)

    for obj in scene_cfg.objects:
        _add_object(spec, obj.name, obj.asset, obj.pose)

    frame = spec.worldbody.add_frame()
    spec.attach(robot_spec, frame=frame)
    add_playback_speed_control(spec)
    return spec, robot_cfg


def _compile_workdir(robot_cfg: RobotConfig) -> Path | None:
    if robot_cfg.kind == RobotKind.LOCAL and robot_cfg.local_xml is not None:
        return robot_cfg.local_xml.parent
    if robot_cfg.menagerie_xml:
        return resolve_menagerie_xml(robot_cfg.menagerie_xml).parent
    if robot_cfg.arm_xml:
        return resolve_menagerie_xml(robot_cfg.arm_xml).parent
    if robot_cfg.source in ("menagerie", "robot_descriptions"):
        return ensure_menagerie_root()
    return None


def build_simulation(config: PipelineConfig) -> tuple[mujoco.MjModel, mujoco.MjData, RobotConfig]:
    spec, robot_cfg = build_scene_spec(config)
    workdir = _compile_workdir(robot_cfg)
    old_cwd = os.getcwd()
    try:
        if workdir is not None:
            os.chdir(workdir)
        model = spec.compile()
    finally:
        os.chdir(old_cwd)
    data = mujoco.MjData(model)
    return model, data, robot_cfg
