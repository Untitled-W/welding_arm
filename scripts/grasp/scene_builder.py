"""Build grasp scene with unified robot loading (Galbot / Menagerie)."""
from __future__ import annotations

import os
from pathlib import Path

import mujoco
import numpy as np

from grasp.constants import (
    ASSETS_DIR,
    DEFAULT_OBJ_POSE,
    TABLE_CENTER_Z,
    TABLE_HALF_THICKNESS,
)
from grasp.math_utils import mat2quat
from grasp.menagerie_paths import ensure_menagerie_root, resolve_menagerie_xml
from grasp.robot_loader import load_robot_spec
from grasp.robot_registry import RobotConfig, RobotKind, get_robot_config, list_robots


def _quat_wxyz(rot: np.ndarray) -> list[float]:
    return mat2quat(rot).tolist()


def list_decompose_meshes(obj_name: str) -> list[Path]:
    decompose_dir = ASSETS_DIR / "obj" / obj_name / "decompose"
    paths = sorted(decompose_dir.glob("decomposed_*.obj"))
    if not paths:
        raise FileNotFoundError(f"未找到物体凸分解网格: {decompose_dir}")
    return paths


def _add_scene_props(spec: mujoco.MjSpec) -> None:
    spec.worldbody.add_geom(
        name="ground",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.0, 0.0, -0.05],
        size=[1.0, 1.0, 0.05],
        rgba=[0.55, 0.55, 0.55, 1.0],
    )
    spec.worldbody.add_geom(
        name="table",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.8, 0.0, TABLE_CENTER_Z],
        size=[0.6, 1.0, TABLE_HALF_THICKNESS],
        rgba=[0.72, 0.55, 0.35, 1.0],
    )


def _add_object(spec: mujoco.MjSpec, obj_name: str, obj_pose: np.ndarray) -> None:
    decompose_paths = list_decompose_meshes(obj_name)
    visual_mesh = ASSETS_DIR / "obj" / obj_name / "single.obj"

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


def build_scene_spec(
    robot_id: str = "galbot",
    obj_name: str = "power_drill",
    obj_pose: np.ndarray | None = None,
) -> tuple[mujoco.MjSpec, RobotConfig]:
    if obj_pose is None:
        obj_pose = DEFAULT_OBJ_POSE.copy()

    robot_cfg = get_robot_config(robot_id)
    robot_spec = load_robot_spec(robot_cfg)

    scene = mujoco.MjSpec()
    scene.modelname = f"grasp_scene_{robot_id}"
    scene.compiler.degree = False
    scene.compiler.autolimits = True
    scene.option.impratio = 30

    _add_scene_props(scene)
    _add_object(scene, obj_name, obj_pose)

    frame = scene.worldbody.add_frame()
    scene.attach(robot_spec, frame=frame)
    return scene, robot_cfg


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


def load_scene(
    robot_id: str = "galbot",
    obj_name: str = "power_drill",
    obj_pose: np.ndarray | None = None,
) -> tuple[mujoco.MjModel, mujoco.MjData, RobotConfig]:
    spec, robot_cfg = build_scene_spec(
        robot_id=robot_id,
        obj_name=obj_name,
        obj_pose=obj_pose,
    )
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


def reset_robot(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    robot_cfg: RobotConfig,
) -> None:
    reset = False

    key_home = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    if key_home >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key_home)
        reset = True

    if not reset and robot_cfg.init_qpos is not None:
        for joint_name, value in zip(
            robot_cfg.init_joint_names,
            robot_cfg.init_qpos,
        ):
            joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
            if joint_id < 0:
                continue
            adr = model.jnt_qposadr[joint_id]
            data.qpos[adr] = value
        if robot_cfg.init_ctrl_count:
            n = min(robot_cfg.init_ctrl_count, model.nu)
            data.ctrl[:n] = robot_cfg.init_qpos[:n]
        reset = True

    if not reset and model.nkey > 0:
        mujoco.mj_resetDataKeyframe(model, data, 0)
        reset = True

    data.qvel[:] = 0.0
    mujoco.mj_forward(model, data)


def settle(model: mujoco.MjModel, data: mujoco.MjData, steps: int = 50) -> None:
    for _ in range(steps):
        mujoco.mj_step(model, data)


__all__ = [
    "ASSETS_DIR",
    "DEFAULT_OBJ_POSE",
    "build_scene_spec",
    "list_robots",
    "load_scene",
    "reset_robot",
    "settle",
]
