"""Load robot MJCF via unified registry (local / integrated / composite)."""
from __future__ import annotations

import os
from contextlib import contextmanager
from pathlib import Path

import mujoco

from grasp.menagerie_paths import resolve_description_xml, resolve_menagerie_xml
from grasp.robot_registry import RobotConfig, RobotKind


@contextmanager
def _work_dir(path: Path):
    old = os.getcwd()
    os.chdir(path)
    try:
        yield
    finally:
        os.chdir(old)


def load_robot_spec(config: RobotConfig) -> mujoco.MjSpec:
    if config.kind == RobotKind.LOCAL:
        return _load_local_spec(config)
    if config.kind == RobotKind.INTEGRATED:
        return _load_integrated_spec(config)
    if config.kind == RobotKind.COMPOSITE:
        return _load_composite_spec(config)
    raise ValueError(f"未知 RobotKind: {config.kind}")


def _load_local_spec(config: RobotConfig) -> mujoco.MjSpec:
    xml_path = config.local_xml
    if xml_path is None or not xml_path.is_file():
        raise FileNotFoundError(f"本地机器人 MJCF 不存在: {xml_path}")
    with _work_dir(xml_path.parent):
        return mujoco.MjSpec.from_file(xml_path.name)


def _load_integrated_spec(config: RobotConfig) -> mujoco.MjSpec:
    xml_path = _resolve_xml_path(config, fallback=config.menagerie_xml)
    with _work_dir(xml_path.parent):
        return mujoco.MjSpec.from_file(xml_path.name)


def _absolutize_mesh_files(spec: mujoco.MjSpec, model_dir: Path) -> None:
    assets_dir = model_dir / "assets"
    for mesh in spec.meshes:
        if not mesh.file:
            continue
        mesh_path = Path(mesh.file)
        if mesh_path.is_absolute():
            continue
        resolved = (
            assets_dir / mesh_path.name
            if mesh_path.parent == Path(".")
            else model_dir / mesh_path
        )
        mesh.file = str(resolved.resolve())


def _load_composite_spec(config: RobotConfig) -> mujoco.MjSpec:
    if not config.arm_xml or not config.gripper_xml:
        raise ValueError(f"分体机器人缺少 arm/gripper 路径: {config.robot_id}")

    arm_path = resolve_menagerie_xml(config.arm_xml)
    gripper_path = resolve_menagerie_xml(config.gripper_xml)

    with _work_dir(arm_path.parent):
        arm_spec = mujoco.MjSpec.from_file(arm_path.name)
    with _work_dir(gripper_path.parent):
        gripper_spec = mujoco.MjSpec.from_file(gripper_path.name)
    _absolutize_mesh_files(gripper_spec, gripper_path.parent)

    try:
        site = arm_spec.site("attachment_site")
    except KeyError as exc:
        raise RuntimeError(
            f"机械臂 {config.arm_xml} 缺少 attachment_site，无法挂载夹爪"
        ) from exc

    arm_spec.attach(gripper_spec, site=site, prefix="robotiq_")
    return arm_spec


def _resolve_xml_path(config: RobotConfig, fallback: str | None) -> Path:
    if config.description_name and fallback:
        return resolve_description_xml(config.description_name, fallback)
    if fallback:
        return resolve_menagerie_xml(fallback)
    raise ValueError(f"机器人 {config.robot_id} 未配置 MJCF 路径")
