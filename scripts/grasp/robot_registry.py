"""Robot definitions for unified grasp scene loading."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import Literal

import numpy as np

from grasp.constants import GALBOT_XML

GALBOT_INIT_QPOS = np.array(
    [
        -1.00481327,
        -1.18772186,
        -0.39541832,
        -1.74358496,
        -1.34655425,
        -0.35969566,
        -0.98926903,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
    ],
    dtype=np.float64,
)

GALBOT_JOINT_NAMES = [
    "left_arm_joint1",
    "left_arm_joint2",
    "left_arm_joint3",
    "left_arm_joint4",
    "left_arm_joint5",
    "left_arm_joint6",
    "left_arm_joint7",
    "left_robotiq_left_joint_0",
    "left_robotiq_left_joint_1",
    "left_robotiq_left_joint_2",
    "left_robotiq_right_joint_0",
    "left_robotiq_right_joint_1",
    "left_robotiq_right_joint_2",
]


class RobotKind(str, Enum):
    LOCAL = "local"
    INTEGRATED = "integrated"
    COMPOSITE = "composite"


@dataclass(frozen=True)
class RobotConfig:
    robot_id: str
    label: str
    kind: RobotKind
    source: Literal["local", "menagerie", "robot_descriptions"] = "menagerie"
    description_name: str | None = None
    menagerie_xml: str | None = None
    arm_xml: str | None = None
    gripper_xml: str | None = None
    local_xml: Path | None = None
    init_qpos: np.ndarray | None = None
    init_joint_names: tuple[str, ...] = field(default_factory=tuple)
    init_ctrl_count: int | None = None
    camera_lookat: tuple[float, float, float] = (0.6, 0.0, 0.4)
    camera_distance: float = 2.2
    camera_azimuth: float = 135.0
    camera_elevation: float = -25.0


ROBOT_REGISTRY: dict[str, RobotConfig] = {
    "galbot": RobotConfig(
        robot_id="galbot",
        label="Galbot 左臂 + Robotiq（本地 Assignment2 资产）",
        kind=RobotKind.LOCAL,
        source="local",
        local_xml=GALBOT_XML,
        init_qpos=GALBOT_INIT_QPOS,
        init_joint_names=tuple(GALBOT_JOINT_NAMES),
        init_ctrl_count=8,
    ),
    "panda": RobotConfig(
        robot_id="panda",
        label="Franka Panda + Panda Gripper（Menagerie 一体）",
        kind=RobotKind.INTEGRATED,
        source="robot_descriptions",
        description_name="panda_mj_description",
        menagerie_xml="franka_emika_panda/panda.xml",
    ),
    "xarm7": RobotConfig(
        robot_id="xarm7",
        label="xArm7 + 自带夹爪（Menagerie 一体）",
        kind=RobotKind.INTEGRATED,
        source="robot_descriptions",
        description_name="xarm7_mj_description",
        menagerie_xml="ufactory_xarm7/xarm7.xml",
    ),
    "ur5e_robotiq": RobotConfig(
        robot_id="ur5e_robotiq",
        label="UR5e + Robotiq 2F-85（Menagerie 分体拼接）",
        kind=RobotKind.COMPOSITE,
        source="robot_descriptions",
        description_name="ur5e_mj_description",
        arm_xml="universal_robots_ur5e/ur5e.xml",
        gripper_xml="robotiq_2f85/2f85.xml",
    ),
    "iiwa14_robotiq": RobotConfig(
        robot_id="iiwa14_robotiq",
        label="KUKA iiwa14 + Robotiq 2F-85（Menagerie 分体拼接）",
        kind=RobotKind.COMPOSITE,
        source="robot_descriptions",
        description_name="iiwa14_mj_description",
        arm_xml="kuka_iiwa_14/iiwa14.xml",
        gripper_xml="robotiq_2f85/2f85.xml",
    ),
    "gen3_robotiq": RobotConfig(
        robot_id="gen3_robotiq",
        label="Kinova Gen3 + Robotiq 2F-85（Menagerie 分体拼接）",
        kind=RobotKind.COMPOSITE,
        source="robot_descriptions",
        description_name="gen3_mj_description",
        arm_xml="kinova_gen3/gen3.xml",
        gripper_xml="robotiq_2f85/2f85.xml",
    ),
    "sawyer": RobotConfig(
        robot_id="sawyer",
        label="Rethink Sawyer 单臂（Menagerie，无夹爪）",
        kind=RobotKind.INTEGRATED,
        source="robot_descriptions",
        description_name="sawyer_mj_description",
        menagerie_xml="rethink_robotics_sawyer/sawyer.xml",
    ),
}


def list_robots() -> list[str]:
    return list(ROBOT_REGISTRY.keys())


def get_robot_config(robot_id: str) -> RobotConfig:
    if robot_id not in ROBOT_REGISTRY:
        known = ", ".join(list_robots())
        raise KeyError(f"未知 robot='{robot_id}'，可选: {known}")
    return ROBOT_REGISTRY[robot_id]
