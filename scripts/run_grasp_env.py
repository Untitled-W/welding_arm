"""抓取场景 GUI：机械臂 + 桌子 + 物体（统一 --robot 接口）。"""
from __future__ import annotations

import argparse
import time

import mujoco
import mujoco.viewer
import numpy as np

import _bootstrap  # noqa: F401

from grasp.constants import ASSETS_DIR, DEFAULT_OBJ_POSE
from grasp.robot_registry import get_robot_config, list_robots
from grasp.scene_builder import load_scene, reset_robot, settle


def random_obj_pose() -> np.ndarray:
    pose = DEFAULT_OBJ_POSE.copy()
    pose[:2, 3] += np.random.uniform(-0.05, 0.05, 2)
    yaw = np.random.uniform(-np.pi, np.pi)
    pose[:3, :3] = np.array(
        [
            [np.cos(yaw), -np.sin(yaw), 0],
            [np.sin(yaw), np.cos(yaw), 0],
            [0, 0, 1],
        ]
    )
    return pose


def main() -> None:
    robots = list_robots()
    parser = argparse.ArgumentParser(description="抓取场景 GUI")
    parser.add_argument(
        "--robot",
        default="galbot",
        choices=robots,
        help=f"机器人类型: {', '.join(robots)}",
    )
    parser.add_argument("--obj", default="power_drill", help="assets/obj 下的物体名")
    parser.add_argument("--headless", action="store_true", help="仅验证加载，不打开 GUI")
    parser.add_argument("--wait-steps", type=int, default=50, help="初始稳定仿真步数")
    parser.add_argument("--seed", type=int, default=None, help="物体随机位姿种子")
    parser.add_argument("--list-robots", action="store_true", help="列出 robot 并退出")
    args = parser.parse_args()

    if args.list_robots:
        for rid in robots:
            cfg = get_robot_config(rid)
            print(f"  {rid:16s} [{cfg.kind.value:10s}] {cfg.label}")
        return

    if args.seed is not None:
        np.random.seed(args.seed)

    if not ASSETS_DIR.is_dir():
        raise FileNotFoundError(f"资产目录不存在: {ASSETS_DIR}")

    robot_cfg = get_robot_config(args.robot)
    print(f"加载场景: robot={args.robot} ({robot_cfg.label})")
    print(f"物体: {args.obj}")

    model, data, robot_cfg = load_scene(
        robot_id=args.robot,
        obj_name=args.obj,
        obj_pose=random_obj_pose(),
    )
    print(f"模型 OK: nq={model.nq}, nu={model.nu}, nbody={model.nbody}")

    reset_robot(model, data, robot_cfg)
    settle(model, data, steps=args.wait_steps)

    if args.headless:
        print("headless 完成。")
        return

    print("打开 GUI（关闭窗口退出）...")
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = robot_cfg.camera_lookat
        viewer.cam.distance = robot_cfg.camera_distance
        viewer.cam.azimuth = robot_cfg.camera_azimuth
        viewer.cam.elevation = robot_cfg.camera_elevation
        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(model.opt.timestep)


if __name__ == "__main__":
    main()
