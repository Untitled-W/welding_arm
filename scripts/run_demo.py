"""MuJoCo 最小 demo：自由落体小球。"""
from __future__ import annotations

import argparse
from pathlib import Path

import mujoco
import mujoco.viewer

DEMO_XML = """
<mujoco model="demo">
  <option gravity="0 0 -9.81"/>
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3"/>
  </visual>
  <worldbody>
    <light pos="0 0 4" dir="0 0 -1"/>
    <geom name="floor" type="plane" size="2 2 0.1" rgba="0.85 0.85 0.85 1"/>
    <body name="ball" pos="0 0 1">
      <freejoint/>
      <geom type="sphere" size="0.08" rgba="0.2 0.6 1 1" mass="1"/>
    </body>
  </worldbody>
</mujoco>
"""


def main() -> None:
    parser = argparse.ArgumentParser(description="MuJoCo 内置 demo")
    parser.add_argument("--model", default=None, help="自定义 MJCF 路径")
    args = parser.parse_args()

    print(f"MuJoCo {mujoco.__version__}")
    if args.model:
        path = Path(args.model).expanduser().resolve()
        model = mujoco.MjModel.from_xml_path(str(path))
        print(f"已加载: {path}")
    else:
        model = mujoco.MjModel.from_xml_string(DEMO_XML)
        print("已加载内置 demo（自由落体小球）")

    data = mujoco.MjData(model)
    print("打开 GUI，关闭窗口退出 ...")
    mujoco.viewer.launch(model, data)


if __name__ == "__main__":
    main()
