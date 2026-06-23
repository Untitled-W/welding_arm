"""检查 hw2 环境中 MuJoCo / GLFW 是否可用。"""
from __future__ import annotations

import argparse

import glfw
import mujoco


def main() -> int:
    parser = argparse.ArgumentParser(description="MuJoCo 环境自检")
    parser.add_argument("--gui", action="store_true", help="弹出查看器窗口")
    args = parser.parse_args()

    print(f"MuJoCo  {mujoco.__version__}")
    glfw.init()
    print(f"GLFW    {glfw.get_version()}")
    glfw.terminate()

    xml = """
    <mujoco><worldbody>
      <geom type="sphere" size="0.1"/>
    </worldbody></mujoco>
    """
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    print(f"Model   nq={model.nq}")

    if args.gui:
        print("启动 GUI ...")
        mujoco.viewer.launch(model, data)
    else:
        print("自检通过（加 --gui 可测试窗口）。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
