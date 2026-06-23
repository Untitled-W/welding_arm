"""配置驱动的规划+执行 pipeline 入口。"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import _bootstrap  # noqa: F401

from welding.bridge.pipeline import PlanExecutePipeline


def _default_config() -> Path:
    root = Path(__file__).resolve().parents[1]
    return root / "configs" / "scenes" / "grasp_panda.yaml"

def main() -> int:
    parser = argparse.ArgumentParser(description="welding_arm 模块化 pipeline")
    parser.add_argument(
        "--config",
        type=Path,
        default=_default_config(),
        help="场景/任务/规划 YAML 配置路径",
    )
    parser.add_argument("--headless", action="store_true", help="无 GUI 执行")
    parser.add_argument("--plan-only", action="store_true", help="仅规划，不执行")
    parser.add_argument(
        "--preview-trajectory",
        action="store_true",
        help="规划后在 MuJoCo 中渲染目标 TCP 轨迹（不执行运动）",
    )
    args = parser.parse_args()

    pipeline = PlanExecutePipeline.from_yaml(args.config)
    result = pipeline.run(
        headless=args.headless,
        plan_only=args.plan_only,
        preview_trajectory=args.preview_trajectory,
    )
    return 0 if result.success else 1


if __name__ == "__main__":
    sys.exit(main())
