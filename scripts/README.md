# scripts 目录说明

## 模块化架构

```
scripts/
├── welding/                    # 核心模块化包
│   ├── config/                 # (1) 配置语言：schema + YAML loader
│   ├── env/                    # (1) 环境构建：按配置组装 MuJoCo 场景
│   ├── planning/               # (2) 动作规划：碰撞检测 + planner 插件
│   ├── bridge/                 # 桥接：World + PlanExecutePipeline
│   └── runtime/                # 轨迹执行（MuJoCo 仿真步进 / GUI）
├── grasp/                      # 遗留抓取库（robot 注册、Menagerie 加载）
├── run_pipeline.py             # 配置驱动：规划 + 执行
├── run_grasp_env.py            # 旧 GUI 入口（仍可用）
└── launch_pipeline.ps1
```

项目根目录 `configs/` 存放场景 YAML，见 [configs/README.md](../configs/README.md)。

## 数据流（桥接层）

```
YAML 配置
  → build_simulation()（仅编译场景）
  → initialize()（reset + start_qpos + 物体稳定）
  → PlanRequest（start_qpos → goal_qpos）
  → MotionPlanner（rrt_connect / linear_joint）
  → PlanResult（waypoints）
  → TrajectoryExecutor（仿真执行）
```

## 常用命令

```powershell
# 模块化 pipeline（推荐）
.\scripts\launch_pipeline.ps1 -Config configs\scenes\grasp_panda.yaml
.\scripts\launch_pipeline.ps1 -Config configs\scenes\grasp_galbot.yaml -Headless
conda run -n hw2 python scripts\run_pipeline.py --config configs\scenes\grasp_panda.yaml --plan-only

# 旧抓取 GUI
.\scripts\launch_grasp.ps1
.\scripts\launch_grasp.ps1 -Robot panda

# 环境自检
conda run -n hw2 python scripts\check_env.py
```

## 扩展指南

| 想扩展 | 改哪里 |
|--------|--------|
| 新场景/物体/任务 | 新增 `configs/scenes/*.yaml` |
| 新 planner | `welding/planning/` 实现 `plan()` + 注册到 `registry.py` |
| 新 task 类型 | `schema.py` + `world.build_plan_request()` |
| 新 robot | `grasp/robot_registry.py`（env 模块复用） |
