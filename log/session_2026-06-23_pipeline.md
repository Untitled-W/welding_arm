# Session 记录（Pipeline / 焊接）

## 当前 Session 路径

- **Transcript 目录**: `C:\Users\wangminqi\.cursor\projects\e-pku-semesters-year4-spring-2026-0226-welding-arm\agent-transcripts\637aceca-bd2f-49c7-8080-865b275be241\`
- **Transcript 文件**: `637aceca-bd2f-49c7-8080-865b275be241.jsonl`
- **项目工作区**: `E:\pku_semesters\year4_spring\2026-0226\welding_arm`
- **Session 起止**: 2026-06-23 21:19:37 — 22:54:16（CST，取自 transcript 文件创建/最后写入时间）

> **时间戳来源说明**：jsonl transcript 内无逐条消息时间字段；下表时间来自 transcript 文件时间、规划/执行验证时刻及 `MUJOCO_LOG.TXT` 修改时间（Windows 本地时区 = 中国标准时间 CST，UTC+8）。

---

## 本对话事项摘要（中国标准时间 CST）

| 时间 (CST) | 事项 |
|---|---|
| 2026-06-23 21:19:37 | Session 开始（承接 Menagerie 多构型抓取场景） |
| 2026-06-23 21:20+ | 调研 Motion Planning Benchmark（MotionBenchMaker、BARN、MoveIt 等）与焊接 demo 参考 |
| 2026-06-23 21:30+ | 模块化 **welding pipeline** 架构落地：`configs/` + `scripts/welding/` |
| 2026-06-23 21:40+ | RRT-Connect / 线性关节规划 + MuJoCo 碰撞检测 + IK 跟踪 |
| 2026-06-23 21:50+ | **球+四柱+接缝跟踪** 场景（`ball_pillar_support` / `seam_trace`） |
| 2026-06-23 22:00+ | 修复 `launch_pipeline.ps1`、Menagerie 关节名 `/joint1` 前缀、headless 规划验证 |
| 2026-06-23 22:05+ | 柱脚外伸 `base_outward_extra` 加长柱子；分离几何轴与接缝轴 |
| 2026-06-23 22:10+ | 执行器改为 **ArmController**（`data.ctrl`）；禁止瞬移 `qpos` |
| 2026-06-23 22:15+ | 强制远距离 **RRT 桥接**、全路径碰撞（仅球/柱）、碰撞感知 IK |
| 2026-06-23 22:25+ | **TCP 轨迹可视化**（`trajectory_viz.py`）+ `--preview-trajectory` |
| 2026-06-23 22:35+ | 轨迹分段 `seam`/`transfer`；默认 `path_viz_mode: full` 显示完整路径 |
| 2026-06-23 22:45+ | MuJoCo **Control 面板** 调速滑块 `playback_speed_ctrl`（0.05×—5×） |
| 2026-06-23 22:54:16 | 本 session transcript 最后一次更新 |

---

## 阶段分析

### 1. 规划 Benchmark 与 MoveIt 背景（Session 前半）

1. **机械臂规划 benchmark**：MotionBenchMaker（8 场景 × 5 机器人）、MoveIt Benchmark、OMPL.app 等。
2. **移动机器人**：BARN、Bench-MR、PathBench。
3. **焊接参考**：`baselines/UR10e_welding_demo`（MoveIt Hybrid Planning）；MuJoCo 生态偏 RL，纯规划 benchmark 较少。
4. **MoveIt ↔ MuJoCo**：URDF/MJCF 不一致、Planning Scene 与 worldbody 同步非 trivial；可选桥 `mujoco_ros2_control`。

### 2. 模块化 Pipeline 架构

```
configs/scenes/*.yaml
scripts/welding/
  config/       # schema + YAML loader
  env/          # 场景构建 + ball_pillar 预设
  planning/     # RRTConnect, LinearJoint, CollisionChecker, IkTracker
  tasks/        # seam_trace
  bridge/       # SimulationWorld, PlanExecutePipeline
  runtime/      # TrajectoryExecutor, ArmController, trajectory_viz
scripts/run_pipeline.py
scripts/launch_pipeline.ps1
```

**流程**：`initialize()` → `plan()` → `execute()`

**示例配置**：`configs/scenes/ball_pillar_seam_panda.yaml`

### 3. 球柱接缝场景与规划约束

1. **几何**：球 + 4 柱（45° 倾角），接触点在南纬 -45° 环；`seam_ring_on_sphere()` 生成接缝环。
2. **任务**：选距末端最近 2 柱，IK 采样接缝环，柱间/入环 **RRT 桥接**（失败则规划失败，禁止直连）。
3. **碰撞**：仅检测 `support_ball_geom` + `pillar_*_geom`；`penetration_tolerance` 过滤网格误报。
4. **IK**：`collision_ik.solve_collision_free_pose` 多 seed + TCP 外扩；`ee_body: link7`，`tcp_offset: 0.08`。
5. **柱长**：`base_outward_extra` 外伸柱脚；接缝轴仍用 `pillar_tilt_deg`，与几何柱脚分离。

### 4. 执行与控制

1. **ArmController**：经 Panda `actuator1–7` 写 `data.ctrl`，`mj_step` 物理跟踪，禁止 kinematic 瞬移。
2. **轨迹加密**：`densify_max_joint_step` 关节空间插值后再执行。
3. **调速**：场景内隐藏 `playback_speed_ctrl` 执行器，MuJoCo 右侧 **Control** 面板滑块实时调速；左上角 HUD 显示倍率。

### 5. 轨迹可视化

1. **模块**：`welding/runtime/trajectory_viz.py` — FK 计算 TCP 折线，胶囊段 + 采样点球。
2. **分段**：`PlanResult.path_segments` 标注 `seam`（橙色）/ `transfer`（淡灰 RRT）。
3. **模式**：`path_viz_mode: full | seam_only | transfer_only`；默认 **full**。
4. **用法**：
   - 仅预览：`-PreviewTrajectory`（静态，臂不动）
   - 预览+运动：不加 `-PreviewTrajectory`，`show_planned_path: true`

---

## 当前项目状态（Pipeline 增量）

| 模块 | 路径 | 说明 |
|---|---|---|
| 场景配置 | `configs/scenes/` | YAML 驱动 robot / preset / task / planning / execution |
| 焊接核心 | `scripts/welding/` | 环境、规划、任务、桥接、运行时 |
| 球柱预设 | `welding/env/presets/ball_pillar*.py` | 几何 + MuJoCo 场景注入 |
| 接缝任务 | `welding/tasks/seam_trace.py` | IK 环 + RRT 桥接 + 分段元数据 |
| 执行器 | `welding/runtime/executor.py` | 控制器跟踪 + 轨迹叠加 + 调速 |
| 轨迹渲染 | `welding/runtime/trajectory_viz.py` | TCP 路径 overlay |
| 调速 UI | `welding/env/playback_ui.py` | Control 面板滑块 |

**主场景**：`ball_pillar_seam_panda` — Panda + 球柱支撑 + 双柱接缝跟踪

**规划典型结果**：~498 waypoints（含 RRT transfer + 部分接缝环）

---

## 当前可用命令

```powershell
# 规划 + 执行（轨迹叠加 + Control 面板调速）
.\scripts\launch_pipeline.ps1 -Config configs\scenes\ball_pillar_seam_panda.yaml

# 仅规划
.\scripts\launch_pipeline.ps1 -Config configs\scenes\ball_pillar_seam_panda.yaml -PlanOnly

# 仅静态预览 TCP 轨迹（不执行运动）
.\scripts\launch_pipeline.ps1 -Config configs\scenes\ball_pillar_seam_panda.yaml -PreviewTrajectory

# 无 GUI 执行
.\scripts\launch_pipeline.ps1 -Config configs\scenes\ball_pillar_seam_panda.yaml -Headless
```

**Control 面板调速**：展开右侧 **Control** → 拖动 **`playback_speed_ctrl`**（0.05×—5×）。

---

## 遗留 / 注意事项

1. **Attach warning**：Menagerie attach 时 integrator 冲突 warning，目前可忽略。
2. **轨迹“乱”的来源**：`full` 模式下淡灰线为 RRT 转移路径，关节空间采样在 TCP 空间会显得曲折；橙色为接缝环。
3. **接缝 IK 覆盖率**：部分柱仅完成部分环（如 sample 5/9 处 IK 失败后用已有点）；可增大 `tcp_offset` 或调整 `seam_circle_deg` / 起始姿态。
4. **`-PreviewTrajectory` 与执行**：预览模式只画线不动臂；要看运动+轨迹需跑完整 pipeline（不加 `-PreviewTrajectory`）。
5. **未使用 ROS/MoveIt**：当前链路为纯 MuJoCo + Python；与 MoveIt 桥接仍为后续扩展项。

---

## 与上一 Session 关系

- **上一 Session 日志**：`log/session_2026-06-23.md`（MuJoCo GUI、Galbot 抓取、Menagerie 多 robot 统一加载）
- **本 Session**：在已有 `scripts/grasp/` 与 Menagerie 基础上，新增 **配置驱动焊接/规划 pipeline** 及球柱接缝 demo
