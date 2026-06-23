# 场景与任务配置

项目用 YAML 描述 **环境 + 任务 + 规划器 + 执行参数**，由 `scripts/run_pipeline.py` 加载。

## 配置结构

```yaml
version: 1
name: <场景名>

scene:
  robot:
    id: panda                    # 见 grasp.robot_registry
  layout:
    table: { center: [x,y,z], half_size: [hx,hy,hz] }
  objects:
    - name: power_drill
      asset: power_drill         # assets/obj/<asset>/
      pose:
        position: [x, y, z]
        euler_deg: [roll, pitch, yaw]   # 可选，度

task:
  type: joint_goal               # 当前支持 joint_goal
  start_qpos:                    # 规划起点（必须先初始化到此位姿）
    joint1: 0.0
    joint2: -0.785
  goal_qpos:                     # 规划终点
    joint1: 0.35
    joint2: -0.55

init:
  settle_steps: 30               # 初始化后稳定物体（固定手臂关节）

planning:
  algorithm: rrt_connect         # linear_joint | rrt_connect
  joint_names: [joint1, ...]     # 参与规划的关节
  step_size: 0.15                # RRT 扩展步长（弧度）
  max_iterations: 3000
  goal_bias: 0.1

execution:
  steps_per_waypoint: 8
  gui: true
```

## 球 + 四柱支撑场景（接缝跟踪）

`configs/scenes/ball_pillar_seam_panda.yaml`

- 球体由 **4 根 45° 斜柱** 支撑
- 接触点位于球面 **南纬 45°** 环上（下半球），四等分分布
- 任务 `seam_trace`：自动选取**距夹爪最近的两根柱**，沿柱-球接缝各转一圈

```powershell
.\scripts\launch_pipeline.ps1 -Config configs\scenes\ball_pillar_seam_panda.yaml
```

可调参数：`seam_circle_deg`（接缝环角度半径）、`samples_per_circle`、`tcp_offset`（夹爪离球面偏移）


```powershell
conda run -n hw2 python scripts\run_pipeline.py --config configs\scenes\grasp_panda.yaml --headless
.\scripts\launch_pipeline.ps1 -Config configs\scenes\grasp_panda.yaml
```
