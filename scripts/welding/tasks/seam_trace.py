"""Seam tracing task: follow ball-pillar junction rings."""
from __future__ import annotations

import mujoco
import numpy as np

from welding.bridge.world import SimulationWorld
from welding.config.schema import BallPillarPreset, SeamTraceTask
from welding.env.presets.ball_pillar import BallPillarParams, compute_pillar_layout, seam_junction_ring
from welding.planning.collision_ik import solve_collision_free_pose
from welding.planning.ik_tracker import IkTracker
from welding.planning.path_utils import append_segment
from welding.planning.rrt_connect import RRTConnectPlanner
from welding.planning.types import PathSegment, PlanResult


def _resolve_body_id(model: mujoco.MjModel, name: str) -> int:
    for candidate in (name, f"/{name.lstrip('/')}", name.lstrip("/")):
        body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, candidate)
        if body_id >= 0:
            return body_id
    for body_id in range(model.nbody):
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
        if bname.endswith(name) or bname.endswith(f"/{name}"):
            return body_id
    raise KeyError(f"找不到 body: {name}")


def _reference_point(world: SimulationWorld, ee_body: str) -> np.ndarray:
    mujoco.mj_forward(world.model, world.data)
    body_id = _resolve_body_id(world.model, ee_body)
    return world.data.xpos[body_id].copy()


def _make_bridge_planner(world: SimulationWorld) -> RRTConnectPlanner:
    planning = world.config.planning
    max_iters = planning.bridge_max_iterations or planning.max_iterations
    return RRTConnectPlanner(
        step_size=planning.step_size,
        max_iterations=max_iters,
        goal_bias=planning.goal_bias,
        collision_resolution=planning.collision_check_resolution,
    )


def _record_segment(
    segments: list[PathSegment],
    kind: str,
    start: int,
    end: int,
) -> None:
    if end < start:
        return
    if segments and segments[-1].kind == kind and segments[-1].end + 1 == start:
        segments[-1] = PathSegment(kind, segments[-1].start, end)
    else:
        segments.append(PathSegment(kind, start, end))


def _seam_ring_radius(task: SeamTraceTask, preset: BallPillarPreset) -> float:
    if task.seam_ring_radius_m is not None:
        return float(task.seam_ring_radius_m)
    return float(preset.pillar_radius)


def _solve_full_ring(
    tracker: IkTracker,
    checker,
    positions: np.ndarray,
    normals: np.ndarray,
    tangents: np.ndarray,
    task: SeamTraceTask,
    seed_q: np.ndarray,
) -> list[np.ndarray] | None:
    ring_q: list[np.ndarray] = []
    for i in range(len(positions)):
        target_pos = positions[i] + normals[i] * task.tcp_offset
        q = solve_collision_free_pose(
            tracker,
            checker,
            target_pos,
            normals[i],
            tangents[i],
            seed_q=ring_q[-1] if ring_q else seed_q,
            max_attempts=64,
            seed_noise=0.55,
            normal=normals[i],
            tcp_offset_sweep=0.10,
            tcp_offset_steps=10,
        )
        if q is None:
            return None
        ring_q.append(q)
    return ring_q


def _append_transfer(
    waypoints: list[np.ndarray],
    goal_q: np.ndarray,
    binding,
    bridge_planner,
    checker,
    planning,
    path_segments: list[PathSegment],
) -> tuple[bool, str]:
    seg_start = len(waypoints)
    ok, msg, kind = append_segment(
        waypoints,
        goal_q,
        binding,
        bridge_planner,
        checker,
        long_distance_threshold=planning.long_distance_threshold,
        collision_resolution=planning.collision_check_resolution,
        force_plan=True,
    )
    if not ok:
        return False, msg
    _record_segment(path_segments, kind, seg_start, len(waypoints) - 1)
    return True, ""


def _append_waypoint_with_bridge(
    waypoints: list[np.ndarray],
    goal_q: np.ndarray,
    binding,
    bridge_planner,
    checker,
    planning,
    path_segments: list[PathSegment],
    *,
    prefer_seam: bool,
) -> tuple[bool, str, str]:
    seg_start = len(waypoints)
    ok, msg, kind = append_segment(
        waypoints,
        goal_q,
        binding,
        bridge_planner,
        checker,
        long_distance_threshold=planning.long_distance_threshold,
        collision_resolution=planning.collision_check_resolution,
        force_plan=not prefer_seam,
    )
    if not ok and prefer_seam:
        ok, msg, kind = append_segment(
            waypoints,
            goal_q,
            binding,
            bridge_planner,
            checker,
            long_distance_threshold=planning.long_distance_threshold,
            collision_resolution=planning.collision_check_resolution,
            force_plan=True,
        )
    if not ok:
        return False, msg, "transfer"
    if kind == "seam" or prefer_seam:
        if path_segments and path_segments[-1].kind == "seam" and path_segments[-1].end + 1 == seg_start:
            path_segments[-1] = PathSegment("seam", path_segments[-1].start, len(waypoints) - 1)
        else:
            _record_segment(path_segments, "seam", seg_start, len(waypoints) - 1)
        return True, "", "seam"
    _record_segment(path_segments, kind, seg_start, len(waypoints) - 1)
    return True, "", kind


def _append_closed_seam_ring(
    waypoints: list[np.ndarray],
    ring_q: list[np.ndarray],
    binding,
    bridge_planner,
    checker,
    planning,
    path_segments: list[PathSegment],
) -> tuple[bool, str]:
    """Trace one full closed circle: already at ring_q[0], visit ring_q[1..n-1], return to ring_q[0]."""
    seam_start = len(waypoints)
    closed = ring_q[1:] + [ring_q[0]]
    for q in closed:
        ok, msg, _ = _append_waypoint_with_bridge(
            waypoints,
            q,
            binding,
            bridge_planner,
            checker,
            planning,
            path_segments,
            prefer_seam=True,
        )
        if not ok:
            return False, f"接缝环内路径失败: {msg}"

    if not path_segments or path_segments[-1].kind != "seam" or path_segments[-1].start != seam_start:
        _record_segment(path_segments, "seam", seam_start, len(waypoints) - 1)
    else:
        path_segments[-1] = PathSegment("seam", seam_start, len(waypoints) - 1)
    return True, ""


def plan_seam_trace(
    world: SimulationWorld,
    task: SeamTraceTask,
    preset: BallPillarPreset,
    table_z: float,
) -> PlanResult:
    params = BallPillarParams(
        ball_center=preset.ball_center,
        ball_radius=preset.ball_radius,
        table_z=table_z,
        pillar_radius=preset.pillar_radius,
        latitude_deg=preset.latitude_deg,
        pillar_tilt_deg=preset.pillar_tilt_deg,
        num_pillars=preset.num_pillars,
        azimuth_offset_deg=preset.azimuth_offset_deg,
        base_outward_extra=preset.base_outward_extra,
    )
    center, pillars = compute_pillar_layout(params)
    ref = _reference_point(world, task.ee_body)
    ring_radius_m = _seam_ring_radius(task, preset)

    ranked = sorted(pillars, key=lambda p: float(np.linalg.norm(p.contact - ref)))
    selected = ranked[: task.num_closest_pillars]
    print(
        "[seam_trace] 任务顺序: 起点"
        + "".join(f" → 柱#{p.index}绕接缝一圈" for p in selected)
        + (" → 回起点" if task.return_to_start else "")
    )
    print(
        "[seam_trace] 选中柱子: "
        + ", ".join(f"#{p.index} (az={p.azimuth_deg:.0f}°)" for p in selected)
    )
    print(f"[seam_trace] 接缝环半径: {ring_radius_m:.4f} m（柱-球接触处 360° 圆周）")

    checker = world.make_collision_checker()
    bridge_planner = _make_bridge_planner(world)
    planning = world.config.planning
    binding = world.binding
    home_q = world.get_start_q().copy()

    tracker = IkTracker(
        world.model,
        world.data,
        binding,
        ee_body_name=task.ee_body,
    )
    waypoints: list[np.ndarray] = [home_q.copy()]
    path_segments: list[PathSegment] = []

    for pillar in selected:
        positions, normals, tangents = seam_junction_ring(
            center=center,
            ball_radius=preset.ball_radius,
            contact=pillar.contact,
            pillar_axis=pillar.axis,
            ring_radius_m=ring_radius_m,
            samples=task.samples_per_circle,
        )

        ring_q = _solve_full_ring(tracker, checker, positions, normals, tangents, task, waypoints[-1])
        if ring_q is None or (task.require_full_circle and len(ring_q) < task.samples_per_circle):
            got = 0 if ring_q is None else len(ring_q)
            return PlanResult(
                success=False,
                message=f"柱子 #{pillar.index} 无法完成整圈接缝 IK ({got}/{task.samples_per_circle})",
                planner_name="seam_trace",
                waypoints=waypoints,
                path_segments=path_segments,
            )

        print(f"[seam_trace] 柱 #{pillar.index}: 整圈 {len(ring_q)} 点 IK 完成，RRT 入环")

        ok, msg = _append_transfer(
            waypoints, ring_q[0], binding, bridge_planner, checker, planning, path_segments
        )
        if not ok:
            return PlanResult(
                success=False,
                message=f"柱子 #{pillar.index} 入环 RRT 失败: {msg}",
                planner_name="seam_trace",
                waypoints=waypoints,
                path_segments=path_segments,
            )

        ok, msg = _append_closed_seam_ring(
            waypoints, ring_q, binding, bridge_planner, checker, planning, path_segments
        )
        if not ok:
            return PlanResult(
                success=False,
                message=f"柱子 #{pillar.index} 绕环失败: {msg}",
                planner_name="seam_trace",
                waypoints=waypoints,
                path_segments=path_segments,
            )
        print(f"[seam_trace] 柱 #{pillar.index}: 绕接缝一圈完成")

    if task.return_to_start:
        print("[seam_trace] RRT 返回起点")
        ok, msg = _append_transfer(
            waypoints, home_q, binding, bridge_planner, checker, planning, path_segments
        )
        if not ok:
            return PlanResult(
                success=False,
                message=f"返回起点 RRT 失败: {msg}",
                planner_name="seam_trace",
                waypoints=waypoints,
                path_segments=path_segments,
            )

    return PlanResult(
        success=True,
        waypoints=waypoints,
        planner_name="seam_trace",
        message=(
            f"完成 {len(selected)} 条整圈接缝"
            + ("并返回起点" if task.return_to_start else "")
        ),
        path_segments=path_segments,
    )
