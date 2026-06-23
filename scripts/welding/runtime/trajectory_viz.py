"""Visualize planned end-effector trajectories in MuJoCo viewer."""
from __future__ import annotations

import time
from typing import TYPE_CHECKING, Literal

import mujoco
import numpy as np

from welding.planning.types import PathSegment

if TYPE_CHECKING:
    from welding.bridge.world import SimulationWorld

PathVizMode = Literal["seam_only", "transfer_only", "full"]


def resolve_body_id(model: mujoco.MjModel, name: str) -> int:
    for candidate in (name, f"/{name.lstrip('/')}", name.lstrip("/")):
        body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, candidate)
        if body_id >= 0:
            return body_id
    for body_id in range(model.nbody):
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
        if bname.endswith(name) or bname.endswith(f"/{name}"):
            return body_id
    raise KeyError(f"找不到 body: {name}")


def _task_viz_params(world: SimulationWorld) -> tuple[str, float]:
    task = world.config.task
    ee_body = getattr(task, "ee_body", "link7")
    tcp_offset = float(getattr(task, "tcp_offset", 0.0))
    return ee_body, tcp_offset


def _fk_tcp_points(
    world: SimulationWorld,
    waypoints: list[np.ndarray],
    indices: range,
    *,
    ee_body: str,
    tcp_offset: float,
) -> np.ndarray:
    model, data, binding = world.model, world.data, world.binding
    body_id = resolve_body_id(model, ee_body)
    points: list[np.ndarray] = []

    for idx in indices:
        q = np.asarray(waypoints[idx], dtype=np.float64)
        for local_i, qpos_adr in enumerate(binding.qpos_indices):
            data.qpos[qpos_adr] = q[local_i]
        data.qvel[:] = 0.0
        mujoco.mj_forward(model, data)
        pos = data.xpos[body_id].copy()
        if tcp_offset != 0.0:
            z_axis = data.xmat[body_id].reshape(3, 3)[:, 2]
            pos = pos + z_axis * tcp_offset
        points.append(pos)

    if not points:
        return np.zeros((0, 3), dtype=np.float64)
    return np.stack(points, axis=0)


def _filter_segments(
    segments: list[PathSegment],
    mode: PathVizMode,
) -> list[PathSegment]:
    if mode == "full":
        return segments
    want = "seam" if mode == "seam_only" else "transfer"
    return [seg for seg in segments if seg.kind == want]


def compute_tcp_polylines(
    world: SimulationWorld,
    waypoints: list[np.ndarray],
    *,
    ee_body: str,
    tcp_offset: float = 0.0,
    path_segments: list[PathSegment] | None = None,
    mode: PathVizMode = "full",
) -> list[tuple[np.ndarray, str]]:
    """Return separate TCP polylines per segment (no cross-segment chords)."""
    if not waypoints:
        return []

    qpos_saved = world.data.qpos.copy()
    polylines: list[tuple[np.ndarray, str]] = []

    try:
        if path_segments:
            for seg in _filter_segments(path_segments, mode):
                pts = _fk_tcp_points(
                    world,
                    waypoints,
                    range(seg.start, seg.end + 1),
                    ee_body=ee_body,
                    tcp_offset=tcp_offset,
                )
                if len(pts) >= 2:
                    polylines.append((pts, seg.kind))
            return polylines

        pts = _fk_tcp_points(world, waypoints, range(len(waypoints)), ee_body=ee_body, tcp_offset=tcp_offset)
        if len(pts) >= 2:
            polylines.append((pts, "full"))
        return polylines
    finally:
        world.data.qpos[:] = qpos_saved
        world.data.qvel[:] = 0.0
        mujoco.mj_forward(world.model, world.data)


class TrajectoryPathOverlay:
    """Draw TCP polylines; seam and transfer use different colors."""

    STYLES = {
        "seam": {
            "rgba": (1.0, 0.38, 0.08, 0.92),
            "width": 0.005,
            "marker_rgba": (0.15, 0.85, 1.0, 0.9),
            "marker_size": 0.009,
        },
        "transfer": {
            "rgba": (0.15, 0.92, 0.35, 0.95),
            "width": 0.004,
            "marker_rgba": (0.95, 1.0, 0.2, 0.95),
            "marker_size": 0.007,
        },
        "full": {
            "rgba": (1.0, 0.38, 0.08, 0.88),
            "width": 0.004,
            "marker_rgba": (0.15, 0.85, 1.0, 0.9),
            "marker_size": 0.008,
        },
    }

    def draw_polylines(self, viewer, polylines: list[tuple[np.ndarray, str]]) -> None:
        scn = viewer.user_scn
        scn.ngeom = 0
        identity = np.eye(3).reshape(-1)

        for points, kind in polylines:
            style = self.STYLES.get(kind, self.STYLES["full"])
            rgba = np.array(style["rgba"], dtype=np.float32)
            marker_rgba = np.array(style["marker_rgba"], dtype=np.float32)

            for i in range(len(points) - 1):
                if scn.ngeom >= scn.maxgeom:
                    return
                geom = scn.geoms[scn.ngeom]
                size = np.zeros(3, dtype=np.float64)
                pos = np.zeros(3, dtype=np.float64)
                mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, size, pos, identity, rgba)
                mujoco.mjv_connector(
                    geom,
                    mujoco.mjtGeom.mjGEOM_CAPSULE,
                    style["width"],
                    points[i],
                    points[i + 1],
                )
                scn.ngeom += 1

            marker_stride = max(1, len(points) // 16)
            for i in range(0, len(points), marker_stride):
                if scn.ngeom >= scn.maxgeom:
                    return
                geom = scn.geoms[scn.ngeom]
                size = np.array([style["marker_size"], 0.0, 0.0], dtype=np.float64)
                mujoco.mjv_initGeom(
                    geom,
                    mujoco.mjtGeom.mjGEOM_SPHERE,
                    size,
                    points[i],
                    identity,
                    marker_rgba,
                )
                scn.ngeom += 1


def preview_trajectory(
    world: SimulationWorld,
    waypoints: list[np.ndarray],
    robot_cfg,
    *,
    path_segments: list[PathSegment] | None = None,
    mode: PathVizMode = "full",
) -> None:
    """Open MuJoCo viewer showing planned TCP path."""
    ee_body, tcp_offset = _task_viz_params(world)
    polylines = compute_tcp_polylines(
        world,
        waypoints,
        ee_body=ee_body,
        tcp_offset=tcp_offset,
        path_segments=path_segments,
        mode=mode,
    )
    overlay = TrajectoryPathOverlay()
    model, data = world.model, world.data

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = robot_cfg.camera_lookat
        viewer.cam.distance = robot_cfg.camera_distance
        viewer.cam.azimuth = robot_cfg.camera_azimuth
        viewer.cam.elevation = robot_cfg.camera_elevation

        while viewer.is_running():
            overlay.draw_polylines(viewer, polylines)
            viewer.sync()
            time.sleep(model.opt.timestep)
