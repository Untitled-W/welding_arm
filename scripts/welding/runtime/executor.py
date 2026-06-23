"""Execute planned joint trajectories in MuJoCo."""
from __future__ import annotations

import mujoco
import mujoco.viewer
import numpy as np

from grasp.robot_registry import RobotConfig
from welding.bridge.world import SimulationWorld
from welding.config.schema import ExecutionConfig
from welding.planning.path_utils import densify_waypoints
from welding.planning.types import PlanResult
from welding.runtime.arm_controller import ArmController
from welding.runtime.playback_speed import PlaybackPacer, PlaybackSpeedControl
from welding.runtime.trajectory_viz import TrajectoryPathOverlay, _task_viz_params, compute_tcp_polylines


class TrajectoryExecutor:
    def __init__(self, config: ExecutionConfig, robot_cfg: RobotConfig) -> None:
        self.config = config
        self.robot_cfg = robot_cfg

    def execute(self, world: SimulationWorld, result: PlanResult, *, headless: bool = False) -> None:
        if not result.waypoints:
            return
        world.initialize()
        controller = ArmController(world.model, world.data, world.binding)
        controller.sync_from_state()

        dense = densify_waypoints(result.waypoints, self.config.densify_max_joint_step)
        use_gui = self.config.gui and not headless
        if use_gui:
            self._execute_gui(world, controller, dense, result)
        else:
            self._execute_headless(world, controller, dense)

    def _track_target(self, controller: ArmController, target_q: np.ndarray) -> None:
        controller.set_arm_targets(target_q)
        for _ in range(self.config.steps_per_waypoint):
            controller.hold_and_step(1)

    def _execute_headless(self, world: SimulationWorld, controller: ArmController, waypoints: list[np.ndarray]) -> None:
        controller.hold_and_step(self.config.ctrl_settle_steps)
        for q in waypoints[1:]:
            self._track_target(controller, np.asarray(q, dtype=np.float64))

    def _planned_polylines(self, world: SimulationWorld, result: PlanResult) -> list[tuple[np.ndarray, str]] | None:
        if not self.config.show_planned_path:
            return None
        ee_body, tcp_offset = _task_viz_params(world)
        return compute_tcp_polylines(
            world,
            result.waypoints,
            ee_body=ee_body,
            tcp_offset=tcp_offset,
            path_segments=result.path_segments or None,
            mode=self.config.path_viz_mode,  # type: ignore[arg-type]
        )

    def _sync_overlay(
        self,
        viewer,
        overlay: TrajectoryPathOverlay,
        polylines: list[tuple[np.ndarray, str]] | None,
        speed: PlaybackSpeedControl,
    ) -> None:
        if polylines is not None:
            overlay.draw_polylines(viewer, polylines)
        rate = speed.read()
        viewer.set_texts(
            (
                mujoco.mjtFontScale.mjFONTSCALE_150,
                mujoco.mjtGridPos.mjGRID_TOPLEFT,
                "Playback speed",
                f"{rate:.2f} x  (slider {speed.read_slider():.2f})",
            )
        )

    def _gui_advance_steps(
        self,
        viewer,
        controller: ArmController,
        speed: PlaybackSpeedControl,
        pacer: PlaybackPacer,
        overlay: TrajectoryPathOverlay,
        polylines: list[tuple[np.ndarray, str]] | None,
        *,
        model: mujoco.MjModel,
        total_steps: int,
    ) -> None:
        """Run `total_steps` physics steps with speed-aware batching."""
        done = 0
        while done < total_steps and viewer.is_running():
            viewer.sync()
            self._sync_overlay(viewer, overlay, polylines, speed)
            rate = speed.read()
            batch = pacer.consume(rate)
            if batch <= 0:
                pacer.sleep_if_idle(model, rate)
                continue
            batch = min(batch, total_steps - done)
            controller.hold_and_step(batch)
            done += batch

    def _execute_gui(
        self,
        world: SimulationWorld,
        controller: ArmController,
        waypoints: list[np.ndarray],
        result: PlanResult,
    ) -> None:
        model, data = world.model, world.data
        overlay = TrajectoryPathOverlay()
        polylines = self._planned_polylines(world, result)
        speed = PlaybackSpeedControl(model, data, default=self.config.playback_speed)
        pacer = PlaybackPacer()

        with mujoco.viewer.launch_passive(model, data, show_right_ui=True) as viewer:
            viewer.cam.lookat[:] = self.robot_cfg.camera_lookat
            viewer.cam.distance = self.robot_cfg.camera_distance
            viewer.cam.azimuth = self.robot_cfg.camera_azimuth
            viewer.cam.elevation = self.robot_cfg.camera_elevation

            self._gui_advance_steps(
                viewer,
                controller,
                speed,
                pacer,
                overlay,
                polylines,
                model=model,
                total_steps=self.config.ctrl_settle_steps,
            )

            for q in waypoints[1:]:
                if not viewer.is_running():
                    break
                controller.set_arm_targets(np.asarray(q, dtype=np.float64))
                self._gui_advance_steps(
                    viewer,
                    controller,
                    speed,
                    pacer,
                    overlay,
                    polylines,
                    model=model,
                    total_steps=self.config.steps_per_waypoint,
                )

            while viewer.is_running():
                viewer.sync()
                self._sync_overlay(viewer, overlay, polylines, speed)
                rate = speed.read()
                batch = pacer.consume(rate)
                if batch <= 0:
                    pacer.sleep_if_idle(model, rate)
                    continue
                controller.hold_and_step(batch)
