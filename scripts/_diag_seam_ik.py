import os, sys
os.chdir(os.path.dirname(__file__)); sys.path.insert(0, ".")
import numpy as np
from welding.config.loader import load_pipeline_config
from welding.bridge.world import SimulationWorld
from welding.env.presets.ball_pillar import BallPillarParams, compute_pillar_layout, seam_junction_ring, seam_ring_on_sphere
from welding.planning.collision_ik import solve_collision_free_pose
from welding.planning.ik_tracker import IkTracker

cfg = load_pipeline_config(r"e:/pku_semesters/year4_spring/2026-0226/welding_arm/configs/scenes/ball_pillar_seam_panda.yaml")
world = SimulationWorld.from_config(cfg)
world.initialize()
task = cfg.task
preset = cfg.scene.preset_params
table_z = cfg.scene.layout.table.center[2] + cfg.scene.layout.table.half_size[2]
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
pillar = sorted(pillars, key=lambda p: np.linalg.norm(p.contact - world.data.xpos[world.model.body("link7").id if False else 0]))[0]
# pick pillar 1 by index
pillar = pillars[1]
seed = world.get_start_q()
checker = world.make_collision_checker()
tracker = IkTracker(world.model, world.data, world.binding, ee_body_name=task.ee_body)

for name, fn in [
    ("junction r=0.016", lambda: seam_junction_ring(center, preset.ball_radius, pillar.contact, pillar.axis, 0.016, 8)),
    ("junction r=0.030", lambda: seam_junction_ring(center, preset.ball_radius, pillar.contact, pillar.axis, 0.030, 8)),
    ("junction r=0.050", lambda: seam_junction_ring(center, preset.ball_radius, pillar.contact, pillar.axis, 0.050, 8)),
    ("tilt 32deg", lambda: seam_ring_on_sphere(center, preset.ball_radius, pillar.contact, pillar.axis, 32.0, 8)),
]:
    pos, nrm, tan = fn()
    ok = 0
    for i in range(len(pos)):
        tp = pos[i] + nrm[i] * task.tcp_offset
        q = solve_collision_free_pose(tracker, checker, tp, nrm[i], tan[i], seed, max_attempts=64, seed_noise=0.6, normal=nrm[i], tcp_offset_sweep=0.12, tcp_offset_steps=10)
        if q is not None:
            ok += 1
            seed = q
    print(name, "IK", ok, "/", len(pos), "first tcp", pos[0] + nrm[0]*task.tcp_offset)
