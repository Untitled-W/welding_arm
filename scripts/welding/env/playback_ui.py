"""Hidden MuJoCo actuator exposed in viewer Control panel for playback speed."""
from __future__ import annotations

import mujoco

PLAYBACK_ACTUATOR_NAME = "playback_speed_ctrl"
PLAYBACK_JOINT_NAME = "playback_speed"
PLAYBACK_CTRL_MIN = 0.05
PLAYBACK_CTRL_MAX = 5.0
# Slider value 1.0 maps to this effective playback multiplier (old 5x feel).
PLAYBACK_SPEED_SCALE = 5.0
PLAYBACK_EFFECTIVE_MIN = PLAYBACK_CTRL_MIN * PLAYBACK_SPEED_SCALE
PLAYBACK_EFFECTIVE_MAX = PLAYBACK_CTRL_MAX * PLAYBACK_SPEED_SCALE


def add_playback_speed_control(spec: mujoco.MjSpec) -> None:
    """Add a slide actuator; appears as slider in MuJoCo Control panel."""
    body = spec.worldbody.add_body(name="playback_ui", pos=[0.0, 0.0, -5.0])
    body.add_joint(
        name=PLAYBACK_JOINT_NAME,
        type=mujoco.mjtJoint.mjJNT_SLIDE,
        range=[PLAYBACK_CTRL_MIN, PLAYBACK_CTRL_MAX],
    )
    body.add_geom(
        name="playback_ui_anchor",
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=[0.001, 0.001, 0.001],
        rgba=[0.0, 0.0, 0.0, 0.0],
        contype=0,
        conaffinity=0,
        mass=0.001,
    )
    spec.add_actuator(
        name=PLAYBACK_ACTUATOR_NAME,
        trntype=mujoco.mjtTrn.mjTRN_JOINT,
        target=PLAYBACK_JOINT_NAME,
        ctrlrange=[PLAYBACK_CTRL_MIN, PLAYBACK_CTRL_MAX],
    )
