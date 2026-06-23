"""Read playback speed from MuJoCo Control panel slider."""
from __future__ import annotations

import time

import mujoco
import numpy as np

from welding.env.playback_ui import (
    PLAYBACK_ACTUATOR_NAME,
    PLAYBACK_CTRL_MAX,
    PLAYBACK_CTRL_MIN,
    PLAYBACK_EFFECTIVE_MIN,
    PLAYBACK_SPEED_SCALE,
)


class PlaybackSpeedControl:
    """MuJoCo viewer Control panel slider -> execution speed multiplier."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, default: float = 1.0) -> None:
        self.model = model
        self.data = data
        self.act_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, PLAYBACK_ACTUATOR_NAME)
        self.available = self.act_id >= 0
        if self.available:
            # `default` is the slider position (1.0 = nominal / old 5x speed).
            self.data.ctrl[self.act_id] = float(np.clip(default, PLAYBACK_CTRL_MIN, PLAYBACK_CTRL_MAX))

    def read_slider(self) -> float:
        if not self.available:
            return 1.0
        return float(np.clip(self.data.ctrl[self.act_id], PLAYBACK_CTRL_MIN, PLAYBACK_CTRL_MAX))

    def read(self) -> float:
        """Effective playback multiplier (slider value × PLAYBACK_SPEED_SCALE)."""
        return self.read_slider() * PLAYBACK_SPEED_SCALE


class PlaybackPacer:
    """Turn a speed multiplier into batched physics steps per rendered frame."""

    def __init__(self) -> None:
        self._accum = 0.0

    def consume(self, rate: float) -> int:
        """Return how many mj_step calls to run before the next viewer sync."""
        rate = max(float(rate), PLAYBACK_EFFECTIVE_MIN)
        self._accum += rate
        steps = int(self._accum)
        if steps <= 0:
            return 0
        self._accum -= steps
        return steps

    def sleep_if_idle(self, model: mujoco.MjModel, rate: float) -> None:
        """When no physics step is due, slow down the display loop."""
        rate = max(float(rate), PLAYBACK_EFFECTIVE_MIN)
        time.sleep(model.opt.timestep / rate)
