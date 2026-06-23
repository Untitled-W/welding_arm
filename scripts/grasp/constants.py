"""Project paths and scene layout constants."""
from __future__ import annotations

from pathlib import Path

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
ASSETS_DIR = PROJECT_ROOT / "assets"
MENAGERIE_CACHE = PROJECT_ROOT / ".cache" / "mujoco_menagerie"

GALBOT_XML = ASSETS_DIR / "robot" / "galbot" / "galbot_left_arm_gripper.xml"

# MuJoCo box size 为半长；桌面高度 = center_z + half_thickness
TABLE_CENTER_Z = 0.225
TABLE_HALF_THICKNESS = 0.05
TABLE_TOP_Z = TABLE_CENTER_Z + TABLE_HALF_THICKNESS
OBJ_Z_OFFSET = 0.1025

DEFAULT_OBJ_POSE = np.eye(4)
DEFAULT_OBJ_POSE[:3, 3] = np.array([0.45, 0.2, TABLE_TOP_Z + OBJ_Z_OFFSET])
