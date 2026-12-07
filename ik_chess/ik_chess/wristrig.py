"""Jack's REAL wrist camera as the one wrist model of every IK sim: housing + bracket solids, point mass and render pose, all read from calib/.

Single source: calib/wrist_hand_eye.json (T_gripper<-camera, OpenCV axes) and calib/ik_real.json setup.wrist_housing, turned into gripper-frame solids by
real/wrist_housing.py (the same call the real twin makes). Every arm variant (stock, extended, long) reuses the same wrist and gripper, so it is the same everywhere.
Layout.wrist_geoms / wrist_mass default to this; the official hex-nut mount (src/robot/wrist_hw.py, IK_WRIST_HW=1) is an explicit comparison opt-in that replaces it."""
from __future__ import annotations

import json
import sys
from functools import lru_cache
from pathlib import Path

import numpy as np

CALIB = Path(__file__).resolve().parents[2] / "calib"
HAND_EYE = CALIB / "wrist_hand_eye.json"
IK_REAL = CALIB / "ik_real.json"


def _housing():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from real import wrist_housing
    return wrist_housing


@lru_cache(maxsize=1)
def _spec() -> dict:
    spec = json.loads(IK_REAL.read_text()).get("setup", {}).get("wrist_housing")
    if not spec or not HAND_EYE.exists():
        raise FileNotFoundError(f"the measured wrist housing needs {IK_REAL} setup.wrist_housing and {HAND_EYE}: the sim must not silently run without Jack's camera")
    return spec


@lru_cache(maxsize=1)
def geoms() -> tuple:
    return _housing().housing_geoms(HAND_EYE, _spec())


@lru_cache(maxsize=1)
def contacts() -> tuple:
    """The real camera (thin plate + lens barrel) as physics solids; the envelope in `geoms()` stays planner-only."""
    return _housing().contact_geoms(HAND_EYE, _spec())


@lru_cache(maxsize=1)
def mass() -> tuple:
    return _housing().housing_mass(HAND_EYE, _spec())


@lru_cache(maxsize=1)
def hand_eye() -> np.ndarray:
    """T_gripper<-camera (4x4, m, OpenCV axes): the render camera's pose."""
    return np.array(json.loads(HAND_EYE.read_text())["T_gripper_cam"], float)
