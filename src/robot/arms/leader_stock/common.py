"""Shared helpers for the stock-leader demos (issue #75, docs/LEADER_STOCK.md).

`ik_chess` (the IK chess simulator of issue #28, branch `ik-chess`, PR #33) is not on main yet. Point IK_CHESS_ROOT at a checkout of it
(default: the sibling worktree `chess-bot-ik`); the demos were run on a `git archive` snapshot of that branch at commit 7fee76c1.
The repo root must contain `ik_chess/` (package + scripts) and `src/robot/arms/` (make_arm.py); a snapshot made with
`git archive 7fee76c1 ik_chess src | tar -x -C DIR` works, then IK_CHESS_ROOT=DIR.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[4]
IK_ROOT = Path(os.environ.get("IK_CHESS_ROOT", REPO.parent / "chess-bot-ik"))
ARM_DIR_MAIN = REPO / "src" / "robot" / "arms"


def import_ik():
    """Put the ik_chess package on sys.path (must be called before `import ik_chess`)."""
    p = str(IK_ROOT / "ik_chess")
    if p not in sys.path:
        sys.path.insert(0, p)


# ---- LeRobot 0.6.1 normalisation (lerobot/motors/motors_bus.py, MotorNormMode.DEGREES, the default of both so_leader and so_follower) ----
MAX_RES = 4095          # STS3215: 4096 ticks per turn, LeRobot uses model_resolution - 1
TICK_PER_RAD = 4096 / (2 * np.pi)
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
# Kripner's real stock follower calibration (third_party/vla-chess/arm/so101_follower_calib.json): a REAL recorded calibration, used as the stock leader's
CAL_STOCK = {"shoulder_pan": (680, 3401), "shoulder_lift": (877, 3259), "elbow_flex": (844, 3057), "wrist_flex": (888, 3236), "wrist_roll": (0, 4095)}
GRIP_STOCK = (2032, 3504)


def mid(rng):
    return 0.5 * (rng[0] + rng[1])


def normalize_deg(raw, rng):
    """LeRobot _normalize, DEGREES: calibrated degrees from a raw tick count."""
    return (raw - mid(rng)) * 360.0 / MAX_RES


def unnormalize_ticks(deg, rng):
    """LeRobot _unnormalize, DEGREES: goal ticks from calibrated degrees (int() truncation toward zero, as in the library)."""
    return np.trunc(np.asarray(deg) * MAX_RES / 360.0 + mid(rng))


# ---- leader encoders -> LeRobot calibrated degrees -> follower goal ticks -> follower joint angle (the whole teleop chain, joint space only) ----
LIFT_SOFT_LIMIT_RAD = -0.995        # long follower: shoulder_lift >= -57 deg (spring post), src/robot/arms/VERIFICATION.md, ik_chess.scene.LIFT_LIMIT_LONG
JOINT_MID_RAD = np.array([0.0, 0.0, 0.0, 0.0, 0.5 * (-2.74385 + 2.84121), 0.0])      # model angle at raw tick 2048 (middle of each URDF range; gripper uses 0)


def leader_ticks(q, jitter=None):
    """Physical leader joint angles (rad, model frame) -> raw encoder ticks (what the leader's STS3215s report). 6 joints incl. gripper."""
    raw = np.round(2048.0 + (np.asarray(q) - JOINT_MID_RAD) * TICK_PER_RAD)
    return raw if jitter is None else raw + jitter


def teleop_map(q, follower_mid_shift_ticks=None, soft_limit=True):
    """The LeRobot chain for one 6-vector (or an (N,6) array) of leader angles in radians (arm joints + gripper treated as an arm joint, ranges equal).
    leader raw -> deg = (raw - mid_L) * 360/4095 -> follower goal raw = trunc(deg * 4095/360 + mid_F) -> follower angle (rad), clipped to the soft limit.
    follower_mid_shift_ticks: per-joint (mid_F - mid_L), the calibration mismatch between the two arms (0 = identical recorded ranges).
    Returns (follower_q_rad, leader_ticks, leader_deg, goal_ticks)."""
    q = np.atleast_2d(np.asarray(q, float))
    raw = leader_ticks(q)
    midL = np.array([mid(CAL_STOCK[j]) for j in ARM_JOINTS] + [mid(GRIP_STOCK)])
    shift = np.zeros(6) if follower_mid_shift_ticks is None else np.asarray(follower_mid_shift_ticks, float)
    deg = (raw - midL) * 360.0 / MAX_RES
    goal = np.trunc(deg * MAX_RES / 360.0 + midL + shift)
    qf = JOINT_MID_RAD + (goal - 2048.0) / TICK_PER_RAD
    if soft_limit:
        qf[:, 1] = np.maximum(qf[:, 1], LIFT_SOFT_LIMIT_RAD)
    return qf, raw, deg, goal
