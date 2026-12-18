"""Truth versus belief (#170): the world the physics and the metrics use, and the world the planner believes it is working in.

A real rig is calibrated, not known: the board centre and yaw, the board plane's tilt and the arm base height all carry errors (4-5 mm of pose, a few degrees of tilt on Jack's rig). The simulator built
every planner from the same Layout as the physics, so the planner always knew them exactly. `BeliefWorld(w, L_belief)` gives the planner (Skills / Player) its own model of the scene, built from the
belief layout: the layout it reads (square centres, board height, piece dimensions), its forward / inverse kinematics (the arm mounted at the BELIEVED tilt and base position) and its clearance model. The
physics (servos, pieces, contacts, the TCP the gripper really reaches) stay the truth's. A calibration error is then `belief - truth`, injected per run and recorded by `describe_pair`.

    w  = SimWorld(L_truth)                      # physics, pieces, metrics
    wb = BeliefWorld(w, L_belief)               # what the planner uses:   Skills(wb, k), Player(wb, mos, ...)

Only joint angles cross from the planner to the physics, so a tilt error shows up exactly as it does on the rig: the gripper arrives where the TRUE arm geometry puts it.
"""
from __future__ import annotations

import numpy as np

from . import scene
from .arm import Kin
from .geometry import Layout

_OWN = ("L", "m", "meta", "kins", "kin", "_w", "truth")


def tilt_rotation_xy(rx_deg=0.0, ry_deg=0.0):
    """R for a board plane tilted by rx about the x axis, then ry about y (degrees)."""
    a, b = np.deg2rad(rx_deg), np.deg2rad(ry_deg)
    Rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    Ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    return Ry @ Rx


def with_tilt(L: Layout, rx_deg=0.0, ry_deg=0.0) -> Layout:
    """`L` (a flat-board layout) with the board plane tilted: the scene is the real frame rotated by R about the board centre, so the board is flat here and the ARM stands tilted by R at the rotated base
    position (the same construction as real.boardlayout._tilt_layout)."""
    R = tilt_rotation_xy(rx_deg, ry_deg)
    C = np.array([L.center[0], L.center[1], L.board_thick])
    rx, ry, ryaw = L.robots[0]
    B = C + R @ (np.array([rx, ry, L.arm_raise]) - C)
    return L.with_(robots=((float(B[0]), float(B[1]), ryaw),) + tuple(L.robots[1:]), arm_raise=float(B[2]),
                   scene_tilt=tuple(float(v) for v in R.flatten()), tilt_center=tuple(float(v) for v in C))


def describe(L: Layout) -> dict:
    """The calibration-dependent part of a layout, in full."""
    R = np.asarray(L.scene_tilt, float).reshape(3, 3) if L.scene_tilt else np.eye(3)
    ang = float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))
    return dict(center=[float(v) for v in L.center], yaw_deg=float(L.yaw_deg), board_thick=float(L.board_thick), arm_raise=float(L.arm_raise),
                robots=[[float(v) for v in r] for r in L.robots], scene_tilt=[float(v) for v in R.flatten()], tilt_deg=ang,
                tilt_center=[float(v) for v in L.tilt_center])


def describe_pair(truth: Layout, belief: Layout) -> dict:
    """Both configs in full and the error `belief - truth` (what a run records)."""
    t, b = describe(truth), describe(belief)
    return dict(truth=t, belief=b, error=dict(center_mm=[1000 * (b["center"][i] - t["center"][i]) for i in (0, 1)], yaw_deg=b["yaw_deg"] - t["yaw_deg"],
                                              arm_raise_mm=1000 * (b["arm_raise"] - t["arm_raise"]), tilt_deg=b["tilt_deg"] - t["tilt_deg"],
                                              scene_tilt=[bv - tv for bv, tv in zip(b["scene_tilt"], t["scene_tilt"])]))


class BeliefWorld:
    """The planner's view of a SimWorld: layout, kinematics and clearance model from `L_belief`; physics from the world."""

    def __init__(self, w, L_belief: Layout):
        m, meta = scene.build(L_belief, arm=w.arm, jaw_mu_=w.jaw_mu, jaw_contact_=w.jaw_contact)
        if sorted(meta["piece_start"]) != sorted(w.meta["piece_start"]) or m.nq != w.m.nq:
            raise ValueError("the belief layout must describe the same pieces and arms as the truth (it may differ in board pose, tilt and base height)")
        object.__setattr__(self, "_w", w)
        object.__setattr__(self, "truth", w)
        object.__setattr__(self, "L", L_belief)
        object.__setattr__(self, "m", m)
        object.__setattr__(self, "meta", meta)
        kins = [Kin(m, meta, k) for k in range(w.nrob)]
        object.__setattr__(self, "kins", kins)
        object.__setattr__(self, "kin", kins[0])

    def __getattr__(self, n):
        return getattr(self._w, n)

    def __setattr__(self, n, v):
        if n in _OWN:
            object.__setattr__(self, n, v)
        else:
            setattr(self._w, n, v)

    def config(self) -> dict:
        return describe_pair(self._w.L, self.L)
