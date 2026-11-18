"""Parametric planar SO-101 chain for the 57 mm options study (numpy only).

Starts from the planar vectors of src/robot/arms/kin.py (stock URDF, FK-checked against MuJoCo) and lets us
  * lengthen the upper arm / forearm (`du`, `df`, metres, added along the link axis),
  * insert an extra pitch joint + link between the forearm and the wrist (`xlink`, metres; `xlim` rad),
  * lengthen the tool / gripper along the approach axis (`dtool`),
  * move the shoulder pivot (`shoulder_lift` height is fixed; the base height is handled by the caller via the board height).
Free joints (lift, elbow, [extra]) are sampled; the wrist_flex angle follows from the requested tool tilt.
`reach_map(cfg, tilt)` returns M[z, r] with the same 1 mm grid as kin.reach_map (kin.Z0_MM / kin.R0_MM).
"""
from __future__ import annotations

import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_closing

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "arms"))
import kin  # noqa: E402

LIM = {"lift": kin.LIMITS["shoulder_lift"], "elbow": kin.LIMITS["elbow_flex"], "wrist": kin.LIMITS["wrist_flex"]}


@dataclass(frozen=True)
class Cfg:
    name: str
    du: float = 0.0           # upper-arm extension beyond stock, m
    df: float = 0.0           # forearm extension beyond stock, m
    xlink: float = 0.0        # extra segment length (adds a pitch joint when > 0), m
    xlim: float = 1.7         # extra joint limit +-rad
    dtool: float = 0.0        # tool extension along the approach axis, m
    arm: str = "stock"


def planar(cfg: Cfg):
    a = kin.load(cfg.arm)
    a1, a2, a3, d0, s = a.planar_chain()
    a1 = a1 + np.array([0.0, cfg.du]) if abs(a1[1]) > abs(a1[0]) else a1
    a2 = a2 + np.array([cfg.df, 0.0])
    a3 = a3 + cfg.dtool * d0
    return a, a1, a2, a3, d0, s


def reach_map(cfg: Cfg, tilt_deg: float, step_deg=1.0, rmax=900, zmin=-300, zmax=420, wrist_min_z=0.03, elbow_min_z=0.02):
    a, a1, a2, a3, d0, s = planar(cfg)
    sg, se, sw = a.sigma, a.s_e, a.s_w
    vecs = [a1, a2] + ([np.array([cfg.xlink, 0.0])] if cfg.xlink > 0 else [])
    lims = [LIM["lift"], LIM["elbow"]] + ([(-cfg.xlim, cfg.xlim)] if cfg.xlink > 0 else [])
    signs = [1.0, se] + ([1.0] if cfg.xlink > 0 else [])
    k = len(vecs)
    grids = [np.deg2rad(np.arange(np.rad2deg(l[0]), np.rad2deg(l[1]) + 1e-9, step_deg)) for l in lims]

    def rot(v, ang):
        c, sn = np.cos(ang), np.sin(ang)
        return np.stack([c * v[0] - sn * v[1], sn * v[0] + c * v[1]], -1)

    M = np.zeros((int(zmax - zmin) + 1, int(rmax + 100) + 1), bool)
    taus = np.deg2rad(np.arange(-tilt_deg, tilt_deg + 1e-9, 1.0))
    ang0 = np.arctan2(d0[1], d0[0])
    # sample all joints but the first on a mesh; loop over the first joint
    mesh = list(np.meshgrid(*grids[1:], indexing="ij"))
    for q1 in grids[0]:
        qs = [np.full_like(mesh[0], q1)] + mesh
        cum = 0.0; cums = []
        for i in range(k):
            cum = cum + signs[i] * qs[i]; cums.append(cum)
        P = np.broadcast_to(s, qs[0].shape + (2,)).copy(); pos = []
        for i in range(k):
            P = P + rot(vecs[i], sg * cums[i]); pos.append(P)       # pos[0]=elbow ... pos[-1]=wrist
        ok = (pos[0][..., 1] > elbow_min_z) & (pos[-1][..., 1] > wrist_min_z)
        if k == 3:
            ok &= pos[1][..., 1] > elbow_min_z
        W = pos[-1]
        for tau in taus:
            want = np.arctan2(-np.cos(tau), np.sin(tau)); th = want - ang0           # cumulative planar rotation of the tool
            qw = (sg * th - cums[-1]) / sw
            qw = (qw + np.pi) % (2 * np.pi) - np.pi
            good = ok & (qw >= LIM["wrist"][0]) & (qw <= LIM["wrist"][1])
            if not good.any():
                continue
            T = W[good] + rot(a3, th)
            r = np.round(T[:, 0] * 1000 + 100).astype(int); z = np.round(T[:, 1] * 1000 - zmin).astype(int)
            g = (r >= 0) & (r < M.shape[1]) & (z >= 0) & (z < M.shape[0])
            M[z[g], r[g]] = True
    return binary_closing(M, structure=np.ones((3, 3), bool), iterations=2 if step_deg <= 0.5 else 3)
