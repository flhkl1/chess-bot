"""Red-team (PR #66 / issue #61) independent quasi-static support model.  Own code: no import from the anti-tip branch.

INPUT ONLY: arm-on-base wrenches (F, M about the pan-axis point O, N and N.m, world frame x = arm direction at pan 0) sampled by the
anti-tip agent (npz in $ANTITIP_NPZ, default /tmp/claude-1000/structural, 99 MB, never committed).  Spot-checked against first principles in
rt_spotcheck.py (stall lateral force from the pan servo, moment = F * height).

Sheet frame: x toward the board (front), y left, z up; sheet top at z = 0, table at z = -t.  Edge e has outward normal n; a = z x n; the moment
component about a (about the edge line on the table) is OVERTURNING when positive.
"""
from __future__ import annotations

import os
from pathlib import Path

import numpy as np

G = 9.81
NPZ = Path(os.environ.get("ANTITIP_NPZ", "/tmp/claude-1000/structural")) / "antitip_u140_f150.npz"
ZO = 0.0624              # m, pan-axis point above the plate / sheet top (their model; checked in rt_spotcheck)
BASE_KG = 0.147
EDGES = {"front": (1, 0), "rear": (-1, 0), "left": (0, 1), "right": (0, -1)}
SETS = {  # name: (npz tag, SF target used by the design agent)
    "follower blocked TCP (stall)": ("fol_stall06", 1.5),
    "follower human 30 N": ("fol_human30", 2.0),
    "leader hand 30 N": ("led_hand30", 2.0),
    "leader yank 90 N": ("led_yank90", 1.5),
    "follower e7-e5": ("e7e5", 2.0),
}


def load():
    Z = np.load(NPZ, allow_pickle=True)
    return {k: (Z[t + "_F"].astype(np.float64), Z[t + "_M"].astype(np.float64)) for k, (t, _) in SETS.items()}


def overturn(F, M, O, edges_P):
    """max over samples of the overturning moment about each edge line (N.m).  O = (x, y, z) pan point; edges_P = {e: (point (x,y,z), a)}."""
    out = {}
    for e, (P, a) in edges_P.items():
        r = np.asarray(O) - np.asarray(P)
        Mp = M + np.cross(r, F)
        out[e] = float((Mp @ a).max())
    return out


def rect_edges(x0, x1, y0, y1, zt):
    """support rectangle [x0,x1] x [y0,y1] (rear..front, right..left), table plane z = zt."""
    d = {}
    for e, n in EDGES.items():
        P = np.array([x1 if n[0] == 1 else x0 if n[0] == -1 else 0.0, y1 if n[1] == 1 else y0 if n[1] == -1 else 0.0, zt])
        a = np.cross([0, 0, 1.0], [n[0], n[1], 0.0])
        d[e] = (P, a, np.array(n, float))
    return d


def restoring(masses, edges):
    """masses [(x, y, z, kg)] -> N.m restoring about each edge."""
    out = {}
    for e, (P, a, n) in edges.items():
        out[e] = -sum(float(a @ np.cross(np.array(m[:3]) - P, [0, 0, -m[3] * G])) for m in masses)
    return out


def pad_levers(pads, edges):
    return {e: np.array([-((np.array(p[:2]) - P[:2]) @ n[:2]) for p in pads]) for e, (P, a, n) in edges.items()}


def required_pull(over, rest, lev, SF, n_failed=()):
    """pull per pad (equal share on the far pads = lever > 0.5 * max lever) needed for SF; n_failed = indices of pads that are gone."""
    req = {}
    for e in over:
        L = lev[e].copy()
        for i in n_failed:
            L[i] = 0.0
        sel = L > 0.5 * max(lev[e].max(), 1e-9)
        sel = sel & (L > 0)
        need = max(0.0, SF * over[e] - rest[e])
        req[e] = need / L[sel].sum() if sel.any() and L[sel].sum() > 0 else (np.inf if need > 0 else 0.0)
    return req
