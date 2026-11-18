#!/usr/bin/env python3
"""Reachability of chess boards for the SO-101 variants (see README.md for the definitions).

  python reach.py --out results/arm_choice            # writes reach.json (+ cached maps)

Criteria per (arm, square size s, base position p; the arm faces the board centre, pan range +-110 deg), for a tool-tilt
allowance tau in {2 (vertical), 15 (slightly tilted), 30, 45} degrees (approach axis within tau of straight down, in the arm plane):
  G   grasp on all 64 squares at the pawn-grasp height AND the king-grasp height, tilt <= tau
  TS  carry a pawn/minor piece over the tallest piece (king) + 15 mm margin: TCP at zb + Hk + 15 + 0.30 Hk, tilt <= max(tau, 30), all 64 squares
  TA  same for a king/queen in the gripper: TCP at zb + Hk + 15 + 0.65 Hk
  TC  captured-piece tray and clock button: at least two of the four board sides reachable at z = 70 mm, tilt <= max(tau, 15),
      at the mid-point 60 mm outside the playing area
  W = G & TS & TC ("workable"), A = G & TA & TC ("workable incl. carrying kings/queens over the tallest piece")
  base footprint: pan axis at least D_MIN from the playing area (clamp + cable room)
Geometry: Hk = KING_RATIO * s (FIDE 95 mm / 57 mm squares ~ USCF 3.75 in / 2.25 in), zb = board top above the table.
"""
from __future__ import annotations

import argparse
import sys
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

import kin

KING_RATIO = 1.67
ZB = 23.5            # board top above the table (mm), the IK player's slab
YAW_DEG = 0.0        # board yaw error relative to the arm (deg): squares, tray and clock are rotated about the board centre
R_MIN = 0.0          # minimum radius from the pan axis a target may have (mm); 0 = no limit
D_MIN = 60.0         # pan axis -> nearest playing-area edge (mm)
PAN_LIM = 1.91986
Z_TRAY = 70.0
SIDE_OFFSET = 60.0
TAUS = [2, 10, 15, 20, 30, 40, 45, 50, 60, 70]
TILTS = {t: t for t in TAUS}
ARMS = ["stock", "extended", "so6dof", "extended6dof"]


def set_border(border_mm: float):
    """Board border width (mm): pan axis >= border + 50 mm from the playing area, tray/clock centres border + 35 mm out (see layout.py)."""
    import layout
    layout.apply(sys.modules[__name__], border_mm)


def heights(s):
    hk = KING_RATIO * s
    return dict(hk=hk, g_pawn=ZB + 0.265 * hk, g_king=ZB + 0.65 * hk, zt_small=ZB + hk + 15 + 0.30 * hk,
                zt_all=ZB + hk + 15 + 0.65 * hk)


_MAPS = {}


def maps(arm):
    if arm not in _MAPS:
        a = kin.load(arm)
        _MAPS[arm] = {k: kin.reach_map(a, t) for k, t in TILTS.items()}
    return _MAPS[arm]


def ok(M, r_mm, z_mm):
    ri = np.round(r_mm).astype(int) - kin.R0_MM; zi = int(round(z_mm)) - kin.Z0_MM
    if zi < 0 or zi >= M.shape[0]:
        return np.zeros(np.shape(r_mm), bool)
    valid = (ri >= 0) & (ri < M.shape[1])
    out = np.zeros(np.shape(r_mm), bool)
    out[valid] = M[zi, ri[valid]]
    return out


def squares(s):
    i = (np.arange(8) - 3.5) * s
    X, Y = np.meshgrid(i, i, indexing="xy")
    return np.stack([X.ravel(), Y.ravel()], -1)      # (64, 2): files along x, ranks along y


def polar(pos, pts):
    """pos (N,2), pts (M,2) -> r (N,M), azimuth rel. to facing the board centre (N,M)"""
    d = pts[None] - pos[:, None]
    r = np.hypot(d[..., 0], d[..., 1])
    face = np.arctan2(-pos[:, 1], -pos[:, 0])
    az = np.arctan2(d[..., 1], d[..., 0]) - face[:, None]
    az = (az + np.pi) % (2 * np.pi) - np.pi
    return r, az


def _rot(P):
    if not YAW_DEG:
        return P
    a = np.deg2rad(YAW_DEG); c, s_ = np.cos(a), np.sin(a)
    return P @ np.array([[c, s_], [-s_, c]])


def evaluate(arm, s, pos):
    """Boolean criteria arrays over base positions pos (N,2) for square size s (mm): keys G{tau}, TS{tau}, TA{tau}, TC{tau}, W{tau}, A{tau}, free."""
    Mp = maps(arm); h = heights(s); sq = _rot(squares(s))
    r, az = polar(pos, sq)
    pan_ok = (np.abs(az) <= PAN_LIM) & (r >= R_MIN)

    def all64(tilt, z):
        return (ok(Mp[tilt], r, z) & pan_ok).all(1)
    res = {}
    half = 4 * s + SIDE_OFFSET
    sides = np.array([[0, -half], [0, half], [-half, 0], [half, 0]], float)   # near(-y), far(+y), left(-x), right(+x)
    rs, azs = polar(pos, _rot(sides))
    dx = np.maximum(np.abs(pos[:, 0]) - 4 * s, 0); dy = np.maximum(np.abs(pos[:, 1]) - 4 * s, 0)
    res["free"] = np.hypot(dx, dy) >= D_MIN
    for tau in TAUS:
        res[f"G{tau}"] = all64(tau, h["g_pawn"]) & all64(tau, h["g_king"])
        tt = max(tau, 30)
        res[f"TS{tau}"] = all64(tt, h["zt_small"]); res[f"TA{tau}"] = all64(tt, h["zt_all"])
        sg = ok(Mp[max(tau, 15)], rs, Z_TRAY) & (np.abs(azs) <= PAN_LIM)
        res[f"TC{tau}"] = sg.sum(1) >= 2
        res[f"sides{tau}"] = sg
        res[f"W{tau}"] = res[f"G{tau}"] & res[f"TS{tau}"] & res[f"TC{tau}"] & res["free"]
        res[f"A{tau}"] = res[f"G{tau}"] & res[f"TA{tau}"] & res[f"TC{tau}"] & res["free"]
        res[f"nG{tau}"] = (ok(Mp[tau], r, h["g_pawn"]) & ok(Mp[tau], r, h["g_king"]) & pan_ok).sum(1)
    return res


def family_positions(s, family, d):
    d = np.asarray(d, float)
    if family == "behind":
        return np.stack([np.zeros_like(d), -(4 * s + d)], -1)
    if family == "side":
        return np.stack([-(4 * s + d), np.zeros_like(d)], -1)
    if family == "corner":
        c = -4 * s - d / np.sqrt(2)
        return np.stack([c, c], -1)
    raise ValueError(family)


def grid(step=10.0, lim=520.0):
    g = np.arange(-lim, lim + 1e-9, step)
    X, Y = np.meshgrid(g, g, indexing="xy")
    return np.stack([X.ravel(), Y.ravel()], -1), g


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="results/arm_choice")
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    S = np.arange(30, 81, 1.0)
    pos, g = grid(10.0)
    ds = np.arange(60, 421, 5.0)
    R = {"params": dict(KING_RATIO=KING_RATIO, ZB=ZB, D_MIN=D_MIN, TILTS=TILTS, Z_TRAY=Z_TRAY, SIDE_OFFSET=SIDE_OFFSET)}
    keys = [f"{p}{tau}" for tau in TAUS for p in ("G", "TS", "TA", "W", "A")]
    for arm in ARMS:
        A = kin.load(arm)
        R[arm] = dict(lengths_mm=[round(v, 1) for v in A.link_lengths_mm()], families={}, free=[])
        for fam in ("behind", "side", "corner"):
            rows = []
            for s in S:
                p = family_positions(s, fam, ds); e = evaluate(arm, s, p)
                row = dict(s=float(s))
                for c in keys:
                    m = e[c] & e["free"]
                    row[c] = bool(m.any()); row[c + "_d"] = [float(ds[m].min()), float(ds[m].max())] if m.any() else None
                rows.append(row)
            R[arm]["families"][fam] = rows
        for s in S:
            e = evaluate(arm, s, pos)
            row = dict(s=float(s))
            for c in keys:
                m = e[c] & e["free"]
                row[c] = int(m.sum())
                if m.any():
                    img = m.reshape(len(g), len(g)); dt = distance_transform_edt(img)
                    k = np.unravel_index(dt.argmax(), dt.shape); row[c + "_best"] = [float(g[k[1]]), float(g[k[0]]), float(dt.max() * 10)]
            R[arm]["free"].append(row)
        print(arm, "done", flush=True)
    (out / "reach.json").write_text(json.dumps(R))
    for arm in ARMS:
        for fam in ("behind", "side", "corner", "free"):
            rows = R[arm]["free"] if fam == "free" else R[arm]["families"][fam]
            print(arm, fam, {c: max([r["s"] for r in rows if r[c]] or [0]) for c in keys if c[0] in "WG"})


if __name__ == "__main__":
    main()
