#!/usr/bin/env python3
"""Does the FINAL long arm (+140/+150, shoulder_lift soft limit >= -58 deg) work on boards of many sizes?  Kinematics only (phase 1).

  python board_sizes.py --out results/arm_long              (needs numpy, scipy, matplotlib, mujoco)

Sweep: square size {30.9, 35, 40, 45, 50, 57} mm x board border {10, 25, 40, 51} mm x king height Hk swept over a realistic range per board size (`king_heights(s)`: 75-105 mm for squares >= 50 mm, 1.35-1.95 x the square below; FIDE C.02 ~95 mm, other pieces proportional: Q 85, B 70, N 60, R 55).
The base faces the board from the middle of the near side with the pan axis `d` mm from the PLAYING AREA (nominal d = layout.recommended_gap(border),
or the proposed rule `--rule new`). Every check must hold for every combination of the placement margin d0 + {-10, 0, +10} mm and board yaw {-1, 0, +1} deg:
  G    grasp pawn (zb + 0.265 Hk) and king (zb + 0.65 Hk) on all 64 squares at <= 15 deg tool tilt
  TR   castling carry: a rook (height 55/95 Hk, gripped at 0.65 of it) lifted so its foot clears the king + 10 mm, over every square of rank 1 and rank 8
       (z = zb + Hk + 10 + 0.65 * 0.579 Hk), tilt <= 30 deg
  TC   clock button, capture tray and spare-queen holder on three DIFFERENT sites beside the board on the robot's side: sites at x = +-(4 s + border + 35),
       y = -3.5 s (rank-1 level) and y = -1.5 s; clock press and tray drop at z = 70 mm, queen grasp at 0.65 * (85/95) Hk above the table, tilt <= 15 deg
  NEAR minimum-reach margin: how far (mm) the nearest squares could move toward the base before pawn/king grasp (15 deg) or the castling carry (30 deg) leaves the
       reachable set (with the -58 deg lift limit)
  SELF MuJoCo: smallest gap between non-adjacent arm geoms over rank-1 and rank-2 grasp poses (tilt <= 15 deg), and the neighbour-piece / board collision check of
       collide.py on the start position and on a full board
The gap window = every nominal d0 (1 mm steps) at which G, TR, TC pass for all nine margin combinations, with d0 - 10 >= border + 50 (pan housing) and d0 >= 100.
"""
from __future__ import annotations

import argparse
import itertools
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent / "arms"))
import kin  # noqa: E402
import options57 as O  # noqa: E402  (sets kin.Z0_MM = -300)
import chain  # noqa: E402
import layout  # noqa: E402
import reach  # noqa: E402

LIFT_SOFT_DEG = -58.0
SIZES = [30.9, 35.0, 40.0, 45.0, 50.0, 55.0, 57.0]
BORDERS = [10.0, 25.0, 40.0, 51.0]
DD, YAW = 10.0, 1.0
ROOK_H, QUEEN_H = 55 / 95, 85 / 95           # piece heights relative to the king (FIDE Staunton)
TAUS = [2, 15, 30, 45]


def king_heights(s):
    """Realistic king heights (mm) for squares of size s: tournament sets 75-105 mm (FIDE ~95 mm) on 50-57 mm squares, smaller kings (1.35-1.95 x square) on travel and club boards."""
    if s >= 50.0:
        return [75.0, 80.0, 85.0, 90.0, 95.0, 100.0, 105.0]
    return [float(round(v)) for v in np.linspace(1.35 * s, 1.95 * s, 7)]


def hk_nominal(s):
    target = 95.0 if s >= 50.0 else 1.67 * s
    return min(king_heights(s), key=lambda h: abs(h - target))


def soft_limit(on=True):
    lo = np.deg2rad(LIFT_SOFT_DEG) if on else -kin.LIMITS["shoulder_lift"][1]
    kin.LIMITS["shoulder_lift"] = (lo, kin.LIMITS["shoulder_lift"][1])
    chain.LIM["lift"] = kin.LIMITS["shoulder_lift"]


def get_maps(soft=True):
    soft_limit(soft)
    reach.TAUS = TAUS; reach.TILTS = {t: t for t in TAUS}
    cfg = chain.Cfg("long_soft" if soft else "long_hard", du=0.140, df=0.150)
    O._cache.pop(cfg, None)
    return reach.maps(O.maps_for(cfg))


def _sites(s, border):
    off = border + layout.TRAY_GAP
    return np.array([[sx * (4 * s + off), y] for sx in (-1, 1) for y in (-3.5 * s, -1.5 * s)], float)   # (4, 2): L-near, L-far, R-near, R-far


def evaluate(Mp, s, border, d, yaw, hk_mm, detail=False):
    """All kinematic checks for one placement; arrays for the heat map when detail."""
    reach.KING_RATIO = hk_mm / s; reach.YAW_DEG = yaw
    h = reach.heights(s); hk = h["hk"]
    pos = np.array([[0.0, -(4 * s + d)]])
    sq = reach._rot(reach.squares(s))
    r, az = reach.polar(pos, sq); pan = np.abs(az) <= reach.PAN_LIM
    r = r[0]; pan = pan[0]

    def ok(tilt, z, idx=slice(None)):
        return reach.ok(Mp[tilt], r[idx], z) & pan[idx]
    z_rook = reach.ZB + hk + 10 + 0.65 * ROOK_H * hk
    rank_idx = np.r_[0:8, 56:64]
    G = bool((ok(15, h["g_pawn"]) & ok(15, h["g_king"])).all())
    TR = bool(ok(30, z_rook, rank_idx).all())
    # accessory sites
    S = reach._rot(_sites(s, border)); rs, azs = reach.polar(pos, S); rs = rs[0]; panS = np.abs(azs[0]) <= reach.PAN_LIM
    z_q = 0.65 * QUEEN_H * hk
    press = reach.ok(Mp[15], rs, reach.Z_TRAY) & panS             # clock press / tray drop, 15 deg
    qgrasp = reach.ok(Mp[15], rs, z_q) & panS
    TC = False
    for clock, tray, hold in itertools.permutations(range(4), 3):
        if press[clock] and press[tray] and qgrasp[hold]:
            TC = True; break
    out = dict(G=G, TR=TR, TC=TC, W=G and TR and TC, nsites_press=int(press.sum()), nsites_queen=int(qgrasp.sum()))
    if detail:
        tl = np.full(64, np.nan)
        for tau in reversed(TAUS):
            tl[(ok(tau, h["g_pawn"]) & ok(tau, h["g_king"]))] = tau
        out["tilt"] = tl.reshape(8, 8)
        # near-square minimum-reach margin: scan inward from each target until the reachable set is left
        marg = 1e9
        for tilt, z, idx in ((15, h["g_pawn"], slice(None)), (15, h["g_king"], slice(None)), (30, z_rook, rank_idx)):
            for rr in np.atleast_1d(r[idx]):
                k = 0
                while k < 120 and reach.ok(Mp[tilt], np.array([rr - k]), z)[0]:
                    k += 1
                marg = min(marg, k)
        out["near_margin_mm"] = None if marg >= 120 else float(marg)
    return out


def window(Mp, s, border, hk_mm, lo=None, hi=330):
    """Nominal base distances d0 at which G, TR, TC hold for all 9 combinations of d0 +- DD and yaw +- YAW."""
    floor = max(layout.MIN_GAP, border + 50.0 + DD) if lo is None else lo
    ds = np.arange(floor - DD, hi + DD + 1, 1.0)
    P = {y: np.array([evaluate(Mp, s, border, d, y, hk_mm)["W"] for d in ds]) for y in (-YAW, 0.0, YAW)}
    good = []
    for i, d0 in enumerate(ds):
        if d0 < floor - 1e-9 or i + int(DD) >= len(ds) or i - int(DD) < 0:
            continue
        if all(P[y][i + k] for y in P for k in (-int(DD), 0, int(DD))):
            good.append(float(d0))
    # which single check fails at the floor, for the diagnosis
    return good, floor


def runs(vals):
    if not vals:
        return []
    out = [[vals[0], vals[0]]]
    for v in vals[1:]:
        if v - out[-1][1] <= 1.0 + 1e-9:
            out[-1][1] = v
        else:
            out.append([v, v])
    return [[a, b] for a, b in out]


def gap_for(border, s, rule):
    return layout.recommended_gap(border) if rule == "old" else layout.recommended_gap(border, s)


# ---- MuJoCo ------------------------------------------------------------------------------------------------------------------------------------------

def mj_checks(s, border, d, hk_mm):
    import mujoco
    import collide as C
    soft_limit(True)
    A = kin.load("long")
    res = {}
    # (a) self-collision clearance on rank-1/2 poses (tilt <= 15), board and arm only
    m, dd, pan = C.build_scene("long", s, d, {}, border=border)
    ids = sorted(C.arm_geom_ids(m)); fromto = np.zeros(6)
    WRIST_TREE = {m.body(n).id for n in ("wrist", "gripper", "moving_jaw_so101_v1")}
    pairs = []
    for i, a in enumerate(ids):
        for b in ids[i + 1:]:
            ba, bb = int(m.geom_bodyid[a]), int(m.geom_bodyid[b])
            if ba == bb or int(m.body_parentid[ba]) == bb or int(m.body_parentid[bb]) == ba:
                continue
            if ba in WRIST_TREE and bb in WRIST_TREE:                           # wrist, gripper and moving jaw move together (fixed gap, not a collision risk)
                continue
            pairs.append((a, b))
    psign = C._pan_sign(m, dd)
    worst = 1e9; worst_at = None; unsolved = 0
    heights = [23.5 + 0.265 * hk_mm, 23.5 + 0.65 * hk_mm]
    for rank in (0, 1):
        for f in range(8):
            sq = np.array([(f - 3.5) * s, (rank - 3.5) * s]) / 1000.0
            v = sq - pan; rr = np.hypot(*v) * 1000
            for z in heights:
                q = None
                for tau in (0, 5, 10, 15, -5, -10, -15):
                    q = kin.solve(A, rr, z, tau)
                    if q is not None:
                        break
                if q is None:
                    unsolved += 1; continue
                for j, val in zip(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"), (psign * np.arctan2(-v[0], v[1]), *q, 0.0, 0.9)):
                    dd.qpos[m.joint(j).qposadr[0]] = val
                mujoco.mj_forward(m, dd)
                for a, b in pairs:
                    gd = mujoco.mj_geomDistance(m, dd, a, b, 0.05, fromto)
                    if gd < worst:
                        worst = gd; worst_at = (m.geom(a).name or m.body(m.geom_bodyid[a]).name, m.geom(b).name or m.body(m.geom_bodyid[b]).name, f"{'ab'[0] if False else ''}rank{rank + 1} file{f + 1}")
    res["self_clearance_mm"] = None if worst > 0.049 else round(worst * 1000, 1)
    res["self_clearance_capped"] = bool(worst > 0.049)
    res["self_at"] = worst_at
    res["self_unsolved_poses"] = unsolved
    # (b) neighbour pieces and board slab (collide.py), grasp poses with tilt up to 15 deg
    for scen in ("start", "crowd"):
        r_, why = run_pieces(C, s, d, scen, border, hk_mm)
        blocked = [(int(i // 8), int(i % 8)) for i in np.flatnonzero(np.isnan(r_).ravel())]
        res[f"pieces_{scen}_free"] = int((~np.isnan(r_)).sum())
        res[f"pieces_{scen}_max_tilt"] = None if np.isnan(r_).all() else float(np.nanmax(r_))
        res[f"pieces_{scen}_blocked"] = [f"{'abcdefgh'[f]}{r + 1}" for r, f in blocked]
    return res



def run_pieces(C, s, d, scenario, border, hk_mm, tau_max=15.0, seed=0):
    """collide.run with the king height as a parameter (pieces K 95 / Q 85 / B 70 / N 60 / R 55 / P 50 scaled so the king is hk_mm; grasp heights 0.265 / 0.65 Hk)."""
    A = kin.load("long"); rng = np.random.default_rng(seed)
    if scenario == "start":
        pieces = {(f, r): row[f] for r, row in C.START.items() for f in range(8)}
    else:
        pieces = {(f, r): rng.choice(list("PPPPPPNNBBRRQK")) for f in range(8) for r in range(8)}
    old = dict(C.HK); k = (hk_mm / 95.0) * (57.0 / s)          # build_scene scales heights by s/57
    for p_ in C.HK:
        C.HK[p_] = old[p_] * k
    try:
        m, dd, pan = C.build_scene("long", s, d, pieces, border=border)
    finally:
        C.HK.update(old)
    ids = C.arm_geom_ids(m); res = np.full((8, 8), np.nan); why = {}
    heights = [23.5 + 0.265 * hk_mm, 23.5 + 0.65 * hk_mm]
    psign = C._pan_sign(m, dd)
    for r in range(8):
        for f in range(8):
            sq = np.array([(f - 3.5) * s, (r - 3.5) * s]) / 1000.0; v = sq - pan; rr = np.hypot(*v) * 1000
            tgt = f"pc_{f}_{r}" if (f, r) in pieces else ""
            for tau in sorted(np.arange(-tau_max, tau_max + 1e-9, 5.0), key=abs):
                good = True
                for z in heights:
                    q = kin.solve(A, rr, z, tau)
                    if q is None or C.pose_free(m, dd, ids, q, psign * np.arctan2(-v[0], v[1]), tgt):
                        good = False; break
                if good:
                    res[r, f] = tau; break
    return res, why

# ---- plots -------------------------------------------------------------------------------------------------------------------------------------------

def tile(ax, tl, s, border, title, flags):
    from matplotlib.colors import BoundaryNorm, ListedColormap
    from matplotlib.patches import Rectangle
    cmap = ListedColormap(["#1a7a1a", "#4fc34f", "#ffdd57", "#ff9f40", "#d62728"])
    norm = BoundaryNorm([0, 5, 17, 35, 47, 100], cmap.N)
    b = border
    ax.add_patch(Rectangle((-4 * s - b, -4 * s - b), 8 * s + 2 * b, 8 * s + 2 * b, color="#c9a46a", ec="k", lw=0.5))
    img = np.where(np.isnan(tl), 90, tl)
    for f in range(8):
        for r_ in range(8):
            ax.add_patch(Rectangle(((f - 4) * s, (r_ - 4) * s), s, s, color=cmap(norm(img[r_, f])), ec="k", lw=0.3))
    ax.set_xlim(-300, 300); ax.set_ylim(-250, 300); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title(title, fontsize=7.5)
    ax.text(0, -245, flags, ha="center", va="bottom", fontsize=7)
    return cmap, norm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="results/arm_long"); ap.add_argument("--rule", choices=("old", "new"), default="old")
    ap.add_argument("--no-mujoco", action="store_true"); ap.add_argument("--tag", default="")
    ap.add_argument("--sizes", type=float, nargs="*", default=SIZES, help="subset of square sizes (mm), for parallel jobs")
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    Mp = get_maps(True)
    R = dict(params=dict(lift_soft_deg=LIFT_SOFT_DEG, dd_mm=DD, yaw_deg=YAW, rule=a.rule, hk_range="per size, king_heights()", sizes=SIZES, borders=BORDERS, sites="x=+-(4s+border+35), y=-3.5s,-1.5s"), configs={})
    for s in a.sizes:
        for b in BORDERS:
            for hk in king_heights(s):
                key = f"s{s:g}_b{b:g}_h{hk:g}"
                d0 = gap_for(b, s, a.rule)
                nominal = evaluate(Mp, s, b, d0, 0.0, hk, detail=True)
                combos = {f"d{dd_:+g}_yaw{y:+g}": evaluate(Mp, s, b, d0 + dd_, y, hk) for dd_ in (-DD, 0, DD) for y in (-YAW, 0.0, YAW)}
                allc = {k: all(c[k] for c in combos.values()) for k in ("G", "TR", "TC", "W")}
                good, floor = window(Mp, s, b, hk)
                row = dict(square=s, border=b, hk=hk, d_nominal=d0, floor=floor, nominal={k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in nominal.items()},
                           margin_checks=allc, window=runs(good), n_window=len(good), tilt=np.where(np.isnan(nominal["tilt"]), -1, nominal["tilt"]).tolist())
                R["configs"][key] = row
                print(key, "d0", d0, allc, "window", row["window"], "near_margin", nominal.get("near_margin_mm"), flush=True)
    if not a.no_mujoco:
        for key, row in R["configs"].items():
            if row["hk"] not in (min(king_heights(row["square"])), hk_nominal(row["square"]), max(king_heights(row["square"]))):
                continue                                                       # MuJoCo at the smallest, nominal and tallest king of each size
            row["mujoco"] = mj_checks(row["square"], row["border"], row["d_nominal"], row["hk"])
            print(key, "mujoco", {k: v for k, v in row["mujoco"].items() if "blocked" not in k}, flush=True)
    (out / f"board_sizes{a.tag}.json").write_text(json.dumps(R, indent=1))


if __name__ == "__main__":
    main()
