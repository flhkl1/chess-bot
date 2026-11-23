"""Planner clearance check of the recommended simul-rail build (docs/SIMUL_RAIL.md section 3c; issue #202): one stop in front of one 57 mm board, long arm, fide_c02 at real size, base 102 mm above the table
(the folding-table stack), near gap 100 mm. Stage 1: the planner's own descent (matrix_check.build / Skills.plan_descent: neighbours of the start position, the board, the table, tilt <= 15 deg) for every square x piece type,
with the per-class clearances of stock_placement.class_clearances (taken from branch scorecard, PR #169; it is not on nov21-int yet: set RAIL_SP_DIR to a copy).
Stage 2 (this file): for every planned descent, the arm's collision-mesh points at every densified waypoint against analytic obstacles of the build that the scene does not contain:
  plate (300 x 190 x 6 mm, tested only for arm points below its top plane), beam (80 x 40 mm, 4800 mm), the two nearest strut cross-bars (41.3 mm wide, in the 50 mm board gaps, +-278 mm from the stop, y 0..762), near- and far-edge C-clamps on those bars (top 100 mm above the bar),
  the drag chain (y 55..85 mm behind the pan axis, 21 mm tall on the shelf), the table's near and far edges (the arm must not hang over/under), and the START-POSITION PIECES OF THE NEIGHBOURING BOARDS (+-556 mm and +-1112 mm; bounding cylinders).
Pieces of the stop's own board are planner territory (stage 1).
    python rail_clearance.py OUT.json --types K [--raise-mm 102] [--gap 0.100]      (one job per piece type; run through dibs)"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import chess
import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, os.environ.get("RAIL_SP_DIR", str(HERE)))
import matrix_check as MC  # noqa: E402
from ik_chess import arm as A  # noqa: E402
from ik_chess.geometry import PIECE_SETS  # noqa: E402

PITCH = 0.556
PLATE = dict(hx=0.150, rear=0.095, front=0.060, t=0.006)       # plate edges behind / ahead of the pan axis (the first run had 0.095 ahead: 3.9 mm from the gripper)
BEAM = dict(hy=0.040, h=0.040, below_plate=0.006 + 0.016)
BAR = dict(w=0.0413, h=0.0413, y0=-0.160, y1=0.602, xc=0.278)
CLAMP = dict(w=0.040, h=float(os.environ.get('RAIL_CLAMP_H', '0.100')), depth=0.060)       # clamp height above the bar: 0.100 screw up; 0.020 when the clamp is mounted screw-down (under the table)
CHAIN = dict(y0=-0.085, y1=-0.055, h=0.021, below_beam_top=0.002)


def box_dist(p, lo, hi):
    d = np.maximum(np.maximum(lo - p, p - hi), 0.0)
    return np.linalg.norm(d, axis=1)


def cyl_dist(p, cx, cy, r, z0, z1):
    h = np.hypot(p[:, 0] - cx, p[:, 1] - cy) - r
    v = np.maximum(np.maximum(z0 - p[:, 2], p[:, 2] - z1), 0.0)
    return np.hypot(np.maximum(h, 0.0), v)


def arm_points(mo, q, base_body):
    cl = mo.cl
    pd = cl.pd
    pd.qpos[:] = mo.w.d.qpos
    for a_, v in zip(cl.rb["qadr"], q):
        pd.qpos[a_] = v
    mujoco.mj_kinematics(cl.pm, pd)
    m = cl.pm
    out = []
    for g in cl.arm_g.tolist():
        if m.geom_bodyid[g] == base_body:
            continue
        if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
            a, n = m.mesh_vertadr[m.geom_dataid[g]], m.mesh_vertnum[m.geom_dataid[g]]
            v = m.mesh_vert[a:a + n][:: max(1, n // 300)]
        else:
            s = m.geom_size[g]
            v = np.array([[x, y, z] for x in (-s[0], s[0]) for y in (-s[1], s[1]) for z in (-s[2], s[2])])
        out.append(pd.geom_xpos[g] + v @ pd.geom_xmat[g].reshape(3, 3).T)
    return np.vstack(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out"); ap.add_argument("--types", default="KQRBNP"); ap.add_argument("--raise-mm", type=float, default=102.0); ap.add_argument("--gap", type=float, default=0.100)
    ap.add_argument("--squares", default="")
    a = ap.parse_args()
    t0 = time.time()
    MC.ARMS["long"] = "ext:140,150"
    ps = MC.resolve_set("fide_c02")
    A.LO[3] += np.deg2rad(MC.WRIST_MARGIN_DEG); A.HI[3] -= np.deg2rad(MC.WRIST_MARGIN_DEG)
    L, w, mo, gh = MC.build("long", "b57", ps, a.gap, a.raise_mm * 1e-3)
    try:
        from stock_placement import class_clearances
    except Exception:       # noqa: BLE001
        class_clearances = None
    pan = np.asarray(w.kin.pan_xy, float)
    zr = L.arm_raise
    base_body = w.m.body(w.meta["robots"][0]["base"]).id
    # neighbour boards' pieces (start position), as bounding cylinders
    sq = L.square
    starts = []
    bd = chess.Board()
    for s_, pc in bd.piece_map().items():
        typ = {chess.KING: "king", chess.QUEEN: "queen", chess.ROOK: "rook", chess.BISHOP: "bishop", chess.KNIGHT: "knight", chess.PAWN: "pawn"}[pc.piece_type]
        c = np.asarray(L.square_xy(chess.square_name(s_)), float)
        r = max(PIECE_SETS[ps][typ]["r"]) * L.piece_scale / 1000.0              # the profile radii are in mm
        starts.append((c, r, L.piece_height(typ)))
    seed = np.array([0.0, -0.3, 0.9, 1.0, 0.0])
    from ik_chess.player import Player
    player = Player(w, mo, "oracle")
    pl = chess.Board()
    player.reset(pl)
    far = np.array([3.0, 3.0])
    start_xy = {n: np.array(w.pos(n)) for n in w.names}
    zb = L.board_top
    x0, y0 = pan
    obstacles = {}
    zbeam_top = zr - PLATE["t"] - 0.016
    cells, viol = {}, []
    mins = {k: 9.0 for k in ("plate", "beam", "crossbar", "clamp_near", "clamp_far", "chain", "neighbour_board", "table_edge")}
    worst = {k: None for k in mins}
    sqs = [f + r for r in "12345678" for f in "abcdefgh"] if not a.squares else a.squares.split(",")
    for t in a.types:
        name = f"b_{t}_0"
        for s_name in sqs:
            player.reset(pl)
            sq2n = dict(player.sq2name)
            other = sq2n.get(s_name)
            if other and other != name:
                w.put(other, far, 0.0)
            c = np.asarray(L.square_xy(s_name), float)
            w.put(name, c, 0.0)
            mujoco.mj_forward(w.m, w.d)
            cell = dict(ok=False)
            try:
                plan = mo.plan_descent(name, c, seed, mo.z_top)
            except Exception as e:      # noqa: BLE001
                plan, cell["why"] = None, str(e)[:80]
            if plan is not None:
                cell.update(tilt=float(plan["tilt"]), clear_mm=round(plan["clear"] * 1000, 2), blocked=bool(plan.get("blocked")))
                cell["ok"] = (not cell["blocked"]) and abs(cell["tilt"]) <= 15.0 + 1e-9 and cell["clear_mm"] >= mo.min_clear * 1000 - 1e-6
                qs6 = mo.with_g(plan["qs"], plan["g_open"])
                if class_clearances is not None:
                    try:
                        cell["classes_mm"] = class_clearances(mo, qs6, name)
                    except Exception as e_:      # noqa: BLE001
                        cell["classes_mm"] = {"err": str(e_)[:60]}
                # stage 2: analytic obstacles of the build
                cm = {k: 9.0 for k in mins}
                for q in mo.densify(qs6):
                    P = arm_points(mo, q, base_body)
                    low = P[P[:, 2] < zr - 0.001]
                    if len(low):
                        cm["plate"] = min(cm["plate"], float(box_dist(low, np.array([x0 - PLATE["hx"], y0 - PLATE["rear"], zr - PLATE["t"]]), np.array([x0 + PLATE["hx"], y0 + PLATE["front"], zr])).min()))
                        cm["beam"] = min(cm["beam"], float(box_dist(low, np.array([x0 - 3.0, y0 - BEAM["hy"], zbeam_top - BEAM["h"]]), np.array([x0 + 3.0, y0 + BEAM["hy"], zbeam_top])).min()))
                        cm["chain"] = min(cm["chain"], float(box_dist(low, np.array([x0 - 3.0, y0 + CHAIN["y0"], zbeam_top - CHAIN["below_beam_top"]]), np.array([x0 + 3.0, y0 + CHAIN["y1"], zbeam_top - CHAIN["below_beam_top"] + CHAIN["h"]])).min()))
                    for sx in (-1, 1, -3, 3):
                        xc = x0 + sx * BAR["xc"]
                        if abs(sx) == 1 or True:
                            cm["crossbar"] = min(cm["crossbar"], float(box_dist(P, np.array([xc - BAR["w"] / 2, y0 + BAR["y0"], 0.0]), np.array([xc + BAR["w"] / 2, y0 + BAR["y1"], BAR["h"]])).min()))
                            cm["clamp_near"] = min(cm["clamp_near"], float(box_dist(P, np.array([xc - CLAMP["w"] / 2, y0 + BAR["y0"] - 0.020, 0.0]), np.array([xc + CLAMP["w"] / 2, y0 + BAR["y0"] + CLAMP["depth"], BAR["h"] + CLAMP["h"]])).min()))
                            cm["clamp_far"] = min(cm["clamp_far"], float(box_dist(P, np.array([xc - CLAMP["w"] / 2, y0 + BAR["y1"] - CLAMP["depth"], 0.0]), np.array([xc + CLAMP["w"] / 2, y0 + BAR["y1"] + 0.020, BAR["h"] + CLAMP["h"]])).min()))
                    for off in (-2 * PITCH, -PITCH, PITCH, 2 * PITCH):
                        for (cc, r, h) in starts:
                            if abs(cc[0] + off - x0) > 0.75:
                                continue
                            cm["neighbour_board"] = min(cm["neighbour_board"], float(cyl_dist(P, cc[0] + off, cc[1], r, zb, zb + h).min()))
                    cm["table_edge"] = min(cm["table_edge"], float(np.minimum(P[:, 1] - (y0 + BAR["y0"]), (y0 + BAR["y1"]) - P[:, 1])[P[:, 2] < 0.2].min()) if (P[:, 2] < 0.2).any() else 9.0)
                cell["rail_mm"] = {k: round(v * 1000, 1) for k, v in cm.items()}
                for k, v in cm.items():
                    if v < mins[k]:
                        mins[k] = v; worst[k] = f"{t}:{s_name}"
                    if k != "table_edge" and v < 0.0:
                        viol.append(f"{t}:{s_name}:{k}")
            w.put(name, start_xy[name][:2], 0.0)
            if other and other != name:
                w.put(other, start_xy[other][:2], 0.0)
            cells[f"{t}:{s_name}"] = cell
            print(t, s_name, cell.get("ok"), cell.get("rail_mm"), flush=True)
    okc = [v for v in cells.values() if v.get("ok")]
    rec = dict(raise_mm=a.raise_mm, near_gap_m=a.gap, types=a.types, n_cells=len(cells), n_planner_ok=len(okc), planner_failing=[k for k, v in cells.items() if not v.get("ok")],
               rail_min_clearance_mm={k: round(v * 1000, 1) for k, v in mins.items()}, rail_worst_cell=worst, rail_violations=viol,
               max_tilt=max((abs(v["tilt"]) for v in okc), default=None), seconds=round(time.time() - t0), cells=cells)
    Path(a.out).write_text(json.dumps(rec, default=float))
    print(json.dumps({k: v for k, v in rec.items() if k != "cells"}, default=float)[:1500])


if __name__ == "__main__":
    main()
