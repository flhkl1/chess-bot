"""Planner clearance check of the simul-rail variants (docs/SIMUL_RAIL.md section 3c-3d; issue #202): long arm, fide_c02 at real size, 57 mm board, base 103.3 mm above the table (the strut stack), 100 mm from the pan axis to the playing edge.
Stage 1: the planner's own descent (matrix_check.build / Skills.plan_descent: neighbours of the start position, board, table, clock, tilt <= 15 deg) for every square of the stop's file group x piece type, plus stock_placement.class_clearances
(from branch scorecard, PR #169; set RAIL_SP_DIR to a copy). The sim's graveyard trays are moved 0.6 m away (the build has no per-board trays; the carriage tray is not modelled).
Stage 2: every planned descent, the CLOCK PRESS after the move (Skills.press at the board's own clock, the sim's 100 x 40 x 35 mm block standing on the strut to the board's +rail side) and the HOME pose, against analytic obstacles of the build:
plate, beam, the strut cross-bars (41.3 mm, in the 50 mm board gaps), the left neighbour's clock, the near/far-edge clamps (R), the drag chain, the table edges, and the START-POSITION PIECES OF THE NEIGHBOURING BOARDS (bounding cylinders).
Variants:  R  one row, arm faces the board, one stop per board (squares: all 64)      B  two rows facing, tables side by side, arm along the rail, 4 stops per board (files 2j, 2j+1 per stop), rows A (board at -x, pan about +92.5) and B (+x, about -87.5)
    python rail_clearance.py OUT.json --variant R --types K
    python rail_clearance.py OUT.json --variant B --row A --stop 0 --types K            (stop j serves files 2j and 2j+1)
Run one job per (variant, row, stop, type) through dibs."""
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

GAPB = float(os.environ.get("RAIL_GAP_BOARDS", "0.070"))                 # clear gap between boards (0.050; 0.070 for a DGT 3000)
PITCH = 0.506 + GAPB
BAR = dict(w=0.0413, h=float(os.environ.get("RAIL_BAR_H", "0.0413")), xc=0.253 + GAPB / 2)      # strut height: 0.0413 (square) or 0.0206 (half-height channel)
CLAMP = dict(w=0.040, h=0.020, depth=0.060)             # clamps mounted screw-down (under the table lip): 20 mm above the bar
CLOCKS = {                      # real clocks: (long axis across the table, short axis along the rail, height) in m; sources in docs/SIMUL_RAIL.md section 3e
    "dgt1001": (0.155, 0.060, 0.042), "dgt3000": (0.166, 0.114, 0.065), "compact": (0.140, 0.087, 0.050), "sim": (0.100, 0.040, 0.035),
}
_ck = CLOCKS[os.environ.get("RAIL_CLOCK", "dgt3000")]
CLOCK = dict(long=_ck[0], short=_ck[1], h=_ck[2], y0_R=0.250 - 0.160, dv0_B=0.090)         # R: clock starts 250 mm from the near edge (plate front at 220); B: starts 90 mm from the seam
CLOCK["y_R"] = CLOCK["y0_R"] + CLOCK["long"] / 2
CLOCK["dv_B"] = CLOCK["dv0_B"] + CLOCK["long"] / 2
PAN_LO, PAN_HI, PAN_MARGIN = -114.9, 119.9, 2.5          # calibrated range of the nov21 follower (docs/SIMUL_RAIL.md 6d)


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
    ap.add_argument("out"); ap.add_argument("--variant", default="R"); ap.add_argument("--row", default="A"); ap.add_argument("--stop", type=int, default=0)
    ap.add_argument("--types", default="KQRBNP"); ap.add_argument("--raise-mm", type=float, default=103.3); ap.add_argument("--gap", type=float, default=0.100)
    ap.add_argument("--squares", default=""); ap.add_argument("--no-press", action="store_true")
    a = ap.parse_args()
    t0 = time.time()
    MC.ARMS["long"] = "ext:140,150"
    ps = MC.resolve_set("fide_c02")
    A.LO[3] += np.deg2rad(MC.WRIST_MARGIN_DEG); A.HI[3] -= np.deg2rad(MC.WRIST_MARGIN_DEG)
    B = a.variant == "B"
    if B:
        A.LO[0] = np.deg2rad(PAN_LO + PAN_MARGIN); A.HI[0] = np.deg2rad(PAN_HI - PAN_MARGIN)
    raise_m = a.raise_mm * 1e-3
    row_sign = -1.0 if a.row == "A" else +1.0            # B: board at -x (row A, yaw +90) or +x (row B, yaw -90); v = x - pan_x
    j = a.stop
    orig_make = MC.make_layout
    extra = {}

    def make_layout(arm, board, pset, near_gap, raise_m_):
        L_ = orig_make(arm, board, pset, near_gap, raise_m_)
        py = 0.0388
        if not B:
            L_ = L_.with_(tray_gap=0.6, clock_center=(BAR["xc"], py + CLOCK["y_R"]), clock_yaw_deg=90.0, clock_size=(CLOCK["long"], CLOCK["short"], CLOCK["h"] + BAR["h"]), button_dx=CLOCK["long"] / 2 - 0.032)
        else:
            s = L_.square
            px = 0.0388 * np.sin(np.deg2rad(2.5))                                  # robot yaw -2.5 deg moves the pan axis by 1.7 mm
            L_ = L_.with_(robots=((0.0, 0.0, -2.5),), tray_gap=0.6, yaw_deg=(90.0 if row_sign < 0 else -90.0), center=(px + row_sign * (a.gap + 4 * s), py))
            sq = [f"{chr(97 + f)}{r + 1}" for f in (2 * j, 2 * j + 1) for r in range(8)]
            my = float(np.mean([L_.square_xy(q)[1] for q in sq]))
            ub = py - my                                                            # shift the board centre along the rail so the file pair sits at u = 0
            L_ = L_.with_(center=(L_.center[0], L_.center[1] + ub))
            ub_ = L_.center[1] - py
            cyaw = 180.0 if row_sign < 0 else 0.0
            L_ = L_.with_(clock_center=(px + row_sign * CLOCK["dv_B"], py + ub_ + BAR["xc"]), clock_yaw_deg=cyaw, clock_size=(CLOCK["long"], CLOCK["short"], CLOCK["h"] + BAR["h"]), button_dx=CLOCK["long"] / 2 - 0.032)
        extra["L"] = L_
        return L_

    MC.make_layout = make_layout
    L, w, mo, gh = MC.build("long", "b57", ps, a.gap, raise_m)
    MC.make_layout = orig_make
    try:
        from stock_placement import class_clearances
    except Exception:       # noqa: BLE001
        class_clearances = None
    pan = np.asarray(w.kin.pan_xy, float)
    zr = L.arm_raise
    zbeam_top = zr - 0.006 - 0.016
    base_body = w.m.body(w.meta["robots"][0]["base"]).id
    zb = L.board_top
    # --- local frame (u along the rail, v across), relative to the pan axis
    def loc(P):
        d = P[:, :2] - pan
        return np.c_[d[:, 0], d[:, 1], P[:, 2]] if not B else np.c_[d[:, 1], d[:, 0], P[:, 2]]      # R: u = x, v = y;  B: u = y (rail), v = x
    # board centre in local coordinates and neighbour offsets (translations of the whole board along the rail)
    cen = np.asarray(L.center, float) - pan
    u_b = (cen[0] if not B else cen[1])
    starts = []
    typ_name = {chess.KING: "king", chess.QUEEN: "queen", chess.ROOK: "rook", chess.BISHOP: "bishop", chess.KNIGHT: "knight", chess.PAWN: "pawn"}
    for s_, pc in chess.Board().piece_map().items():
        typ = typ_name[pc.piece_type]
        c = np.asarray(L.square_xy(chess.square_name(s_)), float)
        r = max(PIECE_SETS[ps][typ]["r"]) * L.piece_scale / 1000.0
        starts.append((c, r, L.piece_height(typ)))
    seed = np.array([0.0, -0.3, 0.9, 1.0, 0.0])
    from ik_chess.player import Player
    player = Player(w, mo, "oracle")
    pl = chess.Board()
    player.reset(pl)
    far = np.array([3.0, 3.0])
    start_xy = {n: np.array(w.pos(n)) for n in w.names}
    v_lo, v_hi = (-0.160, 0.602) if not B else (-0.762, 0.762)
    names = ("plate", "beam", "crossbar", "clamp_near", "clamp_far", "chain", "neighbour_board", "neighbour_clock", "table_edge")
    mins = {k: 9.0 for k in names}
    worst = {k: None for k in names}
    viol = []

    def analyse(P, tag, cm):
        U = loc(P)
        low = U[U[:, 2] < zr - 0.001]
        if not B:
            pl_lo, pl_hi = (-0.150, -0.095), (0.150, 0.060)
        else:
            pl_lo, pl_hi = (-0.198, -0.055), (0.102, 0.055)
        if len(low):
            cm["plate"] = min(cm["plate"], float(box_dist(low, np.array([pl_lo[0], pl_lo[1], zr - 0.006]), np.array([pl_hi[0], pl_hi[1], zr])).min()))
            cm["beam"] = min(cm["beam"], float(box_dist(low, np.array([-9, -0.040, zbeam_top - 0.040]), np.array([9, 0.040, zbeam_top])).min()))
        if B:                                                       # vertical-plane loop on the row-1 side (v > 0): 37 mm wide, from the shelf (beam top - 20 mm) up 77 mm; tested with ALL arm points (the loop is above the plate underside)
            cm["chain"] = min(cm["chain"], float(box_dist(U, np.array([-9, 0.057, zbeam_top - 0.020]), np.array([9, 0.094, zbeam_top - 0.020 + 0.077])).min()))
        for k in range(-3, 4):                                          # bars at board centre +-278 mm + k x 556 mm
            for sgn in (-1, 1):
                uc = u_b + sgn * BAR["xc"] + k * PITCH
                if abs(uc) > 0.9:
                    continue
                cm["crossbar"] = min(cm["crossbar"], float(box_dist(U, np.array([uc - BAR["w"] / 2, v_lo, 0.0]), np.array([uc + BAR["w"] / 2, v_hi, BAR["h"]])).min()))
                if not B:
                    cm["clamp_near"] = min(cm["clamp_near"], float(box_dist(U, np.array([uc - CLAMP["w"] / 2, v_lo - 0.020, 0.0]), np.array([uc + CLAMP["w"] / 2, v_lo + CLAMP["depth"], BAR["h"] + CLAMP["h"]])).min()))
                    cm["clamp_far"] = min(cm["clamp_far"], float(box_dist(U, np.array([uc - CLAMP["w"] / 2, v_hi - CLAMP["depth"], 0.0]), np.array([uc + CLAMP["w"] / 2, v_hi + 0.020, BAR["h"] + CLAMP["h"]])).min()))
        # the left neighbour's clock (board k-1) on the bar at u_b - 278 (own clock is in the sim); clock footprint 100 (long, across the table) x 40
        uc = u_b - BAR["xc"]
        vc = (CLOCK["y_R"] if not B else row_sign * CLOCK["dv_B"])
        cm["neighbour_clock"] = min(cm["neighbour_clock"], float(box_dist(U, np.array([uc - CLOCK["short"] / 2, vc - CLOCK["long"] / 2, 0.0]), np.array([uc + CLOCK["short"] / 2, vc + CLOCK["long"] / 2, BAR["h"] + CLOCK["h"] + 0.010])).min()))
        # neighbouring boards' start-position pieces (same row): translate the whole board by +-556 mm and +-1112 mm along the rail
        for off in (-2 * PITCH, -PITCH, PITCH, 2 * PITCH):
            for (cc, r, h) in starts:
                dd = cc - pan
                uu, vv = (dd[0], dd[1]) if not B else (dd[1], dd[0])
                if abs(uu + off) > 0.75:
                    continue
                cx, cy = (uu + off, vv)
                cm["neighbour_board"] = min(cm["neighbour_board"], float(cyl_dist(U, cx, cy, r, zb, zb + h) .min()) if False else float(np.hypot(np.maximum(np.hypot(U[:, 0] - cx, U[:, 1] - cy) - r, 0.0), np.maximum(np.maximum(zb - U[:, 2], U[:, 2] - (zb + h)), 0.0)).min()))
        sel = U[:, 2] < 0.2
        if sel.any():
            cm["table_edge"] = min(cm["table_edge"], float(np.minimum(U[sel, 1] - v_lo, v_hi - U[sel, 1]).min()))

    def record(cm, tag):
        for k, v in cm.items():
            if v < mins[k]:
                mins[k] = v; worst[k] = tag
            if k != "table_edge" and v < 0.0:
                viol.append(f"{tag}:{k}")

    extra_stage = {}
    # ---- home pose and the clock press (once per job, on a fresh world)
    cm = {k: 9.0 for k in names}
    analyse(arm_points(mo, np.asarray(w.home_q[0], float), base_body), "home", cm)
    record(cm, "home")
    extra_stage["home_mm"] = {k: round(v * 1000, 1) for k, v in cm.items()}
    press = dict(done=False)
    if not a.no_press and L.has_clock:      # chess clocks removed 2026-12-05: no press stage on the default (clock-less) layout
        paths = []
        orig_go = mo._go

        def rec_go(path, *aa, **kk):
            try:
                paths.append(np.array(path, float))
            except Exception:       # noqa: BLE001
                pass
            return orig_go(path, *aa, **kk)
        mo._go = rec_go
        try:
            who = "w" if L.robot_white[0] else "b"
            mo.at_home = False                                          # the imaging 'ready pose' table has no entry for this layout: press from the current (home) pose
            w.reset_arms()                                              # arm at the home pose (MC.build leaves it at q = 0)
            mo.at_home = False
            plog = []
            mo.log = lambda *aa, **kk: plog.append(" ".join(str(x) for x in aa))
            press["q_now_before"] = [round(float(x), 3) for x in mo.q_now()[:6]]
            mo.press(L.button_xy(L.robot_white[0]), who)
            press["done"] = True
        except Exception as e:      # noqa: BLE001
            press["why"] = repr(e)[:120]
        mo._go = orig_go
        press["travel_log"] = [l for l in plog if "travel_to_clock" in l or "IK fail" in l or "joint bridge" in l][:20] if 'plog' in dir() else []
        cm = {k: 9.0 for k in names}
        for p_ in paths:
            if p_.ndim == 2 and p_.shape[1] >= 5:
                for q in (p_[::2] if len(p_) > 4 else p_):
                    analyse(arm_points(mo, q, base_body), "press", cm)
        record(cm, "press")
        press["clearance_mm"] = {k: round(v * 1000, 1) for k, v in cm.items()}
        press["n_waypoints"] = int(sum(len(p_) for p_ in paths))
        # restore the world
        w.reset_arms()
    extra_stage["press"] = press
    cells = {}
    if a.squares:
        sqs = a.squares.split(",")
    elif B:
        sqs = [f"{chr(97 + f)}{r + 1}" for f in (2 * j, 2 * j + 1) for r in range(8)]
    else:
        sqs = [f + r for r in "12345678" for f in "abcdefgh"]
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
                cm = {k: 9.0 for k in names}
                for q in mo.densify(qs6):
                    analyse(arm_points(mo, q, base_body), f"{t}:{s_name}", cm)
                cell["rail_mm"] = {k: round(v * 1000, 1) for k, v in cm.items()}
                record(cm, f"{t}:{s_name}")
            w.put(name, start_xy[name][:2], 0.0)
            if other and other != name:
                w.put(other, start_xy[other][:2], 0.0)
            cells[f"{t}:{s_name}"] = cell
            print(t, s_name, cell.get("ok"), cell.get("rail_mm"), flush=True)
    okc = [v for v in cells.values() if v.get("ok")]
    cl = [c["classes_mm"] for c in okc if isinstance(c.get("classes_mm"), dict) and "neighbours" in c["classes_mm"]]
    rec = dict(variant=a.variant, row=a.row, stop=j, raise_mm=a.raise_mm, near_gap_m=a.gap, types=a.types, n_cells=len(cells), n_planner_ok=len(okc), planner_failing=[k for k, v in cells.items() if not v.get("ok")],
               rail_min_clearance_mm={k: round(v * 1000, 1) for k, v in mins.items()}, rail_worst_cell=worst, rail_violations=viol, home_and_press=extra_stage,
               planner_classes_min_mm=({k: min(c[k] for c in cl) for k in ("neighbours", "static", "floor", "target")} if cl else None),
               max_tilt=max((abs(v["tilt"]) for v in okc), default=None), seconds=round(time.time() - t0), cells=cells)
    Path(a.out).write_text(json.dumps(rec, default=float))
    print(json.dumps({k: v for k, v in rec.items() if k != "cells"}, default=float)[:2000])


if __name__ == "__main__":
    main()
