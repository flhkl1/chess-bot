"""Carriage-bin reach study (analysis only; docs/SIMUL_RAIL.md, "Graveyard (#324)"; PR #315). Run from the repo root under dibs: python ik_chess/scripts/bin_reach.py (about 16 min, 810 MB). For the stock ("short") and extended ("ext:140,150") arms: where, in the arm base frame (u right, v forward of the pan axis, pan 0 = forward), can the
gripper hold a piece 40 mm above a bin rim of height h (rim = the carriage plate top + h) with an approach tilt <= 30 deg; and which cells the arm occupies at its upright rest pose (HOME_Q) below 60 mm above
the plate. Prints one BIN line per arm / rim height with the reachable cells and the rest-pose footprint."""
import sys, json, importlib.util as u, numpy as np, mujoco
from pathlib import Path
ROOT = str(Path(__file__).resolve().parents[2])
sys.path[:0] = [ROOT + "/ik_chess", ROOT + "/src"]
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.reach import SEEDS
from ik_chess import arm as ARM
STEP = 25
GRID = list(range(-200, 201, STEP))
def build(arm):
    L = layout_for(0.057, arm, border=0.025, robot_white=True, piece_set="fide_c02")
    sx, sy = 0.3852, 0.160
    L = L.with_(center=(sx, 0.488), yaw_deg=180.0, robots=((sx, sy - 0.0388, 0.0),), arm_raise=0.1033, board_thick=0.020, tray_gap=0.6)
    return L, SimWorld(L, seed=7, arm=arm, offset_frac=0.0)
def reach_cell(kin, p, tilts=(0.0, 10.0, -10.0, 20.0, -20.0, 30.0, -30.0)):
    for t in tilts:
        for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
            for sd in SEEDS:
                q, e, te, he = kin.solve(p, yaw, t, sd, iters=60)
                if e < 1e-3 and te < 2.0 and abs(he) < 0.05:
                    return True
    return False
for arm in ("short", "ext:140,150"):
    L, w = build(arm)
    mo = Skills(w, 0, log=None)
    kin = w.kins[0]
    pan = mo.kin.pan_xy
    # rest pose footprint: world AABB of the arm's collision geoms below plate + 60 mm
    m, d = w.m, w.d
    rb = w.meta["robots"][0]
    q = np.zeros(6); q[:5] = ARM.HOME_Q[:5]
    for a, v in zip(rb["qadr"][:5], q[:5]): d.qpos[a] = v
    mujoco.mj_forward(m, d)
    occ = set()
    plate = L.arm_raise
    arm_bodies = set()
    for b in range(m.nbody):
        n = m.body(b).name
        if n.startswith("r0_") or n == "base":
            arm_bodies.add(b)
    for g in range(m.ngeom):
        if m.geom_bodyid[g] not in arm_bodies or m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0:
            continue
        c, R, half = d.geom_xpos[g], d.geom_xmat[g].reshape(3, 3), m.geom_size[g]
        aabb = m.geom_aabb[g]  # center offset + half extents in the geom frame
        cs = aabb[:3]; hs = aabb[3:]
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * hs + cs
        W = (R @ corners.T).T + c
        if W[:, 2].min() > plate + 0.06:
            continue
        lo, hi = W[:, :2].min(0) - pan, W[:, :2].max(0) - pan
        for uu in GRID:
            for vv in GRID:
                if lo[0] - 0.01 <= uu / 1000 <= hi[0] + 0.01 and lo[1] - 0.01 <= vv / 1000 <= hi[1] + 0.01:
                    occ.add((uu, vv))
    print("BIN", json.dumps(dict(arm=arm, kind="rest_footprint_cells_mm_(u,v)", cells=sorted(occ))), flush=True)
    for h in (0.020, 0.040):
        z = plate + h + 0.040 + 0.020          # rim + 40 mm drop height + the held piece's grasp offset
        ok = []
        for uu in GRID:
            for vv in GRID:
                p = [pan[0] + uu / 1000.0, pan[1] + vv / 1000.0, z]
                if reach_cell(kin, p):
                    ok.append((uu, vv))
        print("BIN", json.dumps(dict(arm=arm, kind="reachable_cells", rim_h_mm=int(h * 1000), z_tcp_mm=round(z * 1000, 1), n=len(ok), cells=ok)), flush=True)
    del w, mo
