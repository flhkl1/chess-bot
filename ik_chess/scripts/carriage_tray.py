"""Slotted tray riding on the B-wood carriage (analysis only; PR #315, docs/SIMUL_RAIL.md "Graveyard (#324)"): an orderly grid of piece slots in FRONT of the arm (arm frame: v forward along the rail), u within +-55 mm
(the carriage plate and the 110 mm between the beams). For board BI's piece set: the slots (pitch = widest base + 12 mm and + 4 mm) whose drop point (tray floor 10 mm above the plate + the piece's grasp height) the arm
reaches at <= 15 deg of tilt for a pawn and a queen. Prints CT json lines. Kinematic only."""
import sys, json, gc, importlib.util as u, numpy as np
from pathlib import Path
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("gd", ROOT + "/ik_chess/scripts/graveyard_design.py"); G = u.module_from_spec(sp); sp.loader.exec_module(G)
from ik_chess.geometry import piece_footprint
from ik_chess.motion import Skills
bi = int(sys.argv[1])
w, L, bd = G.R.make(bi)
mo = Skills(w, 0, log=None)
kin = w.kins[0]
pan = np.asarray(mo.kin.pan_xy)
th = np.deg2rad(L.robots[0][2])
fwd = np.array([-np.sin(th), np.cos(th)]); left = np.array([-fwd[1], fwd[0]])
gh = {t: mo.spec(n)[1] for t, n in (("pawn", next(n for n in w.names if "_P_" in n)), ("queen", next(n for n in w.names if "_Q_" in n)))}
fp = max(piece_footprint(L.piece_set).values()) * 1000
plate_z = L.arm_raise                                  # the arm base sits on the plate top
FLOOR = 0.010
def ok(u_mm, v_mm):
    p = pan + fwd * v_mm / 1000.0 + left * u_mm / 1000.0
    return all(G.tilt_ok(kin, p, plate_z + FLOOR + gh[t] + 0.0008) is not None for t in ("pawn", "queen"))
res = dict(board=bi, set=L.piece_set, footprint_mm=round(fp, 1))
for lab, extra in (("pitch+12", 12.0), ("pitch+4", 4.0)):
    pitch = fp + extra
    ncols = int(110.0 // pitch)                          # columns across the 110 mm
    us = [(-(ncols - 1) / 2 + i) * pitch for i in range(ncols)]
    rows_ok = []
    v = 110.0
    while v <= 500.0:
        if all(ok(uu, v) for uu in us):
            rows_ok.append(v)
        v += pitch
    # contiguous rows from v = 110 (a tray is a block, not scattered cells)
    n_rows = 0
    v = 110.0
    while v <= 500.0 and all(ok(uu, v) for uu in us):
        n_rows += 1; v += pitch
    res[lab] = dict(pitch_mm=round(pitch, 1), columns=ncols, contiguous_rows_reachable=n_rows, slots=ncols * n_rows, tray_length_mm=round(n_rows * pitch + 10, 0), reachable_rows_any=len(rows_ok))
print("CT", json.dumps(res), flush=True)
