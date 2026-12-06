"""B-wood graveyard design (analysis only; docs/SIMUL_RAIL.md "Graveyard (#324)"; PR #315). Run: python ik_chess/scripts/graveyard_design.py [BOARD ...] under dibs.
B-wood graveyard design: orderly slots on the TABLE beside each board (no bin), up to 15 captured pieces + a spare queen, at the board's fixed station.
For each board and station (dead-centre dx=0 and off-centre dx=-170 mm): the table cells that are free (not board, clock, beam, table edge) and within reach (tilt <= 15 deg at the pawn and the queen
grasp heights, TCP at table height + grasp height), then the best axis-aligned grid of slots of pitch = widest base of the board's piece set + 12 mm. Prints GD lines."""
import sys, json, gc, importlib.util as u, numpy as np, time
from pathlib import Path
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("rbw", ROOT + "/ik_chess/scripts/reach_bwood.py"); R = u.module_from_spec(sp); sp.loader.exec_module(R)
from ik_chess.geometry import piece_footprint
from ik_chess.motion import Skills
from ik_chess.reach import SEEDS
J = R.J
TABLE = (J["table"]["x0"], J["table"]["x1"], J["table"]["y0"], J["table"]["y1"])
STEP = 20.0
CLEAR = 12.0               # mm between neighbouring slots' pieces (jaw thickness + planner clearance)
# the two beams AND the 70 mm channel between them (belt, cable loop, carriage hold-down wheels): one forbidden band along the whole rail
BEAMS = [(60.0, 2440.0, min(b["y0"] for b in J["beams"]) - 8, max(b["y1"] for b in J["beams"]) + 8)]

def rects_occupied(bi):
    bds = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))
    rs = [(b["x_left"], b["x_right"], min(b["y_near"], b["y_far"]), max(b["y_near"], b["y_far"])) for b in bds]
    for c in J["clocks"]:
        sx, sy = c["size_mm"][0], c["size_mm"][1]
        rs.append((c["x"] - sx / 2 - 4, c["x"] + sx / 2 + 4, c["y"] - sy / 2 - 4, c["y"] + sy / 2 + 4))
    return rs + BEAMS

def tilt_ok(kin, xy_m, z_m, tilts=(0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0)):
    for t in tilts:
        for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
            for sd in SEEDS:
                q, e, te, he = kin.solve([xy_m[0], xy_m[1], z_m], yaw, t, sd, iters=60)
                if e < 1e-3 and te < 2.0 and abs(he) < 0.05:
                    return abs(t)
    return None

def analyse(bi, dxm):
    t0 = time.time()
    w, L, bd = R.make(bi)
    mo = Skills(w, 0, log=None)
    kin = w.kins[0]
    pan = np.asarray(mo.kin.pan_xy) + np.array([dxm / 1000.0, 0.0])      # station dx mm along the rail (+x): the arm base moves; targets stay put
    # the kinematic solve is in world coordinates of the unmoved base: shift the target instead (target - dx)
    gh = {t: mo.spec(n)[1] for t, n in (("pawn", next(n for n in w.names if "_P_" in n)), ("queen", next(n for n in w.names if "_Q_" in n)))}
    fp = max(piece_footprint(L.piece_set).values())
    pitch = (fp * 1000.0) + CLEAR
    occ = rects_occupied(bi)
    xs = np.arange(TABLE[0] + 10, TABLE[1] - 10, STEP); ys = np.arange(TABLE[2] + 10, TABLE[3] - 10, STEP)
    seam_y = J["table"]["y1"] / 2
    row = bd["row"]
    free = np.zeros((len(ys), len(xs)), bool); reach = np.full((len(ys), len(xs)), 99.0)
    rad = fp * 1000.0 / 2 + 3
    for iy, y in enumerate(ys):
        for ix, x in enumerate(xs):
            if any(r[0] - rad < x < r[1] + rad and r[2] - rad < y < r[3] + rad for r in occ):
                continue
            if (row == 1 and y > seam_y) or (row == 2 and y < seam_y):
                continue                              # slots beside the board's OWN row only
            free[iy, ix] = True
            d = np.array([x, y]) - np.array([pan[0] * 1000.0, pan[1] * 1000.0])
            if np.linalg.norm(d) > 480:
                continue
            fwd = np.array([1.0, 0.0])              # the arm faces +x (yaw -92.5)
            v = d @ fwd; uu = d[1]
            if v < -110 or (abs(uu) < 90 and abs(v) < 100):
                continue
            tgt = np.array([x / 1000.0 - dxm / 1000.0, y / 1000.0])
            worst = 0.0
            for typ in ("pawn", "queen"):
                tl = tilt_ok(kin, tgt, gh[typ] + 0.0008)
                if tl is None:
                    worst = 99.0; break
                worst = max(worst, tl)
            reach[iy, ix] = worst
    ok = free & (reach <= 15.0)
    best = (0, None)
    if not ok.any():
        print("GD", json.dumps(dict(board=bi, station_dx_mm=dxm, best_slots=0, note="no free reachable cell")), flush=True)
        del w, mo; gc.collect(); return
    iyy, ixx = np.nonzero(ok)
    bx0, bx1 = xs[ixx.min()] - 8 * pitch, xs[ixx.max()] + 8 * pitch
    by0, by1 = ys[iyy.min()] - 8 * pitch, ys[iyy.max()] + 8 * pitch
    for (nc, nr) in ((4, 4), (2, 8), (8, 2), (3, 6), (6, 3), (5, 4), (4, 5)):
        for x0 in np.arange(max(TABLE[0] + 20, bx0), min(TABLE[1] - 20, bx1), 10.0):
            for y0 in np.arange(max(TABLE[2] + 20, by0), min(TABLE[3] - 20, by1), 10.0):
                n = 0; tl = []
                for i in range(nc):
                    for j in range(nr):
                        x = x0 + i * pitch; y = y0 + j * pitch
                        ix = int(round((x - xs[0]) / STEP)); iy = int(round((y - ys[0]) / STEP))
                        if 0 <= ix < len(xs) and 0 <= iy < len(ys) and ok[iy, ix]:
                            n += 1; tl.append(reach[iy, ix])
                n = min(n, 16)
                if n > best[0]:
                    best = (n, dict(cols=nc, rows=nr, x0=float(x0), y0=float(y0), pitch=round(pitch, 1), max_tilt=max(tl) if tl else None))
    free_reach_cells = int(ok.sum())
    out = dict(board=bi, row=row, index=bd["index"], station_dx_mm=dxm, station_x_mm=bd["centre_x"] + dxm, footprint_mm=round(fp * 1000, 1), pitch_mm=round(pitch, 1), gh_mm={k: round(v * 1000, 1) for k, v in gh.items()},
               free_and_reachable_cells=free_reach_cells, cell_mm=STEP, best_slots=best[0], best=best[1], s=round(time.time() - t0))
    print("GD", json.dumps(out), flush=True)
    # coarse map of ok cells (one char per 40 mm), for the record
    sub = ok[::2, ::2]
    print("GDMAP", bi, dxm, "x0", xs[0], "y0", ys[0], "step", STEP * 2)
    for iy in range(sub.shape[0] - 1, -1, -1):
        print("GDMAP " + "".join("#" if sub[iy, ix] else "." for ix in range(sub.shape[1])))
    del w, mo; gc.collect()

if __name__ == "__main__":
    for bi in [int(a) for a in sys.argv[1:]] or range(8):
        for dxm in (0.0, -170.0):
            analyse(bi, dxm)
