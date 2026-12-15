"""B-wood graveyard with the carriage free to SLIDE (user 2026-11-25: "ok maybe you can have the robot move along the slider then"; PR #315, #324). ANALYSIS, kinematic reach, final layout (55 mm board in row 1 #0, row 2 #0 trimmed 15 mm).
The robot's own move is made from the fixed station (dx -170 mm); only the graveyard leg slides the carriage (travel x 58..2288 mm). For every board: the table cells that are free (not a board, a clock, the beams+channel, the table edge, only the board's OWN row side),
reachable at <= 15 deg for BOTH a pawn and a queen from SOME carriage position (reach is a function of the cell's offset from the pan axis; pan inside the real -114.9..+119.9 deg range), then the best orderly grid(s) of slots at pitch = widest base + 12 mm and + 4 mm,
fewest sliding first. Prints GS lines and writes OUT/slots.json (slot world positions in fill order + the carriage x for each).  python graveyard_slide.py OUTDIR [BOARD ...]"""
import sys, json, gc, time, importlib.util as u
from pathlib import Path
import numpy as np
ROOT = str(Path(__file__).resolve().parents[2])
sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("gd", ROOT + "/ik_chess/scripts/graveyard_design.py"); G = u.module_from_spec(sp); sp.loader.exec_module(G)
R = G.R; J = R.J
R.apply_final(J)
from ik_chess.geometry import piece_footprint
from ik_chess.motion import Skills
out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
STEP = 10.0
CLEAR = (12.0, 4.0)
PAN_LO, PAN_HI = -114.9, 119.9
TRAVEL = tuple(J["carriage_travel_x"])
import os
need = int(os.environ.get("GS_NEED", "17"))      # 15 captures + the two spare queens (a single robot serves both colours: slots 0 and 1 are spare queens, first_free_slot = 2)

# ---- the reach map in the arm frame (a ahead along +x, b = y - seam); cached in OUT/reach_map_tilt.npy (it does not depend on the board)
A = np.arange(-120, 501, STEP); B = np.arange(-500, 501, STEP)
if (out / "reach_map_tilt.npy").exists():
    tilt = np.load(out / "reach_map_tilt.npy")
    print("GS map cached", json.dumps(dict(cells_ok=int((tilt <= 15).sum()), cells=int(tilt.size))), flush=True)
else:
    w, L, bd = R.make(3)
    mo = Skills(w, 0, log=None); kin = w.kins[0]
    pan = np.asarray(mo.kin.pan_xy).copy()
    gh = {t: mo.spec(n)[1] for t, n in (("pawn", next(n for n in w.names if "_P_" in n)), ("queen", next(n for n in w.names if "_Q_" in n)))}
    th = np.deg2rad(L.robots[0][2]); fwd = np.array([-np.sin(th), np.cos(th)]); left = np.array([-fwd[1], fwd[0]])
    t0 = time.time()
    tilt = np.full((len(B), len(A)), 99.0)
    for ib, b in enumerate(B):
        for ia, a in enumerate(A):
            dd = np.array([a, b])
            if np.linalg.norm(dd) > 500 or (a < -110) or (abs(b) < 90 and abs(a) < 100):
                continue
            pan_deg = np.degrees(np.arctan2(left @ dd, fwd @ dd))
            if not (PAN_LO <= pan_deg <= PAN_HI):
                continue
            tgt = np.array([pan[0] + a / 1000.0, pan[1] + b / 1000.0])
            worst = 0.0
            for typ in ("pawn", "queen"):
                tl = G.tilt_ok(kin, tgt, gh[typ] + 0.0008)
                if tl is None:
                    worst = 99.0; break
                worst = max(worst, tl)
            tilt[ib, ia] = worst
    print("GS map", json.dumps(dict(cells_ok=int((tilt <= 15).sum()), cells=int(tilt.size), gh_mm={k: round(v * 1000, 1) for k, v in gh.items()}, s=round(time.time() - t0))), flush=True)
    np.save(out / "reach_map_tilt.npy", tilt); np.save(out / "reach_map_axes.npy", np.array([A, B[:len(A)] if False else B], dtype=object), allow_pickle=True)
    del w, mo, kin
    gc.collect()
# the slide direction convention: the carriage sits at x_c; the cell (x, y) has offset a = x - x_c, b = y - seam (arm frame ~ rail frame; the 2.5 deg base yaw is inside the pan check above)
seam = J["table"]["y1"] / 2


def best_xc(x_mm, y_mm, station_x):
    """carriage x (mm) nearest the station from which the cell is reachable at <= 15 deg, or None."""
    b = y_mm - seam
    ib = int(round((b - B[0]) / STEP))
    if not (0 <= ib < len(B)):
        return None
    ok = np.nonzero(tilt[ib] <= 15.0)[0]
    if len(ok) == 0:
        return None
    xcs = x_mm - A[ok]
    xcs = xcs[(xcs >= TRAVEL[0]) & (xcs <= TRAVEL[1])]
    if len(xcs) == 0:
        return None
    return float(xcs[np.argmin(np.abs(xcs - station_x))])


TAKEN = {}


def analyse(bi):
    bds = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))
    bd = bds[bi]
    ps = R.rb.BW_SETS[bd["row"] - 1][bd["index"]]
    fp = max(piece_footprint(ps).values()) * 1000.0
    row = bd["row"]
    st_x = bd["centre_x"] - 170.0
    occ = G.rects_occupied(bi)
    # the other boards' pieces are on their boards (inside the board rectangles); only the board, clocks, beams and table edges are forbidden
    rad = fp / 2 + 3
    Tx0, Tx1, Ty0, Ty1 = G.TABLE
    EDGE = fp / 2 + 10.0                                  # a slot's piece stays 10 mm inside the table edge
    xs = np.arange(Tx0 + 10, Tx1 - 10, STEP); ys = np.arange(Ty0 + 10, Ty1 - 10, STEP)       # common grid for all boards (joint allocation)
    free = np.zeros((len(ys), len(xs)), bool); slide = np.full((len(ys), len(xs)), np.inf); xcm = np.full((len(ys), len(xs)), np.nan)
    for iy, y in enumerate(ys):
        if (row == 1 and y > seam) or (row == 2 and y < seam) or y < Ty0 + EDGE or y > Ty1 - EDGE:
            continue
        for ix, x in enumerate(xs):
            if x < Tx0 + EDGE or x > Tx1 - EDGE:
                continue
            if any(r[0] - rad < x < r[1] + rad and r[2] - rad < y < r[3] + rad for r in occ):
                continue
            free[iy, ix] = True
            xc = best_xc(x, y, st_x)
            if xc is not None:
                slide[iy, ix] = abs(xc - st_x); xcm[iy, ix] = xc
    res = dict(board=bi, row=row, index=bd["index"], square_mm=bd["square_mm"], set=ps, footprint_mm=round(fp, 1), station_x_mm=st_x, free_cells=int(free.sum()), free_reachable_cells=int(np.isfinite(slide).sum()))
    allslots = {}
    for ci, extra in enumerate(CLEAR):
        pitch = fp + extra
        okc = np.isfinite(slide) & (slide <= 800.0) & ~TAKEN.setdefault(ci, np.zeros_like(free))        # only slots within 800 mm of sliding (a longer slide is not worth a capture)
        patches, used, total = [], np.zeros_like(okc), 0
        for _ in range(3):
            best = None
            ys_, xs_ = np.nonzero(okc & ~used)
            if len(ys_) == 0:
                break
            for (nc, nr) in ((2, 8), (8, 2), (4, 4), (3, 6), (6, 3), (2, 6), (6, 2), (2, 4), (4, 2), (1, 8), (8, 1), (2, 2), (1, 4), (1, 2)):
                for x0 in np.arange(xs[xs_.min()] - 3 * pitch, xs[xs_.max()] + 1, STEP):
                    for y0 in np.arange(ys[ys_.min()] - 3 * pitch, ys[ys_.max()] + 1, STEP):
                        ix_ = int(round((x0 - xs[0]) / STEP)); iy_ = int(round((y0 - ys[0]) / STEP))
                        if not (0 <= ix_ < len(xs) and 0 <= iy_ < len(ys)) or not okc[iy_, ix_] or used[iy_, ix_]:
                            continue
                        cells = []
                        good = True
                        for i in range(nc):
                            for j in range(nr):
                                x = x0 + i * pitch; y = y0 + j * pitch
                                ix = int(round((x - xs[0]) / STEP)); iy = int(round((y - ys[0]) / STEP))
                                if not (0 <= ix < len(xs) and 0 <= iy < len(ys)) or not okc[iy, ix] or used[iy, ix]:
                                    good = False; break
                                cells.append((x, y, slide[iy, ix], xcm[iy, ix]))
                            if not good:
                                break
                        if not good:
                            continue
                        n = len(cells)
                        sc = (min(n, need - total), -max(c[2] for c in cells))
                        if best is None or sc > best[0]:
                            best = (sc, dict(cols=nc, rows=nr, x0=float(x0), y0=float(y0)), cells)
            if best is None:
                break
            sc, geo, cells = best
            for (x, y, sl, xc) in cells:
                used[int(round((y - ys[0]) / STEP)), int(round((x - xs[0]) / STEP))] = True
                # a pitch-wide exclusion around the grid is implied by the pitch spacing; neighbouring patches keep one pitch apart
            gx0, gy0 = geo["x0"], geo["y0"]
            ix0 = int(round((gx0 - xs[0]) / STEP)); iy0 = int(round((gy0 - ys[0]) / STEP)); m_ = int(pitch // STEP) + 1
            used[max(0, iy0 - m_):iy0 + int(geo["rows"] * pitch // STEP) + m_, max(0, ix0 - m_):ix0 + int(geo["cols"] * pitch // STEP) + m_] = True
            pcx = geo["x0"] + (geo["cols"] - 1) * pitch / 2; pcy = geo["y0"] + (geo["rows"] - 1) * pitch / 2
            far_is_low = (row == 1)                                  # row 1: the board's far edge is the small-y side
            far_edge = min(bd["y_near"], bd["y_far"]) if far_is_low else max(bd["y_near"], bd["y_far"])
            region = ("left gap" if pcx < bd["x_left"] else "right gap" if pcx > bd["x_right"] else "far strip (the opponent's side)" if ((pcy < far_edge + 5) if far_is_low else (pcy > far_edge - 5)) else "beside the board, rail side")
            patches.append(dict(geo, n=len(cells), region=region, max_slide_mm=round(max(c[2] for c in cells)), mean_slide_mm=round(float(np.mean([c[2] for c in cells])))))
            allslots.setdefault(ci, []).extend(cells)
            total += len(cells)
            if total >= need:
                break
        TAKEN[ci] = TAKEN[ci] | used                       # joint allocation: later boards cannot use what this board's slots (and a margin) occupy
        cells = allslots.get(ci, [])
        cells.sort(key=lambda c: (c[2], c[0]))
        # the opponent's room: pitch-grid cells in the board's far strip and the free gap sides, not within one pitch of a robot slot
        used_xy = np.array([[c[0], c[1]] for c in cells[:need]]) if cells else np.zeros((0, 2))
        far_lo, far_hi = (Ty0, min(bd["y_near"], bd["y_far"])) if row == 1 else (max(bd["y_near"], bd["y_far"]), Ty1)
        hum = 0
        for hx in np.arange(bd["x_left"] + pitch / 2, bd["x_right"] - pitch / 2 + 1, pitch):
            for hy in np.arange(far_lo + pitch / 2 + 10, far_hi - pitch / 2 - 10 + 1, pitch):
                if len(used_xy) == 0 or np.min(np.hypot(used_xy[:, 0] - hx, used_xy[:, 1] - hy)) >= pitch:
                    hum += 1
        res[f"pitch+{int(extra)}"] = dict(opponent_far_strip_slots_left=hum, far_strip_depth_mm=round(far_hi - far_lo), slide_s_out_and_back_max=round(2 * (lambda D: 2 * np.sqrt(D / 1.0) if D < 0.25 else D / 0.5 + 0.5 / 1.0)(max([c[2] for c in cells[:need]] or [0]) / 1000.0), 1), pitch_mm=round(pitch, 1), slots_total=total, slots_first16=min(total, need), patches=patches,
                                        max_slide_mm=round(max([c[2] for c in cells[:need]] or [0])), mean_slide_mm=round(float(np.mean([c[2] for c in cells[:need]] or [0]))),
                                        slots=[dict(x=round(c[0], 1), y=round(c[1], 1), carriage_x=round(c[3], 1), slide_mm=round(c[2])) for c in cells[:need]])
    # the opponent's room: free own-row cells (reach ignored) within 300 mm of the board that the grid does not use, as 55 mm slots
    return res


rows = []
for bi in [int(a) for a in sys.argv[2:]] or [0, 1, 2, 4, 6, 5, 3, 7]:       # joint allocation order: boards with the big piece sets (least room) first
    r = analyse(bi)
    rows.append(r)
    short = {k: (v if not isinstance(v, dict) else {kk: vv for kk, vv in v.items() if kk != "slots"}) for k, v in r.items()}
    print("GS", json.dumps(short), flush=True)
    json.dump(r, open(out / f"slots_board{bi}.json", "w"), indent=1)
