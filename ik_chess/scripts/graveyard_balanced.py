"""Balanced graveyard allocation for the B-wood boards with a sliding carriage (PR #315, #324; user 2026-11-25). Same cells, reach map and rules as graveyard_slide.py (final layout), but instead of a greedy board-by-board fill it
WATER-FILLS: repeatedly gives the board with the FEWEST slots its best next patch (at most 8 slots, shortest slide), until nobody can add one or every board has NEED slots, with random restarts (tie-breaks, board order);
keeps the allocation with the largest minimum, then the largest total, then the shortest mean slide. A heuristic for max-min (an ILP over patches was judged too large); the upper bound printed is free reachable area / pitch^2.
python graveyard_balanced.py MAPDIR OUT.json [RESTARTS] (MAPDIR holds reach_map_tilt.npy from graveyard_slide.py)"""
import sys, json, time, os, importlib.util as u
from pathlib import Path
import numpy as np
ROOT = str(Path(__file__).resolve().parents[2]); sys.path.insert(0, ROOT + "/ik_chess")
sp = u.spec_from_file_location("gd", ROOT + "/ik_chess/scripts/graveyard_design.py"); G = u.module_from_spec(sp); sp.loader.exec_module(G)
R = G.R; J = R.J
R.apply_final(J)
from ik_chess.geometry import piece_footprint
mapdir, outp = Path(sys.argv[1]), sys.argv[2]
RESTARTS = int(sys.argv[3]) if len(sys.argv) > 3 else 12
NEED = int(os.environ.get("GS_NEED", "17"))
STEP = 10.0; TRAVEL = tuple(J["carriage_travel_x"]); seam = J["table"]["y1"] / 2
tilt = np.load(mapdir / "reach_map_tilt.npy")
A = np.arange(-120, 501, STEP); B = np.arange(-500, 501, STEP)
Tx0, Tx1, Ty0, Ty1 = G.TABLE
xs = np.arange(Tx0 + 10, Tx1 - 10, STEP); ys = np.arange(Ty0 + 10, Ty1 - 10, STEP)
bds = sorted(J["boards"], key=lambda b: (b["row"], b["index"]))
SHAPES = ((2, 4), (4, 2), (2, 3), (3, 2), (3, 3), (2, 2), (1, 4), (4, 1), (1, 3), (3, 1), (1, 2), (2, 1), (1, 1), (3, 2), (2, 6), (6, 2), (3, 6), (6, 3), (1, 8), (8, 1))
rng_master = np.random.default_rng(1)


def cells_for(bi, extra):
    bd = bds[bi]; row = bd["row"]; st_x = bd["centre_x"] - 170.0
    ps = R.rb.BW_SETS[row - 1][bd["index"]]; fp = max(piece_footprint(ps).values()) * 1000.0
    occ = G.rects_occupied(bi); rad = fp / 2 + 3; EDGE = fp / 2 + 10
    slide = np.full((len(ys), len(xs)), np.inf); xcm = np.full_like(slide, np.nan)
    for iy, y in enumerate(ys):
        if (row == 1 and y > seam) or (row == 2 and y < seam) or y < Ty0 + EDGE or y > Ty1 - EDGE:
            continue
        b = y - seam; ib = int(round((b - B[0]) / STEP))
        okA = np.nonzero(tilt[ib] <= 15.0)[0] if 0 <= ib < len(B) else []
        if len(okA) == 0:
            continue
        for ix, x in enumerate(xs):
            if x < Tx0 + EDGE or x > Tx1 - EDGE:
                continue
            if any(r[0] - rad < x < r[1] + rad and r[2] - rad < y < r[3] + rad for r in occ):
                continue
            xcs = x - A[okA]; xcs = xcs[(xcs >= TRAVEL[0]) & (xcs <= TRAVEL[1])]
            if len(xcs):
                xc = float(xcs[np.argmin(np.abs(xcs - st_x))])
                if abs(xc - st_x) <= 800.0:
                    slide[iy, ix] = abs(xc - st_x); xcm[iy, ix] = xc
    return dict(bi=bi, fp=fp, pitch=fp + extra, slide=slide, xcm=xcm, set=ps, st_x=st_x, bd=bd)


def best_patch(C, taken, remaining, rng):
    pitch = C["pitch"]; okc = np.isfinite(C["slide"]) & ~taken
    yy, xx = np.nonzero(okc)
    if len(yy) == 0:
        return None
    best = None
    shapes = list(SHAPES); rng.shuffle(shapes)
    for (nc, nr) in shapes:
        if nc * nr > max(remaining, 1) + 4:
            continue
        for x0 in np.arange(xs[xx.min()], xs[xx.max()] + 1, STEP):
            ix0 = int(round((x0 - xs[0]) / STEP))
            for y0 in np.arange(ys[yy.min()], ys[yy.max()] + 1, STEP):
                iy0 = int(round((y0 - ys[0]) / STEP))
                if not okc[iy0, ix0]:
                    continue
                cells, good = [], True
                for i in range(nc):
                    for j in range(nr):
                        x = x0 + i * pitch; y = y0 + j * pitch
                        ix = int(round((x - xs[0]) / STEP)); iy = int(round((y - ys[0]) / STEP))
                        if not (0 <= ix < len(xs) and 0 <= iy < len(ys)) or not okc[iy, ix]:
                            good = False; break
                        cells.append((x, y, C["slide"][iy, ix], C["xcm"][iy, ix]))
                    if not good:
                        break
                if not good:
                    continue
                n = len(cells)
                sc = (min(n, remaining), -max(c[2] for c in cells), rng.random() * 1e-3)
                if best is None or sc > best[0]:
                    best = (sc, dict(cols=nc, rows=nr, x0=float(x0), y0=float(y0)), cells)
    return best


def mark(taken, C, geo):
    pitch = C["pitch"]; m_ = int(pitch // STEP) + 1
    ix0 = int(round((geo["x0"] - xs[0]) / STEP)); iy0 = int(round((geo["y0"] - ys[0]) / STEP))
    taken[max(0, iy0 - m_):iy0 + int(geo["rows"] * pitch // STEP) + m_, max(0, ix0 - m_):ix0 + int(geo["cols"] * pitch // STEP) + m_] = True


def waterfill(Cs, rng):
    taken = np.zeros((len(ys), len(xs)), bool)
    got = {C["bi"]: [] for C in Cs}; pats = {C["bi"]: [] for C in Cs}; stuck = set()
    while True:
        cand = [C for C in Cs if C["bi"] not in stuck and len(got[C["bi"]]) < NEED]
        if not cand:
            break
        m = min(len(got[C["bi"]]) for C in cand)
        low = [C for C in cand if len(got[C["bi"]]) == m]
        C = low[rng.integers(len(low))]
        bp = best_patch(C, taken, NEED - len(got[C["bi"]]), rng)
        if bp is None:
            stuck.add(C["bi"]); continue
        sc, geo, cells = bp
        got[C["bi"]] += cells; pats[C["bi"]].append(dict(geo, n=len(cells))); mark(taken, C, geo)
    return got, pats


out = {}
for ci, extra in enumerate((12.0, 4.0)):
    t0 = time.time()
    Cs = [cells_for(bi, extra) for bi in range(8)]
    ub = {C["bi"]: int(np.isfinite(C["slide"]).sum() * STEP * STEP / C["pitch"] ** 2) for C in Cs}
    best = None
    for rs in range(RESTARTS):
        rng = np.random.default_rng(rs + 100 * ci)
        order = list(range(8)); rng.shuffle(order)
        got, pats = waterfill([Cs[i] for i in order], rng)
        counts = [min(len(got[b]), NEED) for b in range(8)]
        key = (min(counts), sum(counts), -float(np.mean([np.mean([c[2] for c in sorted(got[b], key=lambda c: c[2])[:NEED]] or [0]) for b in range(8)])))
        if best is None or key > best[0]:
            best = (key, got, pats, counts)
        print("GB restart", ci, rs, "min", key[0], "sum", key[1], flush=True)
    key, got, pats, counts = best
    res = {}
    for b in range(8):
        cells = sorted(got[b], key=lambda c: (c[2], c[0]))[:NEED]
        sl = [c[2] for c in cells]
        t = lambda D: 2 * (2 * np.sqrt(D / 1000.0) if D / 1000.0 < 0.25 else D / 1000.0 / 0.5 + 0.5)
        res[b] = dict(board=b, pitch_mm=round(Cs[b]["pitch"], 1), slots=len(cells), max_slide_mm=round(max(sl or [0])), mean_slide_mm=round(float(np.mean(sl or [0]))), out_and_back_s_max=round(float(t(max(sl or [0]))), 1),
                      upper_bound_slots_by_area=ub[b], patches=pats[b], slot_list=[dict(x=round(c[0], 1), y=round(c[1], 1), carriage_x=round(c[3], 1), slide_mm=round(c[2])) for c in cells])
        print("GB", json.dumps({k: v for k, v in res[b].items() if k != "slot_list"}), flush=True)
    out[f"pitch+{int(extra)}"] = dict(min_slots=key[0], total_slots=key[1], boards=res, seconds=round(time.time() - t0))
    print("GB summary", f"pitch+{int(extra)}", "min", key[0], "total", key[1], "counts", counts, flush=True)
json.dump(out, open(outp, "w"), indent=1)
