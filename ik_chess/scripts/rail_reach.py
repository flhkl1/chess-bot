"""Simul-rail reach study (docs/SIMUL_RAIL.md, section 2). Stage A (this file, `bands`): the radial reach band per piece type for one (arm, piece set, base height), by the
repo's own point IK (matrix_check.radial_bands: tilt <= 15 deg, wrist >= 3 deg inside the stop, grasp height and 35 mm above it). Stage B (`analyse`, pure arithmetic, no MuJoCo): from the bands,
for FIDE-size squares, the best gap between the rail/pan axis and the board's near edge for (i) a fixed base, (ii) one rail stop per board, (iii) k stops per board.

    python rail_reach.py bands ARM SET RISER_MM OUT.json
    python rail_reach.py analyse BANDS_DIR OUT.json

Pieces are at their real absolute size (never scaled to the board). Board top 20 mm, border 25 mm, hinge 0 (assumptions: a FIDE-class board; the board thickness only shifts the grasp plane).
The rail runs parallel to the board's near edge; "stop" = the pan axis is at a chosen lateral position, so the square's radial distance is sqrt(dx^2 + depth^2) with dx fixed by the stop.
Run from the repo root with PYTHONPATH= MUJOCO_GL=osmesa."""
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
TYPES = "KQRBNP"
ARMS = {"stock": "stock", "extended": "ext:50,50", "long": "ext:140,150"}


def bands_cmd(arm, pset, riser_mm, out):
    import matrix_check as MC
    from ik_chess import arm as A
    MC.ARMS.update(ARMS)
    t0 = time.time()
    ps = MC.resolve_set(pset)
    L = MC.make_layout(arm, "b57", ps, 0.10, riser_mm * 1e-3)
    A.LO[3] += np.deg2rad(MC.WRIST_MARGIN_DEG)
    A.HI[3] -= np.deg2rad(MC.WRIST_MARGIN_DEG)
    L0, w0, mo0, gh = MC.build(arm, "b57", ps, 0.10, riser_mm * 1e-3)
    b = MC.radial_bands(L0, w0, mo0, 0.005)
    rec = dict(arm=arm, arm_spec=ARMS[arm], set=pset, riser_mm=riser_mm, king_mm=L.piece_height("king") * 1000,
               bands_mm={t: (None if v is None else [round(v[0] * 1000), round(v[1] * 1000)]) for t, v in b.items()},
               grasp_heights_mm={t: round(v["height_m"] * 1000, 1) for t, v in gh.items()}, seconds=round(time.time() - t0))
    Path(out).write_text(json.dumps(rec))
    print(json.dumps(rec))


def margin(bands, pts):
    """Smallest distance (m) of any point's radius from the edge of any piece type's band (negative: outside)."""
    worst = 1e9
    for t in TYPES:
        bd = bands[t]
        if bd is None:
            return -1e9
        for r in pts:
            worst = min(worst, r - bd[0] / 1000, bd[1] / 1000 - r)
    return worst


def square_points(s, g, files):
    """(dx, depth) of the square centres for ranks 0..7 and the given file indices, pan axis at x = 0 (the stop) ; depth from the pan axis."""
    return [((f - 3.5) * s, g + (r + 0.5) * s) for f in files for r in range(8)]


def best_gap(bands, s, stops, border=0.025, housing=0.05):
    """stops: list of lists of files served from one stop (the pan axis sits at the group's mean file). Returns (margin_mm, gap_mm) maximised over the gap g >= border + housing."""
    best = (-1e9, None)
    for g in np.arange(border + housing, 0.30, 0.0025):
        m = 1e9
        for grp in stops:
            xc = np.mean(grp)
            r = [np.hypot((f - xc) * s, g + (k + 0.5) * s) for f in grp for k in range(8)]
            m = min(m, margin(bands, r))
        if m > best[0]:
            best = (m, float(g))
    return round(best[0] * 1000, 1), (None if best[1] is None else round(best[1] * 1000, 1))


def analyse(d, out):
    rows = []
    for f in sorted(Path(d).glob("*.json")):
        r = json.loads(f.read_text())
        bands = r["bands_mm"]
        for sq_mm in (50, 55, 57, 60):
            s = sq_mm / 1000
            one = [list(range(8))]                       # fixed base == one stop at the board centre
            two = [[0, 1, 2, 3], [4, 5, 6, 7]]
            four = [[0, 1], [2, 3], [4, 5], [6, 7]]
            eight = [[i] for i in range(8)]
            row = dict(arm=r["arm"], set=r["set"], king_mm=round(r["king_mm"]), riser_mm=r["riser_mm"], square_mm=sq_mm, bands_mm=bands)
            for name, st in (("1stop", one), ("2stops", two), ("4stops", four), ("8stops", eight)):
                m, g = best_gap(bands, s, st)
                row[name] = dict(margin_mm=m, gap_mm=g)
            for name, mk in (("max_square_1stop_mm", lambda: [list(range(8))]), ("max_square_8stops_mm", lambda: [[i] for i in range(8)])):
                best = None
                for mm in range(25, 71):
                    if best_gap(bands, mm / 1000, mk())[0] > 0:
                        best = mm                       # the largest square (mm) with every square inside every type's band (margin > 0)
                row[name] = best
            rows.append(row)
    Path(out).write_text(json.dumps(rows, indent=1))
    print(len(rows), "rows ->", out)


if __name__ == "__main__":
    if sys.argv[1] == "bands":
        bands_cmd(sys.argv[2], sys.argv[3], float(sys.argv[4]), sys.argv[5])
    else:
        analyse(sys.argv[2], sys.argv[3])
