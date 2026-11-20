"""Post-hoc board checks on a recorded game (issues #112, #128): set the world to the trace's qpos at each check ply, render the two fixed cameras, scan,
and compare with the true poses. A flag-only check never touches a piece, so this gives the false-trigger / recall / precision numbers of a whole game in minutes.
   python t_scan_posthoc.py TRACE.npz LOG.json [--every 4] [--out result.json]
The scan sees only what the cameras see (no true poses in the decision); the true poses are for scoring."""
import json, sys
from pathlib import Path
import chess
import mujoco
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import default_square, layout_for
from ik_chess.player import move_kind
from ik_chess.world import SimWorld
from ik_chess.boardscan import BoardScan, ScanPolicy
tr, lg = sys.argv[1], sys.argv[2]
every = int(sys.argv[sys.argv.index("--every") + 1]) if "--every" in sys.argv else 4
out = sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else None
z = np.load(tr, allow_pickle=True)
q = z["q"]
ev = json.loads(str(z["events"]))
d = json.load(open(lg))
a = d["args"]
L = layout_for(a.get("square") or default_square(a["arm"]), a["arm"], two_robots=True, border=a["border"], piece_set=a["piece_set"])
w = SimWorld(L, seed=a["seed"], arm=a["arm"], offset_frac=a["offset"], knight_tidy=not a.get("random_knights", False))
assert w.m.nq == q.shape[1], (w.m.nq, q.shape)
sc = BoardScan(w, seed=a["seed"])
pol = ScanPolicy(every_n_plies=every, max_n=99, square_mm=L.square * 1000)        # no cap: recall/precision of the detector itself
THR = pol.thresh_mm
ends = [e["frame"] for e in ev if e["type"] == "ply_end" and str(e["text"]).endswith(" ok")]
assert len(ends) >= 1, "no successful ply_end events in the trace"
plies = d["plies"]
board = chess.Board()
rows, kinds = [], []
for i, p in enumerate(plies):
    mv = board.parse_san(p["san"])
    kinds.append(move_kind(board, mv))
    board.push(mv)
    n = i + 1
    why = pol.due(n, kinds[-1])
    if why is None or i >= len(ends):
        continue
    w.d.qpos[:] = q[ends[i]]
    mujoco.mj_forward(w.m, w.d)
    est = sc.scan(board)
    occ = w.truth_squares()
    sel = {sq for sq, _ in pol.select(est)}
    per = []
    for sq, nm in occ.items():
        e = est.get(sq)
        if e is None:
            continue
        c = L.square_xy(sq)
        tv = (w.pos(nm)[:2] - c) * 1000
        tmag = float(np.hypot(*tv))
        per.append(dict(sq=sq, piece=nm, letter=w.typ[nm], true_mm=tmag, scan_mm=e["magnitude_mm"], sigma=e["sigma_mm"], conf=e["conf"],
                        err_mm=float(np.hypot(e["dx_mm"] - tv[0], e["dy_mm"] - tv[1])), selected=sq in sel, found=e.get("found", True)))
    nk = [r for r in per if r["letter"] != "N"]               # knights are never re-centred on the scan alone
    tp = sum(1 for r in nk if r["selected"] and r["true_mm"] > THR); fp = sum(1 for r in nk if r["selected"] and r["true_mm"] <= THR)
    fn = sum(1 for r in nk if not r["selected"] and r["true_mm"] > THR)
    fp2 = sum(1 for r in nk if r["selected"] and r["true_mm"] < 0.7 * THR)         # an unambiguous false trigger: selected although truly within 2 mm
    rows.append(dict(ply=n, why=why, compute_s=round(sc.last_compute_s, 2), tp=tp, fp=fp, fp_lt2mm=fp2, fn=fn, n_over3=sum(1 for r in nk if r["true_mm"] > THR),
                     scan_err_mm=[round(r["err_mm"], 2) for r in nk], per=per))
    print(f"ply {n:>2} {why:<13} compute {sc.last_compute_s:5.1f}s  true>3mm {rows[-1]['n_over3']:>2}  tp {tp:>2} fp {fp} (true<2mm: {fp2}) fn {fn:>2}", flush=True)
TP, FP, FP2 = sum(r["tp"] for r in rows), sum(r["fp"] for r in rows), sum(r["fp_lt2mm"] for r in rows)
FN = sum(r["fn"] for r in rows)
assert rows, "no check ran"
errs = np.array([x for r in rows for x in r["scan_err_mm"]])
prec = TP / (TP + FP) if TP + FP else float("nan"); rec = TP / (TP + FN) if TP + FN else float("nan")
print(f"\nchecks {len(rows)} | false triggers (selected, true <= 3 mm) {FP}, of which truly within 2 mm {FP2} | precision {prec:.2f} recall {rec:.2f} (3 mm threshold, non-knights, no cap)")
print(f"scan error vs truth (non-knights): median {np.median(errs):.2f} mm, p95 {np.percentile(errs, 95):.2f} mm | compute per check median {np.median([r['compute_s'] for r in rows]):.1f} s")
if out:
    json.dump(dict(trace=tr, every=every, rows=rows, tp=TP, fp=FP, fn=FN, fp_lt2mm=FP2, precision=prec, recall=rec), open(out, "w"), default=float)
