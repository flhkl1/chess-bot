"""Per-source summary of an eval13 dump (GT corners and BoardNet corners): per-square acc, exact boards, side flips/type errors, board gate row.
  python summarize13.py out/name13  [T bias json from calibrate.py (T_plus_class_bias)]"""
import json, sys
import numpy as np
sys.path.insert(0, __import__("os").path.dirname(__file__))
import calibrate as C
base = sys.argv[1]
Z = np.load(base + ".npz"); meta = json.load(open(base + ".meta.json"))
T, b = 1.0, np.zeros(13)
if len(sys.argv) > 2:
    c = json.load(open(sys.argv[2]))["T_plus_class_bias"]; T, b = c["T"], np.array(c["bias"])
Y = np.array([m["y"] for m in meta]); src = np.array([m["src"] for m in meta])
out = {}
for key, name in (("logits", "GT corners"), ("det_logits", "BoardNet corners")):
    L = Z[key]; ok = ~np.isnan(L).any((1, 2))
    for s in sorted(set(src)):
        sel = (src == s) & ok
        if not sel.any():
            continue
        P = C.apply(L[sel], T, b); y = Y[sel]; pr = P.argmax(-1)
        r = C.report(P, y)
        tY, tP = np.where(y <= 6, y, y - 6), np.where(pr <= 6, pr, pr - 6)
        both = (pr != y) & (y > 0) & (pr > 0)
        out[f"{name} | {s}"] = {"n": int(sel.sum()), "sq_acc": r["sq_acc"], "exact": r["exact_boards"], "ece": r["ece"], "side_flips": int((both & (tY == tP)).sum()), "type_errs": int((both & (tY != tP)).sum()),
                                "occ_read_empty": int(((pr == 0) & (y > 0)).sum()), "empty_read_occ": int(((pr > 0) & (y == 0)).sum()), "gate.99": r["gate"]["0.99"]["declared"]}
        print(f"{name:17s} {s:18s} n={sel.sum():4d} sq={r['sq_acc']:.4f} exact={r['exact_boards']:.3f} flips={out[f'{name} | {s}']['side_flips']} type={out[f'{name} | {s}']['type_errs']} occ>empty={out[f'{name} | {s}']['occ_read_empty']} empty>occ={out[f'{name} | {s}']['empty_read_occ']}")
json.dump(out, open(base + ".summary.json", "w"), indent=1)
