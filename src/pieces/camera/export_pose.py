"""DIAGONAL-camera study only (the lens heights, e.g. 392 mm = Kripner's overhead lens, are NOT the overhead camera spec: use overhead_pose.py for that).
Write results/pieces/camera/diag_pose_reliability.json from comp_<size>.json + npz. python export_pose.py SCRATCH_DIR [prefix=compB]"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import figs3
from complement_analyze import load, rel

sp, pre = sys.argv[1], (sys.argv[2] if len(sys.argv) > 2 else "compB")
R = Path("results/pieces/camera")
exp = {}
for size in ("30.9", "45", "57"):
    o = json.load(open(R / f"comp_{size}.json")); d = load([Path(sp) / f"{pre}_{size}.npz"] + ([Path(sp) / f"compS_{size}.npz"] if (Path(sp) / f"compS_{size}.npz").exists() else []))
    name, v = figs3.best(o)[0]
    ro, rd = rel(d, "overhead_0_0"), rel(d, name)
    rf = np.maximum(ro, rd)
    unc = [f"{'abcdefgh'[f]}{r + 1}" for r in range(8) for f in range(8) if rf[r, f] < 0.3]
    weak = [f"{'abcdefgh'[f]}{r + 1}" for r in range(8) for f in range(8) if 0.3 <= rf[r, f] < 0.6]
    exp[size] = dict(board=dict(square_mm=float(size), near_edge_mm=70, centre_y_mm=o["meta"]["board_cy"], king_mm=o["meta"]["king"]),
                     diag_pose=dict(name=name, lens_mm=v["lens"], tilt_deg=v["tilt"], elev_deg=v["elev"], az_deg=v["az"], corners_px_rectified_a1_h1_h8_a8=v["corners"], lens_clear_mm=v["lens_clear"]),
                     overhead_pose=dict(lens_mm=[116, 31, 392], note="fixed, Kripner pose"),
                     reliability_overhead=np.round(ro, 3).tolist(), reliability_diagonal=np.round(rd, 3).tolist(), index="[rank-1][file a=0..h=7]",
                     J_overhead=float(ro.mean()), J_fused=float(rf.mean()), uncovered_squares=unc, weak_squares=weak)
    print(size, name, np.round(v["lens"]), "tilt %.1f" % v["tilt"], "J %.3f/%.3f" % (ro.mean(), rf.mean()), "uncovered (<0.3):", unc, "weak (0.3-0.6):", len(weak))
json.dump(exp, open(R / "diag_pose_reliability.json", "w"))
