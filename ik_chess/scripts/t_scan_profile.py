"""#112: (1) trace the numpy RuntimeWarnings of a board check, (2) check every estimate is finite, (3) cProfile one scan.  python t_scan_profile.py"""
import sys, warnings, traceback, cProfile, pstats, io
from pathlib import Path
import chess, numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
from ik_chess.boardscan import BoardScan
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=3, arm="long", offset_frac=0.05, knight_tidy=True)
w.reset_arms()
sc = BoardScan(w, seed=3)
b = chess.Board()
for k in range(4):                         # several noise draws; each under warnings-as-errors to get the origin of the numpy warning
    with warnings.catch_warnings():
        warnings.simplefilter("error", RuntimeWarning)
        try:
            est = sc.scan(b)
            print(f"scan {k}: no warning")
        except Exception:
            print(f"scan {k}: WARNING-AS-ERROR traceback:", flush=True); traceback.print_exc(); est = None
est = sc.scan(b)
bad = {sq: e for sq, e in est.items() if not sq.startswith("_") and not all(np.isfinite(float(e[k])) for k in ("dx_mm", "dy_mm", "sigma_mm", "conf", "magnitude_mm"))}
print("squares:", sum(1 for s in est if not s.startswith("_")), "non-finite:", {k: {kk: v for kk, v in e.items() if kk in ("dx_mm", "dy_mm", "sigma_mm", "conf")} for k, e in bad.items()})
pr = cProfile.Profile(); pr.enable(); sc.scan(b); pr.disable()
s = io.StringIO(); pstats.Stats(pr, stream=s).sort_stats("cumulative").print_stats(28); print(s.getvalue()[:6000])
