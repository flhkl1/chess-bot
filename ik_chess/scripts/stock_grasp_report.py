"""Print the Twin's per-type grasp heights (what the runner and stock_placement.py use) for the given base height.  python stock_grasp_report.py [raise_mm]"""
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from stock_reach_band import make_twin
tw, cfg = make_twin(float(sys.argv[1] if len(sys.argv) > 1 else 43.1) * 1e-3)
print("setup", {k: v for k, v in cfg.setup.items() if k != "piece_profiles"})
print("grasp_report", json.dumps(getattr(tw, "grasp_report", None), default=float)[:1500])
for n in ("b_K_0", "b_Q_0", "b_R_0", "b_B_0", "b_N_0", "b_P_0"):
    print(n, [round(x * 1000, 2) if isinstance(x, float) else x for x in tw.mo.spec(n)])
