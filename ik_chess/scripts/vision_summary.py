"""Summarise vision_regress.sh outputs: python ik_chess/scripts/vision_summary.py OUTDIR  -> per-run plies ok, mean/max placement error, adjusts."""
import json, sys, glob, os, numpy as np
for f in sorted(glob.glob(os.path.join(sys.argv[1], "*_log.json"))):
    d = json.load(open(f)); P = d["plies"]
    e = np.array([p["err_mm"] for p in P])
    print(f"{os.path.basename(f)[:-9]:28s} plies {len(P):3d} ok {sum(p['ok'] for p in P):3d} first-try {sum(p['first_try_ok'] for p in P):3d} retries {sum(p['retries'] for p in P):3d} "
          f"err mean {e.mean():5.2f} med {np.median(e):5.2f} max {e.max():5.2f} mm  adjusted {sum(a.get('adjusted', False) for p in P for a in p['adjusts'])}")
