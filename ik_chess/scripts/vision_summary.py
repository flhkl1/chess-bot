"""Summarise vision_regress.sh outputs: python ik_chess/scripts/vision_summary.py OUTDIR  -> per-run plies ok, mean/max placement error, adjusts."""
import json, sys, glob, os, numpy as np
for f in sorted(glob.glob(os.path.join(sys.argv[1], "*_log.json"))):
    d = json.load(open(f)); P = d["plies"]
    e = np.array([p["err_mm"] for p in P])
    print(f"{os.path.basename(f)[:-9]:28s} plies {len(P):3d} ok {sum(p['ok'] for p in P):3d} first-try {sum(p['first_try_ok'] for p in P):3d} retries {sum(p['retries'] for p in P):3d} "
          f"err mean {e.mean():5.2f} med {np.median(e):5.2f} max {e.max():5.2f} mm  adjusted {sum(a.get('adjusted', False) for p in P for a in p['adjusts'])}")

# locator-level numbers (truth-scored): the believed position's error vs the locator's, per locate() call
for f in sorted(glob.glob(os.path.join(sys.argv[1], "*.locate.jsonl"))):
    R = [json.loads(l) for l in open(f)]
    if not R: continue
    g = np.array([r["guess_err_mm"] for r in R]); e = np.array([r["est_err_mm"] for r in R])
    print(f"{os.path.basename(f)[:-13]:28s} locates {len(R):3d} guess err mean {g.mean():5.2f} | locator err mean {e.mean():5.2f} med {np.median(e):5.2f} p90 {np.percentile(e,90):5.2f} max {e.max():5.2f} | "
          f"improved {np.mean(e < g)*100:3.0f}% worse by >2 mm {np.mean(e > g + 2)*100:3.0f}%")
