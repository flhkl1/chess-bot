"""Placement error per piece type from a game log: python piece_errors.py PREFIX_log.json [more logs]  (median / p95 / max mm, n; first-try rate)."""
import json, re, sys
from collections import defaultdict
import numpy as np
rows = defaultdict(list)
ft = defaultdict(list)
for f in sys.argv[1:]:
    for p in json.load(open(f))["plies"]:
        san = p["san"]
        t = "K(castle)" if san.startswith("O-O") else ({"K": "K", "Q": "Q", "R": "R", "B": "B", "N": "N"}.get(san[0], "P"))
        if p.get("err_mm") is not None and np.isfinite(p["err_mm"]):
            rows[t].append(p["err_mm"])
        ft[t].append(bool(p.get("first_try_ok")))
print("| piece | n | first-try | median mm | p95 mm | max mm |")
print("|---|---|---|---|---|---|")
for t in ("P", "N", "B", "R", "Q", "K", "K(castle)"):
    v = rows.get(t, [])
    if v:
        print(f"| {t} | {len(v)} | {np.mean(ft[t])*100:.0f}% | {np.median(v):.1f} | {np.percentile(v,95):.1f} | {max(v):.1f} |")
