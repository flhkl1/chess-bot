"""Landing error of the pawn tour (ik_chess/real/match/tour.py): per square, over all 64 squares, BEFORE the saved aim vs --check (with it).
usage: python tour_landing.py BEFORE [CHECK] [--csv OUT.csv]
BEFORE / CHECK: calib/landing_long.json (Landing.save's file), a run directory (events.jsonl, `tour_place` events), an events.jsonl, or the tour.json / tour_check.json the tour wrote (list of {square, landed_on, err_mm:[x,y], plan_s, motion_s}).
err_mm = landed - square centre, in the board frame, x then y. Prints an 8x8 grid (rank 8 on top) of |err| for each run, the x / y bias, median / p90 / max, the squares the pawn landed ON another square, and the per-square change."""
import csv
import json
import sys
from pathlib import Path

import numpy as np


def load(path):
    p = Path(path)
    if p.is_dir():
        p = p / "events.jsonl"
    txt = p.read_text()
    if p.suffix == ".json":
        recs = json.loads(txt)
        if isinstance(recs, dict):                          # calib/landing_<arm>.json as Landing.save writes it: {"measured", "how", "median_mm", "err_mm": {square: [x, y] mm}}
            recs = [dict(square=sq, landed_on=sq, err_mm=v) for sq, v in recs["err_mm"].items()]
    else:
        recs = [e for e in (json.loads(l) for l in txt.splitlines() if l.strip()) if e.get("event") == "tour_place"]
    out = {}
    for r in recs:                                         # a square visited twice: the later landing counts
        out[r["square"]] = r
    return out


def stats(recs):
    e = np.array([np.hypot(*r["err_mm"]) for r in recs.values()]) if recs else np.zeros(0)
    xy = np.array([r["err_mm"] for r in recs.values()]) if recs else np.zeros((0, 2))
    if not len(e):
        return "no places"
    return (f"{len(e)} squares: median {np.median(e):.1f} mm, 90% {np.percentile(e, 90):.1f}, max {e.max():.1f}; "
            f"bias x {xy[:, 0].mean():+.1f} y {xy[:, 1].mean():+.1f} mm (scatter x {xy[:, 0].std():.1f} y {xy[:, 1].std():.1f}); "
            f"{sum(r.get('landed_on', r['square']) != r['square'] for r in recs.values())} landed on the wrong square")


def grid(recs, title):
    print(f"\n{title}: |landing error| mm (blank = not visited, * = landed on another square)")
    print("    " + "".join(f"{c:>6}" for c in "abcdefgh"))
    for rank in range(8, 0, -1):
        row = []
        for f in "abcdefgh":
            r = recs.get(f"{f}{rank}")
            row.append("      " if r is None else f"{np.hypot(*r['err_mm']):5.1f}" + ("*" if r.get("landed_on", f"{f}{rank}") != f"{f}{rank}" else " "))
        print(f"  {rank} " + "".join(row))


def main(argv):
    csv_out = None
    if "--csv" in argv:
        i = argv.index("--csv")
        csv_out = argv[i + 1]
        argv = argv[:i] + argv[i + 2:]
    runs = [(a, load(a)) for a in argv]
    for name, recs in runs:
        grid(recs, name)
        print("  " + stats(recs))
    if len(runs) == 2:
        (_, b), (_, c) = runs
        both = sorted(set(b) & set(c))
        print("\nper-square change (CHECK - BEFORE), |err| mm; negative = better:")
        d = [(sq, np.hypot(*c[sq]["err_mm"]) - np.hypot(*b[sq]["err_mm"])) for sq in both]
        print("  " + "  ".join(f"{sq} {v:+.1f}" for sq, v in d))
        if d:
            v = np.array([x for _, x in d])
            print(f"  {len(v)} common squares: median change {np.median(v):+.1f} mm, {int((v < 0).sum())} better, {int((v > 0).sum())} worse")
        if csv_out:
            with open(csv_out, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["square", "before_x", "before_y", "before_abs", "check_x", "check_y", "check_abs"])
                for sq in sorted(set(b) | set(c)):
                    bb, cc = b.get(sq), c.get(sq)
                    w.writerow([sq] + (list(bb["err_mm"]) + [round(float(np.hypot(*bb["err_mm"])), 2)] if bb else ["", "", ""]) + (list(cc["err_mm"]) + [round(float(np.hypot(*cc["err_mm"])), 2)] if cc else ["", "", ""]))


if __name__ == "__main__":
    main(sys.argv[1:])
