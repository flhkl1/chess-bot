"""Summary of a sim_pick.py run: per condition, the grasp error at the moment of closing (u: closing axis, v: along the pads; truth),
the grasp success (physics runs: the piece really lifted; older runs: the push-grasp rule), the place error, and what the loop cost
(frames, perception failures, time). Physics runs add a second table: held at the first try or after a retry, what the controller
believed (a wrong "held" is the dangerous error: it would carry nothing or drop the piece on the way), and the neighbours disturbed.

  python summarize.py OUT [OUT2 ...]      -> prints a table, writes OUT/summary.json
"""
import json
import os
import sys

import numpy as np


def pct(x, q):
    return float(np.percentile(x, q)) if len(x) else float("nan")


def main():
    rows = []
    for d in sys.argv[1:]:
        rows += [json.loads(l) for l in open(os.path.join(d, "episodes.jsonl")) if l.strip()]
    conds = []
    for r in rows:
        if r["cond"] not in conds:
            conds.append(r["cond"])
    eps = sorted({r["episode"] for r in rows})
    full = [e for e in eps if all(any(r["episode"] == e and r["cond"] == c for r in rows) for c in conds)]
    out = {"episodes": len(full)}
    print(f"{len(full)} episodes with every condition ({', '.join(conds)})")
    print(f"{'':6s} | {'grasp |xy| mm':>22s} | {'|u| p90':>7s} {'|v| p90':>7s} | {'ok':>5s} {'xy<2mm':>6s} | {'place mm':>22s} {'<3mm':>5s} | "
          f"{'frames':>6s} {'fails':>5s} {'s':>4s}")
    print(f"{'':6s} | {'median   p90   max':>22s} | {'':>15s} | {'':>12s} | {'median   p90   max':>22s} {'':>5s} |")
    for c in conds:
        R = [r for r in rows if r["cond"] == c and r["episode"] in full]
        g = np.array([[r["grasp"]["u_mm"], r["grasp"]["v_mm"], r["grasp"]["xy_mm"], r["grasp"]["dz_mm"]] for r in R])
        ok = np.array([r["grasp"]["ok"] for r in R])
        pl = np.array([r["place"]["dist_mm"] for r in R if r["place"]], float)
        pl = pl[np.isfinite(pl)]
        why = {}
        for r in R:
            for w in r["grasp"]["why"]:
                why[w] = why.get(w, 0) + 1
        fr = np.array([r["frames"] for r in R])
        fa = np.array([r["fails"] for r in R])
        sec = np.array([r["sec"] for r in R])
        out[c] = {"grasp_xy_mm": {"median": pct(g[:, 2], 50), "p90": pct(g[:, 2], 90), "max": float(g[:, 2].max())},
                  "u_abs_p90": pct(np.abs(g[:, 0]), 90), "v_abs_p90": pct(np.abs(g[:, 1]), 90), "dz_abs_median": pct(np.abs(g[:, 3]), 50),
                  "grasp_ok": int(ok.sum()), "n": len(R), "why": why, "xy_under_2mm": int((g[:, 2] < 2).sum()),
                  "place_mm": {"median": pct(pl, 50), "p90": pct(pl, 90), "max": float(pl.max()) if len(pl) else float("nan")},
                  "place_under_3mm": int((pl < 3).sum()), "frames_mean": float(fr.mean()), "fails": int(fa.sum()), "sec_mean": float(sec.mean())}
        o = out[c]
        print(f"{c:6s} | {o['grasp_xy_mm']['median']:6.1f} {o['grasp_xy_mm']['p90']:5.1f} {o['grasp_xy_mm']['max']:5.1f}      | "
              f"{o['u_abs_p90']:7.1f} {o['v_abs_p90']:7.1f} | {o['grasp_ok']:2d}/{o['n']:<2d} {o['xy_under_2mm']:3d}/{o['n']:<2d} | "
              f"{o['place_mm']['median']:6.1f} {o['place_mm']['p90']:5.1f} {o['place_mm']['max']:5.1f}      {o['place_under_3mm']:2d}/{len(pl):<2d} | "
              f"{o['frames_mean']:6.1f} {o['fails']:5d} {o['sec_mean']:4.0f}" + (f"   misses: {why}" if why else ""))
    phys = [c for c in conds if all("lift_mm" in r["grasp"] for r in rows if r["cond"] == c)]
    if phys:
        print(f"\n{'':6s} | {'held':>5s} {'1st':>4s} {'retry':>5s} | {'believed held':>13s} {'wrongly':>7s} {'gave up':>7s} | "
              f"{'nb moved>2mm':>12s} {'tipped':>6s} | {'placed standing':>15s}")
        for c in phys:
            R = [r for r in rows if r["cond"] == c and r["episode"] in full]
            held = np.array([r["grasp"]["ok"] for r in R])
            tries = np.array([r["grasp"].get("tries", 1) for r in R])
            bel = np.array([r["grasp"].get("believed", True) for r in R])
            nb = [r.get("neighbours") or {} for r in R]
            nbm = sum(1 for x in nb if x.get("n_moved", 0) > 0)
            tip = sum(1 for x in nb if x.get("tipped", 0) > 0)
            st = sum(1 for r in R if r["place"] and r["place"].get("standing"))
            o = out[c]
            o.update(held=int(held.sum()), held_first=int((held & (tries == 1)).sum()), held_retry=int((held & (tries > 1)).sum()),
                     believed=int(bel.sum()), believed_wrong=int((bel & ~held).sum()), gave_up_on_held=int((~bel & held).sum()),
                     nb_moved_eps=nbm, nb_tipped_eps=tip, placed_standing=st)
            print(f"{c:6s} | {o['held']:2d}/{len(R):<2d} {o['held_first']:4d} {o['held_retry']:5d} | {o['believed']:13d} {o['believed_wrong']:7d} "
                  f"{o['gave_up_on_held']:7d} | {nbm:12d} {tip:6d} | {st:15d}")
    json.dump(out, open(os.path.join(sys.argv[1], "summary.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
