"""Benchmark report for sim_pick.py runs made with --bench 1 --log_all_reads 1.

  python bench_report.py RUN [RUN ...] [--json OUT.json]

1. Control outcome per run (tier) and condition: true grasp error at closing (|xy|, |u| across the jaw, |v| along the pads), success
   under the sim's push-grasp rule and under a 2 mm board-grasp budget (Jack's long rig: the board grasp tolerates ~2 mm), the place
   error, looks without a board pose. For the loop also by piece type and by square (edge file/rank vs inside).
2. Piece position estimators, scored offline on the SAME logged pick-phase frames (PiecePose keypoints + the measured camera pose of
   each frame; truth from the scene). Frame sets: "hover" (the hover frames only), "used" (the frames the controller reads: hover and
   the descent levels down to 45 mm), "all" (also the pre-grasp and grasp-height frames, read for logging only). Estimators:
     base      median over frames of the base keypoint's ray on the board plane
     top       median over frames of the top keypoint's ray at the type's height
     fit_free  vertical-axis fit, base + top, height free (piece_fit.fit)
     fit_h     the same with the type's height known (base weight 0.5)
     fuse      the controller's rule (piece_fit.fuse: top only with the height known; base only for knights or when tops disagree)
     agree     a robustness probe: the fuse result while it is within 3 mm of the base estimate, else the base
   Scored per piece type group (knight / others) and tier: median, p90, max of the xy error (mm).
"""
import argparse
import json
import os
import sys
from collections import defaultdict

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from perceive import ray_plane  # noqa: E402
from piece_fit import FRAC, fit, fuse, top_on_plane  # noqa: E402

EDGE = lambda sq: sq[0] in (0, 7) or sq[1] in (0, 7)     # noqa: E731


def stats(x):
    x = np.asarray(x, float)
    if not len(x):
        return {"n": 0}
    return {"n": int(len(x)), "median": float(np.median(x)), "p90": float(np.percentile(x, 90)), "max": float(x.max())}


def fmt(s, keys=("median", "p90", "max")):
    return " / ".join(f"{s[k]:.2f}" for k in keys) if s.get("n") else "-"


def control(rows):
    out = {}
    for cond in ("open", "hover", "loop"):
        R = [r for r in rows if r["cond"] == cond]
        if not R:
            continue
        g = np.array([[r["grasp"]["xy_mm"], abs(r["grasp"]["u_mm"]), abs(r["grasp"]["v_mm"])] for r in R])
        ok = np.array([r["grasp"]["ok"] for r in R])
        b2 = (g[:, 0] <= 2.0)
        pl = [r["place"]["dist_mm"] for r in R if r["place"]]
        fails = sum(r["fails"] for r in R)
        looks = sum(len(r["log"]) for r in R)
        out[cond] = {"n": len(R), "grasp_xy": stats(g[:, 0]), "u": stats(g[:, 1]), "v": stats(g[:, 2]), "push_ok": int(ok.sum()),
                     "board2mm_ok": int(b2.sum()), "place": stats(pl), "place_le2": int((np.array(pl) <= 2).sum()),
                     "place_le3": int((np.array(pl) <= 3).sum()), "no_board_looks": f"{fails}/{looks}",
                     "frames_mean": float(np.mean([r["frames"] for r in R])), "sec_mean": float(np.mean([r["sec"] for r in R]))}
    L = [r for r in rows if r["cond"] == "loop"]
    by = defaultdict(list)
    for r in L:
        by["type " + r["letter"].upper()].append(r["grasp"]["xy_mm"])
        by["edge square" if EDGE(r["square"]) else "inside square"].append(r["grasp"]["xy_mm"])
    out["loop_by"] = {k: stats(v) for k, v in sorted(by.items())}
    return out


def estimators(rows, K):
    res = defaultdict(lambda: defaultdict(list))
    for r in rows:
        if r["cond"] != "loop":
            continue
        letter = r["letter"].upper()
        h = r["z_g_mm"] / 1000 / FRAC[letter]
        grp = "knight" if letter == "N" else "others"
        frames = []
        for x in r["log"]:
            if "piece_px_rot" not in x or x["tag"].startswith("post") or "T_cam_meas" not in x or "piece_err_mm_rot" not in x:
                continue
            T = np.array(x["T_cam_meas"])
            b, t = np.array(x["piece_px_rot"][:2]), np.array(x["piece_px_rot"][2:])
            meas = np.array(x["piece_xy_meas"]) if x.get("piece_xy_meas") else ray_plane(T, K, b[None])[0][0]
            truth = meas - np.array(x["piece_err_mm_rot"]) / 1000
            lvl = x["tag"].rstrip("0123456789").rstrip("_")
            frames.append((lvl, T, b, t, truth))
        if not frames:
            continue
        truth = frames[0][4]
        sets = {"hover": [f for f in frames if f[0] == "hover"],
                "used": [f for f in frames if f[0] in ("hover", "d65", "d45")],
                "all": frames}
        for sname, F in sets.items():
            if not F:
                continue
            obs = [(T, b, t) for _, T, b, t, _ in F]
            base = np.median([ray_plane(T, K, b[None])[0][0] for T, b, _ in obs], axis=0)
            top = np.median([top_on_plane(T, K, t, h) for T, _, t in obs], axis=0)
            est = {"base": base, "top": top}
            if len(obs) >= 2:
                est["fit_free"] = fit(obs, K)[0]
            est["fit_h"] = fit(obs, K, h_known=h)[0]
            fz = fuse(obs, K, h, letter)[0]
            est["fuse"] = fz
            est["agree"] = fz if np.linalg.norm(fz - base) <= 0.003 else base
            for k, v in est.items():
                res[(sname, grp)][k].append(float(np.linalg.norm(v - truth) * 1000))
    return {f"{s}/{g}": {k: stats(v) for k, v in d.items()} for (s, g), d in sorted(res.items())}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    report = {}
    for d in a.runs:
        args = json.load(open(os.path.join(d, "args.json")))
        ip = args["intrinsics"]
        ip = ip if os.path.exists(ip) else os.path.join(os.path.expanduser("~/chess180"), ip)
        K = np.array(json.load(open(ip))["K"], float)
        K[0, 1], K[1, 1] = 0.0, K[0, 0]
        rows = [json.loads(l) for l in open(os.path.join(d, "episodes.jsonl")) if l.strip()]
        name = os.path.basename(d.rstrip("/"))
        c, e = control(rows), estimators(rows, K)
        report[name] = {"control": c, "estimators": e}
        print(f"\n== {name}: {len({r['episode'] for r in rows})} episodes")
        print("cond   | grasp |xy| mm med/p90/max | |u| p90 | |v| p90 | push ok | <=2mm | place mm med/p90/max | <=2 | <=3 | no-board looks")
        for cond in ("open", "hover", "loop"):
            if cond not in c:
                continue
            o = c[cond]
            print(f"{cond:6s} | {fmt(o['grasp_xy']):>24s} | {o['u']['p90']:7.2f} | {o['v']['p90']:7.2f} | {o['push_ok']:3d}/{o['n']:<3d} | "
                  f"{o['board2mm_ok']:2d}/{o['n']:<2d} | {fmt(o['place']):>20s} | {o['place_le2']:3d} | {o['place_le3']:3d} | {o['no_board_looks']}")
        print("loop grasp |xy| by stratum (med/p90/max):", "; ".join(f"{k} {fmt(v)} (n {v['n']})" for k, v in c["loop_by"].items()))
        print("piece estimators, xy error mm med/p90/max:")
        for k, d_ in e.items():
            print(f"  {k:14s} " + "  ".join(f"{m} {fmt(s)}" for m, s in d_.items()))
    if a.json:
        json.dump(report, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
