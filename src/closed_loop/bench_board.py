"""Board-pose benchmark on the saved frames of sim_pick.py runs: how well each way of finding the wrist camera against the board does,
with the true camera pose from the scene, and how much prediction error each survives.

  python bench_board.py RUN [RUN ...] --corner_ckpt C.pt --pose_weights P.pt --yolo_base Y.pt [--json OUT]

Per loop-condition frame (the frame file, its logged prediction T_cam_pred and truth T_cam_true):
  lattice   first-look method (perceive._board_pose, trusted=False): local lattice, every labelling by PnP, nearest to the prediction;
            then the tracking fallback; then (--phase 1) the lattice-free phase labelling
  track     projection tracking from the prediction (perceive.track_pose)
  each run with the logged prediction and with extra prediction error: first look +5 mm / 1.5 deg, +10 mm / 3 deg (FK-sized) and
  +15 mm / 4 deg (beyond; --draws random errors per frame),
  tracking +1 mm / 0.3 deg and +3 mm / 1 deg (a missed or bad frame in between).
Scored by camera height band (the camera sees larger squares lower down): success rate, the error at the TCP point (the measured
camera pose times the TRUE camera-to-TCP transform, against the truth: pure perception error where it matters; the camera centre
itself moves more because a small rotation error swings it), and wrong answers (> 5 mm at the TCP after passing every check).
"""
import argparse
import glob
import json
import os
import sys
from collections import defaultdict

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from arm_long import LongArm  # noqa: E402
from perceive import Perception, inv  # noqa: E402


def perturb(T, mm, deg, rng):
    d = rng.normal(size=3)
    d *= mm / 1000 / np.linalg.norm(d)
    a = rng.normal(size=3)
    a *= np.radians(deg) / np.linalg.norm(a)
    P = T.copy()
    P[:3, :3] = cv2.Rodrigues(a)[0] @ P[:3, :3]
    P[:3, 3] += d
    return P


def band(z):
    return "cam < 70 mm" if z < 0.07 else ("cam 70-100 mm" if z < 0.10 else "cam >= 100 mm")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--corner_ckpt", required=True)
    ap.add_argument("--pose_weights", required=True)
    ap.add_argument("--yolo_base", required=True)
    ap.add_argument("--json", default=None)
    ap.add_argument("--max_frames", type=int, default=100000)
    ap.add_argument("--parity", type=int, default=0, help="first look: square-colour check on (1) / off (0)")
    ap.add_argument("--phase", type=int, default=1, help="first look: lattice-free phase labelling as the fallback on (1) / off (0)")
    ap.add_argument("--veto", type=int, default=1, help="first look: square-colour veto on (1) / off (0)")
    ap.add_argument("--draws", type=int, default=1, help="random prediction errors per frame for the first-look rows")
    ap.add_argument("--min_pts", type=int, default=6, help="fewest corners for a pose")
    ap.add_argument("--hover_only", type=int, default=0, help="only frames from 100 mm up (where the controller makes its first looks)")
    a = ap.parse_args()
    per = None
    rng = np.random.default_rng(0)
    res = defaultdict(lambda: {"ok": 0, "n": 0, "err": [], "wrong": 0})
    why = defaultdict(lambda: defaultdict(int))
    cs = []
    nfr = 0
    for d in a.runs:
        args = json.load(open(os.path.join(d, "args.json")))
        ip = args["intrinsics"] if os.path.exists(args["intrinsics"]) else os.path.join(os.path.expanduser("~/chess180"), args["intrinsics"])
        K = np.array(json.load(open(ip))["K"], float)
        K[0, 1], K[1, 1] = 0.0, K[0, 0]
        if per is None:
            per = Perception(a.corner_ckpt, a.pose_weights, K, 0.02725, yolo_base=a.yolo_base, parity=bool(a.parity), phase=bool(a.phase), colour_veto=bool(a.veto))
            hp = args["hand_eye"] if os.path.exists(args["hand_eye"]) else os.path.join(os.path.expanduser("~/chess180"), args["hand_eye"])
            arm = LongArm(hand_eye=hp)
            p_tcp = (inv(arm.T_gc) @ arm.T_g_tcp)[:, 3]          # the TCP in the camera frame (true)
        tier = os.path.basename(d.rstrip("/"))
        for l in open(os.path.join(d, "episodes.jsonl")):
            r = json.loads(l)
            if r["cond"] != "loop":
                continue
            per.new_board()
            for x in r["log"]:
                if "T_cam_true" not in x or nfr >= a.max_frames:
                    continue
                f = [p for p in glob.glob(os.path.join(d, f"ep{r['episode']:03d}", "img", f"loop_*_{x['tag']}.jpg")) if "_ann" not in p]
                if len(f) != 1:
                    continue
                img = cv2.imread(f[0])
                Tt, Tp = np.array(x["T_cam_true"]), np.array(x["T_cam_pred"])
                held = x["tag"].startswith(("phover", "pd", "ppre", "pfinal"))
                if a.hover_only and Tt[2, 3] < 0.10:
                    continue
                b = band(Tt[2, 3]) + (" held" if held else "")
                half, det, lat = per.corners(img)
                nfr += 1
                trials = [("lattice", Tp, False)]
                for _ in range(a.draws):
                    trials += [("lattice +5mm/1.5deg", perturb(Tp, 5, 1.5, rng), False), ("lattice +10mm/3deg", perturb(Tp, 10, 3, rng), False),
                               ("lattice +15mm/4deg", perturb(Tp, 15, 4, rng), False)]
                trials += [("track +1mm/0.3deg", perturb(Tt, 1, 0.3, rng), True), ("track +3mm/1deg", perturb(Tt, 3, 1, rng), True)]
                for name, P, trk in trials:
                    if trk:
                        o = per.track_pose(det, P, a.min_pts)
                    else:
                        o = per._board_pose(img, P, a.min_pts, trusted=False)
                        if o["ok"] and not per.sane(o["T"], P, False):
                            o = {"ok": False, "why": "not sane"}
                        if o["ok"]:
                            e_ = float(np.linalg.norm((o["T"] @ p_tcp)[:3] - (Tt @ p_tcp)[:3]) * 1000)
                            cs.append((e_ > 5, o.get("colours", np.nan)))
                    if not o["ok"]:
                        w = str(o.get("why", "?"))
                        why[name][w.split(":")[0].split("(")[0].strip()[:40]] += 1
                    k = (name, b)
                    res[k]["n"] += 1
                    res[(name, "all " + tier)]["n"] += 1
                    if o["ok"]:
                        e = float(np.linalg.norm((o["T"] @ p_tcp)[:3] - (Tt @ p_tcp)[:3]) * 1000)
                        for kk in (k, (name, "all " + tier)):
                            res[kk]["ok"] += 1
                            res[kk]["err"].append(e)
                            res[kk]["wrong"] += int(e > 5)
    out = {}
    for (name, b), v in sorted(res.items()):
        e = np.array(v["err"])
        out[f"{name} | {b}"] = {"n": v["n"], "ok": v["ok"], "wrong": v["wrong"],
                                "err_mm": [float(np.median(e)), float(np.percentile(e, 90)), float(e.max())] if len(e) else None}
        print(f"{name:22s} {b:24s} ok {v['ok']:4d}/{v['n']:<4d} wrong {v['wrong']:3d}  err mm "
              + (f"{np.median(e):.2f} / {np.percentile(e, 90):.2f} / {e.max():.2f}" if len(e) else "-"))
    c_ = np.array(cs, float)
    if len(c_) and np.isfinite(c_[:, 1]).any():
        for lab, m in (("right", c_[:, 0] == 0), ("wrong", c_[:, 0] == 1)):
            v = c_[m, 1][np.isfinite(c_[m, 1])]
            if len(v):
                print(f"square-colour score, {lab} first-look poses: n {len(v)}, min {v.min():+.2f}, p5 {np.percentile(v, 5):+.2f}, median {np.median(v):+.2f}, max {v.max():+.2f}")
    for name, d_ in why.items():
        print(f"fails {name:22s}", dict(sorted(d_.items(), key=lambda kv: -kv[1])))
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
