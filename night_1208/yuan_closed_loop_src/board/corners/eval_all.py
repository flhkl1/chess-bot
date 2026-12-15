"""Score a trained corner model once on every test set, and compare with the classical saddle detector on the hand-held wrist frames.

  python eval_all.py --ckpt best.pt --out OUT --synth_test DIR [DIR ...] --real_test ITEMS --robot_test ITEMS --handheld SESSION_DIR --calib calib

Test sets (none used for training or for choosing anything):
  synthetic: a render chunk held out of training, scored by camera height (squares above the board);
  real photos: dataset/manifests/combined_test (other videos and games than training), by source;
  robot: the robot's own wrist video of the hover run 20261203_204318 (labels from label_robot.py);
  hand-held: the 68 wrist frames of 20261203_190618 (no labels): how often a lattice is found from the model's corners versus from the
             classical candidates (lattice.xcorners), whole board (lattice.find) and local (locate.local_lattice), plus a picture;
  --seq:     the same for robot runs (the pick runs 211754 and 212926: descents to the board and the table).
"""
import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import data as D  # noqa: E402
import evalc as E  # noqa: E402
import locate as L  # noqa: E402
from model import CornerNet  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import lattice as LT  # noqa: E402


def band(h):
    return "camera < 2 sq up" if h < 2 else "camera 2-4 sq up" if h < 4 else "camera 4-6 sq up" if h < 6 else "camera >= 6 sq up"


def classical_candidates(img):
    """lattice.xcorners: the hand-made saddle test, every candidate (before any lattice)."""
    pts, _, _ = LT.xcorners(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    return np.c_[pts, np.ones(len(pts))] if len(pts) else np.zeros((0, 3))


def classical_lattice(img):
    """The candidates that the classical pipeline keeps: inliers of the lattice grown from them (locate.local_lattice, full and half size)."""
    c = classical_candidates(img)
    r = L.local_lattice(img, c[:, :2]) if len(c) >= 5 else {"ok": False}
    return np.c_[r["pts"], np.ones(len(r["pts"]))] if r["ok"] else np.zeros((0, 3))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--synth_test", nargs="+", required=True)
    ap.add_argument("--real_test", required=True)
    ap.add_argument("--robot_test", default=None)
    ap.add_argument("--handheld", required=True)
    ap.add_argument("--calib", default="calib")
    ap.add_argument("--weights", default="yolo11s-pose.pt")
    ap.add_argument("--seq", nargs="*", help="robot run folders of picked frames (select_frames.py) to analyse like the hand-held ones")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    m = CornerNet(a.weights).cuda().eval()
    m.load_state_dict(torch.load(a.ckpt, map_location="cuda"))
    res = {}
    S = D.synth_items(a.synth_test)
    for it in S:
        it["band"] = band(it["height"] or 9)
    res["synthetic test"] = E.score(m, S, by="band")
    RT = D.load_items(a.real_test)
    res["real photo test"] = E.score(m, RT, by="src")
    # the same tests for the classical detector, same matching (on the robot test its labels ARE classical candidates: not compared there)
    for name, fn in (("classical candidates", classical_candidates), ("classical lattice inliers", classical_lattice)):
        res[f"synthetic test: {name}"] = E.score(None, S, by="band", detect=fn)
        res[f"real photo test: {name}"] = E.score(None, RT, by="src", detect=fn)
    print(json.dumps({k: v for k, v in res.items() if "test" in k}, indent=1), flush=True)
    if a.robot_test:
        res["robot hover run test"] = E.score(m, D.load_items(a.robot_test))
    d = json.load(open(f"{a.calib}/camera_intrinsics_wrist.json"))
    K, dist = np.array(d["K"], float), np.array(d["dist"], float).ravel()
    sets = [("hand-held wrist frames (68, no labels)", "handheld", sorted(glob.glob(f"{a.handheld}/wrist/*.jpg")))]
    for run in a.seq or []:
        name = os.path.basename(os.path.normpath(run))
        sets.append((f"robot run {name} (every frame kept, no labels)", name, sorted(glob.glob(f"{run}/wrist/*.jpg"))))
    for title, tag, files in sets:
        rows, tiles = frames(m, files, K, dist)
        keys = [k for k in rows[0] if k.startswith(("whole board", "local lattice:"))]
        res[title] = {k: f"{sum(r[k] for r in rows)} / {len(rows)}" for k in keys}
        json.dump(rows, open(f"{a.out}/{tag}_rows.json", "w"), indent=0)
        step = max(1, len(tiles) // 48)
        tiles = tiles[::step]
        for k in range(0, len(tiles), 12):
            part = tiles[k:k + 12]
            while len(part) % 3:
                part.append(np.zeros_like(tiles[0]))
            cv2.imwrite(f"{a.out}/{tag}_{k // 12:02d}.jpg", np.vstack([np.hstack(part[i:i + 3]) for i in range(0, len(part), 3)]), [cv2.IMWRITE_JPEG_QUALITY, 85])
    json.dump(res, open(f"{a.out}/results.json", "w"), indent=1)
    print(json.dumps(res, indent=1))


def frames(m, files, K, dist):
    """Per raw wrist frame: undistort, halve; model corners vs classical candidates -> whole-board and local lattices; a drawn tile."""
    rows, tiles = [], []
    for f in files:
        und = cv2.undistort(cv2.imread(f), K, dist, None, K)
        half = cv2.resize(und, (und.shape[1] // 2, und.shape[0] // 2), interpolation=cv2.INTER_AREA)
        det = E.run(m, half)
        cls_pts, cls_dirs, _ = LT.xcorners(cv2.cvtColor(half, cv2.COLOR_BGR2GRAY))
        row = {"frame": os.path.basename(f), "model corners": int(len(det)), "classical candidates": int(len(cls_pts))}
        row["whole board: classical"] = bool(LT.find(und)["ok"] or LT.find(half)["ok"])  # at full and half size, the better
        row["whole board: model"] = bool(L.find_learned(half, det)["ok"]) if len(det) >= 8 else False
        lc = L.local_lattice(half, cls_pts) if len(cls_pts) >= 5 else {"ok": False}
        full_pts, _, _ = LT.xcorners(cv2.cvtColor(und, cv2.COLOR_BGR2GRAY))
        lf = L.local_lattice(und, full_pts) if len(full_pts) >= 5 else {"ok": False}
        if lf["ok"] and lf["rms"] < 2.0 and lf["n"] > (lc["n"] if lc["ok"] else 0):  # full size counts too (its px are half as big)
            lf = dict(lf, rms=lf["rms"] / 2, H=np.diag([0.5, 0.5, 1.0]) @ lf["H"])
            lc = lf
        lm = L.local_lattice(half, det) if len(det) >= 5 else {"ok": False}
        for name, r in (("classical", lc), ("model", lm)):
            row[f"local lattice: {name}"] = bool(r["ok"] and r["n"] >= 8 and r["rms"] < 2.0)  # half-size px; the hinge gap alone leaves about 2 px
            row[f"local lattice inliers: {name}"] = int(r["n"]) if r["ok"] else 0
        rows.append(row)
        im = half.copy()
        for x, y, s in det:
            cv2.circle(im, (int(round(x)), int(round(y))), 4, (0, 255, 0), -1)
            cv2.circle(im, (int(round(x)), int(round(y))), 4, (0, 0, 0), 1)
        if lm["ok"]:
            ij = lm["ij"]
            i0, j0 = ij.min(0) - 1
            i1, j1 = ij.max(0) + 1
            for i in range(int(i0), int(i1) + 1):
                p = cv2.perspectiveTransform(np.array([[[i, j0], [i, j1]]], np.float64), lm["H"])[0]
                cv2.line(im, tuple(p[0].astype(int)), tuple(p[1].astype(int)), (0, 255, 255), 1)
            for j in range(int(j0), int(j1) + 1):
                p = cv2.perspectiveTransform(np.array([[[i0, j], [i1, j]]], np.float64), lm["H"])[0]
                cv2.line(im, tuple(p[0].astype(int)), tuple(p[1].astype(int)), (0, 255, 255), 1)
        txt = f"{row['frame']}  model {len(det)}  lattice {lm['n'] if lm['ok'] else 0}  (classical {lc['n'] if lc['ok'] else 0})"
        cv2.putText(im, txt, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 4)
        cv2.putText(im, txt, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        tiles.append(im)
    return rows, tiles


if __name__ == "__main__":
    main()
