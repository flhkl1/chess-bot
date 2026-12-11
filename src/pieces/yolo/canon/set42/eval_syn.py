"""A piece model on composed wrist renders (compose.py's folder), counted like eval_real.py counts the real looks.

  python eval_syn.py WEIGHTS DS_DIR [--list VAL.txt] [--imgsz 800] [--conf 0.25] [--out OUT.json]

Every labelled piece: found (a detection whose box overlaps the label's with IoU >= 0.3; each detection serves one label), class right,
and the distance of its base keypoint from the label's as a share of the box height. By kind of look and by the height of the piece in
the frame, because the real failure was one of size: the model of the whole-board crops went blind on pieces 300 px and taller.
--list keeps the images named in a list file (the wrist part of mix42.py's val.txt); without it, all of them.
"""
import argparse
import json
import os

import cv2
import numpy as np
from ultralytics import YOLO

ap = argparse.ArgumentParser()
ap.add_argument("weights")
ap.add_argument("ds")
ap.add_argument("--list", default=None)
ap.add_argument("--imgsz", type=int, default=800)
ap.add_argument("--conf", type=float, default=0.25)
ap.add_argument("--out", default=None)
a = ap.parse_args()
meta = {}
for l in open(a.ds + "/meta.jsonl"):
    m = json.loads(l)
    meta[m["name"]] = m
names = sorted(meta)
if a.list:
    keep = {os.path.basename(p)[:-4] for p in open(a.list).read().split()}
    names = [n for n in names if n in keep]
model = YOLO(a.weights)


def iou(b, c):
    x0, y0, x1, y1 = max(b[0], c[0]), max(b[1], c[1]), min(b[2], c[2]), min(b[3], c[3])
    i = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    return i / ((b[2] - b[0]) * (b[3] - b[1]) + (c[2] - c[0]) * (c[3] - c[1]) - i + 1e-9)


rows, n_false = [], 0
for n in names:
    im = cv2.imread("%s/images/%s.jpg" % (a.ds, n))
    H, W = im.shape[:2]
    lab = [[float(t) for t in l.split()] for l in open("%s/labels/%s.txt" % (a.ds, n))]
    r = model.predict(im, imgsz=a.imgsz, conf=a.conf, iou=0.6, verbose=False, max_det=150)[0]
    boxes = r.boxes.xyxy.cpu().numpy()
    cls = r.boxes.cls.cpu().numpy().astype(int)
    kps = r.keypoints.xy.cpu().numpy() if r.keypoints is not None else np.zeros((0, 2, 2))
    gts = [[(L[1] - L[3] / 2) * W, (L[2] - L[4] / 2) * H, (L[1] + L[3] / 2) * W, (L[2] + L[4] / 2) * H] for L in lab]
    pairs = sorted(((iou(g, b), i, j) for i, g in enumerate(gts) for j, b in enumerate(boxes)), reverse=True)
    hit, used = {}, set()
    for v, i, j in pairs:
        if v < 0.3:
            break
        if i not in hit and j not in used:
            hit[i] = j
            used.add(j)
    n_false += len(boxes) - len(used)
    for i, L in enumerate(lab):
        row = dict(kind=meta[n]["look_kind"], h=L[4] * H, found=i in hit)
        if i in hit:
            row["ok"] = bool(cls[hit[i]] == int(L[0]))
            if L[7]:
                row["base"] = float(np.hypot(*(kps[hit[i]][0] - [L[5] * W, L[6] * H])) / (L[4] * H))
        rows.append(row)


def line(tag, R):
    F = [r for r in R if r["found"]]
    b = [r["base"] for r in F if "base" in r]
    print("%-12s %6d %6d %5.0f%% %8d %5.0f%% %12s" % (tag, len(R), len(F), 100 * len(F) / max(1, len(R)), sum(r["ok"] for r in F), 100 * sum(r["ok"] for r in F) / max(1, len(R)),
                                                 "%.3f" % np.median(b) if b else "-"))
    return dict(pieces=len(R), found=len(F), class_ok=sum(r["ok"] for r in F), base_med=float(np.median(b)) if b else None)


print("weights", a.weights, "| images", len(names), "| input size", a.imgsz, "| detections on no labelled piece", n_false)
print("%-12s %6s %6s %6s %8s %6s %12s" % ("", "pieces", "found", "", "class ok", "", "base / height"))
summ = {"all": line("all", rows)}
for k in ("hover", "pre", "final"):
    summ[k] = line(k, [r for r in rows if r["kind"] == k])
for lo, hi in ((0, 100), (100, 200), (200, 300), (300, 2000)):
    summ["h%d" % lo] = line("%d-%d px" % (lo, hi) if hi < 2000 else "%d+ px" % lo, [r for r in rows if lo <= r["h"] < hi])
if a.out:
    json.dump(dict(weights=a.weights, imgsz=a.imgsz, false=n_false, summary=summ), open(a.out, "w"), indent=1)
