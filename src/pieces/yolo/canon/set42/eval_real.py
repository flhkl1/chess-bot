"""A piece model on the real wrist looks that label_real.py labelled, the way the loop runs it (1280, conf 0.25, iou 0.6, the frame
already turned by 180 degrees).

  python eval_real.py WEIGHTS REAL_DIR [--runs b7a1_s1,b7e3_s1,...] [--out OUT.json] [--sheet OUT.jpg]

Per labelled piece: found (a detection whose box overlaps the label's with IoU >= 0.3), its class, and how far its base keypoint is
from the label's (px, and mm on the board through the look's own camera pose when --samples is given). Per frame: detections that match
no label (false alarms). Numbers by kind of look (hover, pre, final, post), because the close looks are where the old model went blind.
"""
import argparse
import json
import os

import cv2
import numpy as np
from ultralytics import YOLO

NAMES = "PNBRQKpnbrqk"
ap = argparse.ArgumentParser()
ap.add_argument("weights")
ap.add_argument("real")
ap.add_argument("--runs", default=None)
ap.add_argument("--samples", default=None)
ap.add_argument("--out", default=None)
ap.add_argument("--sheet", default=None)
ap.add_argument("--imgsz", type=int, default=1280)
ap.add_argument("--conf", type=float, default=0.25)
a = ap.parse_args()
meta = json.load(open(a.real + "/meta.json"))
if a.runs:
    meta = [m for m in meta if m["run"] in a.runs.split(",")]
pose = {}
if a.samples:
    d = json.load(open(a.samples))
    Kc = np.array(d["K"], float)
    pose = {f["file"]: np.array(f["T_cam_meas"], float) for f in d["frames"] if f.get("T_cam_meas")}
model = YOLO(a.weights)
W, H = 1280, 720


def iou(b, c):
    x0, y0, x1, y1 = max(b[0], c[0]), max(b[1], c[1]), min(b[2], c[2]), min(b[3], c[3])
    i = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    return i / ((b[2] - b[0]) * (b[3] - b[1]) + (c[2] - c[0]) * (c[3] - c[1]) - i + 1e-9)


def kind(tag):
    return "hover" if tag.startswith(("hover", "d")) else "pre" if tag.startswith("pre") else "final" if tag.startswith("final") else "post"


def on_board(file, u, v):
    """Image point (of the turned frame) -> the board plane, mm."""
    T = pose[file]
    ray = T[:3, :3] @ (np.linalg.inv(Kc) @ np.array([W - 1 - u, H - 1 - v, 1.0]))
    return (T[:3, 3] - ray * T[2, 3] / ray[2])[:2] * 1000


rows, tiles = [], []
for m in meta:
    im = cv2.imread("%s/images/%s.jpg" % (a.real, m["name"]))
    lab = [[float(t) for t in l.split()] for l in open("%s/labels/%s.txt" % (a.real, m["name"]))]
    r = model.predict(im, imgsz=a.imgsz, conf=a.conf, iou=0.6, verbose=False, max_det=150)[0]
    boxes = r.boxes.xyxy.cpu().numpy()
    cls = r.boxes.cls.cpu().numpy().astype(int)
    cf = r.boxes.conf.cpu().numpy()
    kps = r.keypoints.xy.cpu().numpy() if r.keypoints is not None else np.zeros((0, 2, 2))
    used = set()
    row = dict(name=m["name"], run=m["run"], tag=m["tag"], kind=kind(m["tag"]), cam_mm=m["cam_mm"], labelled=bool(lab), n_det=len(boxes))
    for L in lab:
        gb = [(L[1] - L[3] / 2) * W, (L[2] - L[4] / 2) * H, (L[1] + L[3] / 2) * W, (L[2] + L[4] / 2) * H]
        best = max(range(len(boxes)), key=lambda i: (iou(gb, boxes[i]) >= 0.3, cf[i]), default=None)
        if best is not None and iou(gb, boxes[best]) >= 0.3:
            used.add(best)
            row.update(found=True, cls=NAMES[cls[best]], conf=round(float(cf[best]), 3), iou=round(float(iou(gb, boxes[best])), 3))
            if L[7]:
                e = kps[best][0] - [L[5] * W, L[6] * H]
                row["base_px"] = round(float(np.hypot(*e)), 1)
                if m["file"] in pose:
                    row["base_mm"] = round(float(np.hypot(*(on_board(m["file"], *kps[best][0]) - on_board(m["file"], L[5] * W, L[6] * H)))), 2)
        else:
            row.update(found=False)
        row["want"] = NAMES[int(L[0])]
    row["false_alarms"] = [(NAMES[cls[i]], round(float(cf[i]), 2)) for i in range(len(boxes)) if i not in used]
    rows.append(row)
    if a.sheet:
        t = im.copy()
        for L in lab:
            cv2.rectangle(t, (int((L[1] - L[3] / 2) * W), int((L[2] - L[4] / 2) * H)), (int((L[1] + L[3] / 2) * W), int((L[2] + L[4] / 2) * H)), (255, 255, 255), 2)
        for i in range(len(boxes)):
            col = (70, 230, 70) if i in used else (0, 0, 255)
            b = boxes[i].astype(int)
            cv2.rectangle(t, (b[0], b[1]), (b[2], b[3]), col, 3)
            cv2.putText(t, "%s %.2f" % (NAMES[cls[i]], cf[i]), (b[0] + 4, max(30, b[1] - 8)), cv2.FONT_HERSHEY_SIMPLEX, 1.2, col, 3)
            cv2.circle(t, tuple(int(v) for v in kps[i][0]), 8, (0, 0, 255), -1)
        cv2.putText(t, "%s %s" % (m["run"], m["tag"]), (10, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
        tiles.append(cv2.resize(t, (480, 270), interpolation=cv2.INTER_AREA))
print("weights", a.weights, "| frames", len(rows))
print("%-6s %6s %6s %9s %14s %12s %12s" % ("look", "pieces", "found", "class ok", "base px median", "base mm med", "false alarms"))
summ = {}
for k in ("hover", "pre", "final", "post", "all"):
    R = [r for r in rows if r["labelled"] and (k == "all" or r["kind"] == k)]
    F = [r for r in R if r["found"]]
    ok = [r for r in F if r["cls"] == r["want"]]
    px = [r["base_px"] for r in F if "base_px" in r]
    mm = [r["base_mm"] for r in F if "base_mm" in r]
    fa = sum(len(r["false_alarms"]) for r in rows if k == "all" or r["kind"] == k)
    summ[k] = dict(pieces=len(R), found=len(F), class_ok=len(ok), base_px_median=float(np.median(px)) if px else None, base_mm_median=float(np.median(mm)) if mm else None,
                   base_mm_max=float(np.max(mm)) if mm else None, false_alarms=fa)
    print("%-6s %6d %6d %9d %14s %12s %12d" % (k, len(R), len(F), len(ok), "%.1f" % np.median(px) if px else "-", "%.2f" % np.median(mm) if mm else "-", fa))
print("classes given to the found pieces:", {c: sum(r["cls"] == c for r in rows if r.get("found")) for c in sorted({r["cls"] for r in rows if r.get("found")})})
if a.out:
    json.dump(dict(weights=a.weights, summary=summ, rows=rows), open(a.out, "w"), indent=1)
if a.sheet and tiles:
    while len(tiles) % 5:
        tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(a.sheet, np.vstack([np.hstack(tiles[i:i + 5]) for i in range(0, len(tiles), 5)]), [cv2.IMWRITE_JPEG_QUALITY, 85])
