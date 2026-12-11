"""Labels for the REAL wrist looks of a rig session, from geometry instead of from the model under test.

  python label_real.py SAMPLES.json FRAMES_DIR PAWN.obj OUT_DIR [--piece p --height_mm 37]

Each look has its measured camera pose (board corners). The piece's place on the board is ONE point per pick, used for every look
of that pick: before the grasp the loop's refined estimate (the first look only carries the square's centre), after the release the
median of the reads of the post looks. A pick with neither is left out. The piece's mesh is put there and projected: tight box, base
centre, top of the axis, in the format compose.py writes (frame turned by 180 degrees, as the model gets it). Only looks with the
jaws open (the piece stands on the board). A piece mostly under a jaw or outside the frame gets no label, like in compose.py.
OUT_DIR/sheet_*.jpg shows every label for checking by eye; frames whose label is off go to --reject (one file name per line),
frames without the piece on the board to --empty (kept, with an empty label).
"""
import argparse
import json
import os

import cv2
import numpy as np

from compose import NAMES, jaw_alpha

ap = argparse.ArgumentParser()
ap.add_argument("samples")
ap.add_argument("frames")
ap.add_argument("mesh")
ap.add_argument("out")
ap.add_argument("--piece", default="p")
ap.add_argument("--height_mm", type=float, default=37.0)
ap.add_argument("--reject", default=None)
ap.add_argument("--empty", default=None)
a = ap.parse_args()
os.makedirs(a.out + "/images", exist_ok=True)
os.makedirs(a.out + "/labels", exist_ok=True)
d = json.load(open(a.samples))
K = np.array(d["K"], float)
V = np.array([[float(x) for x in l.split()[1:4]] for l in open(a.mesh) if l.startswith("v ")]) * a.height_mm / 1000
cover = jaw_alpha()
W, H = 1280, 720
meta, tiles = [], []
reject = set(open(a.reject).read().split()) if a.reject else set()
empty = set(open(a.empty).read().split()) if a.empty else set()
use = [f for f in d["frames"] if f.get("T_cam_meas") and f.get("piece_est_mm") and f.get("jaw_deg", 0) >= 15]
PLACE = {}
for run in sorted({f["run"] for f in use}):
    for post in (False, True):
        fs = [f for f in use if f["run"] == run and f["tag"].startswith("post") == post]
        if not fs:
            continue
        est = [np.array(f["piece_est_mm"][:2], float) for f in fs]
        reads = [np.array(xy, float) for f, e in zip(fs, est) for xy in (f.get("pieces") or {}).get("xy_mm", []) if np.hypot(*(np.array(xy) - e)) < 30]
        if not post and np.hypot(*(est[-1] - est[0])) > 1e-6:
            PLACE[run, post] = est[-1]
        elif reads:
            PLACE[run, post] = np.median(reads, 0)
for f in use:
    key = (f["run"], f["tag"].startswith("post"))
    if key not in PLACE or f["file"] in reject:
        continue
    Ti = np.linalg.inv(np.array(f["T_cam_meas"], float))
    p = np.r_[PLACE[key] / 1000, 0.0]

    def proj(X):
        c = X @ Ti[:3, :3].T + Ti[:3, 3]
        q = c @ K.T
        return q[:, :2] / q[:, 2:3], c[:, 2]

    uv, z = proj(V + p)
    kp, _ = proj(np.array([p, p + [0, 0, a.height_mm / 1000]]))
    name = "r42_" + f["file"][:-4]
    im = cv2.rotate(cv2.imread(os.path.join(a.frames, f["file"])), cv2.ROTATE_180)
    row = None
    vis = uv[(z > 0.0013) & (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H)]      # as render_set42.cut_labels
    if len(vis) >= 0.25 * len(V) and f["file"] not in empty:
        c0, r0, c1, r1 = vis[:, 0].min(), vis[:, 1].min(), vis[:, 0].max(), vis[:, 1].max()
        if c1 - c0 >= 8 and r1 - r0 >= 8 and float((cover[int(r0):int(r1) + 1, int(c0):int(c1) + 1] > 0.5).mean()) <= 0.65:
            b = [max(0.0, W - 1 - c1), max(0.0, H - 1 - r1), W - 1 - c0, H - 1 - r0]
            row = [NAMES.index(a.piece), (b[0] + b[2]) / 2 / W, (b[1] + b[3]) / 2 / H, (b[2] - b[0]) / W, (b[3] - b[1]) / H]
            for u, v in kp:
                row += [max(0.0, W - 1 - u) / W, max(0.0, H - 1 - v) / H, 2] if 0 <= u < W and 0 <= v < H else [0.0, 0.0, 0]
    cv2.imwrite("%s/images/%s.jpg" % (a.out, name), im, [cv2.IMWRITE_JPEG_QUALITY, 95])
    with open("%s/labels/%s.txt" % (a.out, name), "w") as fo:
        if row:
            fo.write("%d " % row[0] + " ".join("%d" % v if i in (7, 10) else "%.6f" % v for i, v in enumerate(row[1:], 1)) + "\n")
    meta.append(dict(name=name, file=f["file"], run=f["run"], tag=f["tag"], labelled=bool(row), cam_mm=round(float(np.array(f["T_cam_meas"])[2][3]) * 1000, 1)))
    t = im.copy()
    if row:
        x, y, w, h = row[1] * W, row[2] * H, row[3] * W, row[4] * H
        cv2.rectangle(t, (int(x - w / 2), int(y - h / 2)), (int(x + w / 2), int(y + h / 2)), (60, 150, 255), 2)
        for j, col in ((5, (0, 0, 255)), (8, (255, 80, 0))):
            if row[j + 2]:
                cv2.circle(t, (int(row[j] * W), int(row[j + 1] * H)), 7, col, 2)
    cv2.putText(t, "%s %s" % (f["run"], f["tag"]) + ("" if row else "  no label"), (10, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
    tiles.append(cv2.resize(t, (640, 360), interpolation=cv2.INTER_AREA))
json.dump(meta, open(a.out + "/meta.json", "w"), indent=1)
for k in range(0, len(tiles), 20):
    part = tiles[k:k + 20]
    while len(part) % 4:
        part.append(np.zeros_like(part[0]))
    cv2.imwrite("%s/sheet_%d.jpg" % (a.out, k // 20), np.vstack([np.hstack(part[i:i + 4]) for i in range(0, len(part), 4)]), [cv2.IMWRITE_JPEG_QUALITY, 85])
runs = {}
for m in meta:
    runs.setdefault(m["run"], [0, 0])
    runs[m["run"]][0] += 1
    runs[m["run"]][1] += m["labelled"]
print(len(meta), "frames,", sum(m["labelled"] for m in meta), "with a label; per run (frames, labelled):", runs)
