# ruff: noqa: SIM115
"""Shared code for the YOLO11 branch: paths, item loaders for every split/test set, camera pose from the board corners,
the cylinder box rule (piece labels), and the box->square decoder.

Run everything with cwd = the main checkout that holds data/ and results/ (default /home/andrew/berkeley/cs180/final_project/chess-bot-pieces);
code is imported from this worktree. Inputs are read relative to the cwd; outputs go to ROOT_OUT (this worktree) or WORK (outside git).

Conventions (same as the rest of the project): corners a1,h1,h8,a8 in image px; squares r*8+f (a1=0, h8=63); classes 0 empty, 1-6 PNBRQK, 7-12 pnbrqk.
"""

import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(os.path.join(HERE, "..", ".."))
for p in (os.path.join(SRC, "pieces"), os.path.join(SRC, "pieces", "real"), os.path.join(SRC, "pieces", "real", "stress"), os.path.join(SRC, "data"), os.path.join(SRC, "board"), os.path.join(SRC, "pieces", "multiset")):
    if p not in sys.path:
        sys.path.insert(0, p)

WORK = "/home/andrew/berkeley/cs180/final_project/yolo_work"  # datasets (symlinks + labels), runs: outside git
ROOT_OUT = os.path.abspath(os.path.join(SRC, ".."))  # this worktree
OUT = os.path.join(ROOT_OUT, "results", "pieces", "yolo")
WEIGHTS = "/home/andrew/berkeley/cs180/final_project/yolo_weights"
NAMES = ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]
OUTER = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32)

# ---- the box rule (written into RESULTS.md before training) ----
RADIUS = 0.35  # squares
HEIGHT = {1: 0.9, 2: 1.2, 3: 1.4, 4: 1.05, 5: 1.65, 6: 1.8}  # by piece type 1..6 (P N B R Q K), square units; tuned by eye on the QA sheets (RESULTS.md "YOLO box rule"); start values were 1.0 1.3 1.5 1.1 1.8 2.0
NCIRC = 36


# ------------------------------------------------------------------------------------------------
# items: dict(id, path, corners (4,2) a1,h1,h8,a8, y (64,), f, W, H, src, [elev], [video])
# ------------------------------------------------------------------------------------------------
def _wh(it):
    im = cv2.imread(it["path"])
    it["H"], it["W"] = im.shape[:2]
    return it


def load_video_items(name):
    """items_cls_train_sam / items_cls_val / items_test (multiset)"""
    out = []
    for x in json.load(open(f"data/pieces/multiset/{name}.json")):
        out.append({"id": f"{x['src']}_{x['id']}", "path": x["path"], "corners": np.asarray(x["corners"], float), "y": np.asarray(x["y"], int), "f": x.get("f"), "src": x["src"], "video": x.get("video", "")})
    return out


def load_chessred(split):
    from data_real import CACHE, RealIndex

    idx = RealIndex()
    out = []
    for iid in idx.split(split):
        out.append({"id": f"chessred_{iid}", "path": f"{CACHE}/{iid}.jpg", "corners": idx.corners[iid], "y": np.asarray(idx.labels[iid], int), "f": float(idx.K(iid)[0, 0]), "W": 1536, "H": 1536, "src": "chessred", "elev_gt": idx.ang[iid]["elev"]})
    return out


def load_fenit():
    G = json.load(open("data/pieces/stress/fenit/gt_all.json"))["gt"]
    return [{"id": f"fenit_{k}", "path": f"data/pieces/stress/fenit/img/{k}.jpg", "corners": np.asarray(g["corners"], float), "y": np.asarray(g["y"], int), "f": g["f"], "W": g["W"], "H": g["H"], "src": "fenit", "elev_gt": g["elev"]} for k, g in sorted(G.items())]


def chessq_labels(m):
    y = np.zeros(64, int)
    for k, v in enumerate(m["labels"]):
        row, f = divmod(k, 8)
        y[(7 - row) * 8 + f] = v
    return y


def load_chessq_meta():
    return {m["id"]: m for m in map(json.loads, open("data/pieces/stress/chessq/metadata.jsonl"))}


# ------------------------------------------------------------------------------------------------
# camera + cylinder box rule
# ------------------------------------------------------------------------------------------------
def camera(corners, W, H, f=None):
    """Board->camera pose from the 4 corners and the focal length (principal point = image centre; f=None -> focal_elev estimate).
    Returns (K, R, t, up): board point (X,Y,Z) in squares, Z along `up`*r3 (= toward the camera), maps to K (R @ (X,Y,Z*up)... see project())."""
    from pose import focal_elev

    if f is None or not np.isfinite(f):
        f = focal_elev(corners, W, H)[0]
    K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]])
    Hm = cv2.getPerspectiveTransform(OUTER, np.asarray(corners, np.float32)).astype(np.float64)
    M = np.linalg.inv(K) @ Hm
    lam = (np.linalg.norm(M[:, 0]) + np.linalg.norm(M[:, 1])) / 2
    M = M / lam
    if M[2, 2] < 0:
        M = -M
    r1, r2, t = M[:, 0], M[:, 1], M[:, 2]
    r3 = np.cross(r1, r2)
    R = np.stack([r1, r2, r3], 1)
    C = -R.T @ t
    up = 1.0 if C[2] > 0 else -1.0  # +Z of the piece = toward the camera
    return K, R, t, up


def project(cam, pts):
    """pts (n,3) board coordinates (X,Y squares, Z height squares above the board). Returns (n,2) px and the camera-frame depth."""
    K, R, t, up = cam
    P = np.asarray(pts, float).copy()
    P[:, 2] *= up
    X = (R @ P.T).T + t
    x = (K @ X.T).T
    return x[:, :2] / x[:, 2:3], X[:, 2]


def piece_box(cam, f, r, typ, radius=RADIUS, heights=None):
    """2D bbox (x0,y0,x1,y1) of the vertical cylinder of piece type `typ` (1..6) on square (f file, r rank): centre (f+.5, r+.5), radius, height."""
    h = (heights or HEIGHT)[typ]
    a = np.linspace(0, 2 * np.pi, NCIRC, endpoint=False)
    cx, cy = f + 0.5 + radius * np.cos(a), r + 0.5 + radius * np.sin(a)
    pts = np.concatenate([np.stack([cx, cy, np.zeros(NCIRC)], 1), np.stack([cx, cy, np.full(NCIRC, h)], 1)])
    p, z = project(cam, pts)
    if (z <= 1e-6).any():
        return None
    return np.array([p[:, 0].min(), p[:, 1].min(), p[:, 0].max(), p[:, 1].max()])


def board_boxes(cam, y, heights=None):
    """List of (square, class13, box) for every occupied square of label vector y."""
    out = []
    for s in range(64):
        c = int(y[s])
        if c == 0:
            continue
        b = piece_box(cam, s % 8, s // 8, (c - 1) % 6 + 1, heights=heights)
        if b is not None:
            out.append((s, c, b))
    return out


def clip_box(b, W, H):
    """Returns (clipped box, fraction of the box area lost by clipping)."""
    a0 = max((b[2] - b[0]) * (b[3] - b[1]), 1e-9)
    c = np.array([np.clip(b[0], 0, W), np.clip(b[1], 0, H), np.clip(b[2], 0, W), np.clip(b[3], 0, H)])
    return c, 1 - max(c[2] - c[0], 0) * max(c[3] - c[1], 0) / a0


# ------------------------------------------------------------------------------------------------
# decoder: detections -> 64 squares
# ------------------------------------------------------------------------------------------------
def iou_mat(a, b):
    a, b = np.asarray(a, float)[:, None], np.asarray(b, float)[None]
    iw = np.clip(np.minimum(a[..., 2], b[..., 2]) - np.maximum(a[..., 0], b[..., 0]), 0, None)
    ih = np.clip(np.minimum(a[..., 3], b[..., 3]) - np.maximum(a[..., 1], b[..., 1]), 0, None)
    inter = iw * ih
    ua = (a[..., 2] - a[..., 0]) * (a[..., 3] - a[..., 1]) + (b[..., 2] - b[..., 0]) * (b[..., 3] - b[..., 1]) - inter
    return inter / np.maximum(ua, 1e-9)


_TPL = {}


def templates(cam, wh):
    """(64,6,4) rule boxes of every (square, type) for this camera, clipped to the image (W,H) like the training labels."""
    T = np.full((64, 6, 4), np.nan)
    for s in range(64):
        for t in range(1, 7):
            b = piece_box(cam, s % 8, s // 8, t)
            if b is not None:
                T[s, t - 1] = clip_box(b, *wh)[0]
    return T


def decode(cam, wh, boxes, cls, conf, min_iou=0.1):
    """wh = (W,H); boxes (n,4) px xyxy (detector boxes are inside the image, so the templates are clipped the same way),
    cls (n,) 0..11 (YOLO class = class13 - 1), conf (n,). Each detection goes to the square whose rule box for ITS class has the highest IoU (the exact inverse of the label rule);
    per square the most confident detection wins; losers are dropped. Returns (pred13 (64,), score (64,))."""
    pred, score = np.zeros(64, int), np.zeros(64)
    if len(boxes) == 0:
        return pred, score
    T = templates(cam, wh)
    order = np.argsort(-np.asarray(conf))
    for i in order:
        c13 = int(cls[i]) + 1
        t = (c13 - 1) % 6
        tb = T[:, t]
        ok = ~np.isnan(tb[:, 0])
        ious = np.full(64, -1.0)
        ious[ok] = iou_mat(np.asarray(boxes[i])[None], tb[ok])[0]
        s = int(ious.argmax())
        if ious[s] < min_iou or pred[s] != 0:
            continue
        pred[s], score[s] = c13, conf[i]
    return pred, score
