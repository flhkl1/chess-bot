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
for p in (os.path.join(SRC, "pieces"), os.path.join(SRC, "pieces", "real"), os.path.join(SRC, "pieces", "real", "stress"), os.path.join(SRC, "data"), os.path.join(SRC, "board"), os.path.join(SRC, "pieces", "multiset"), os.path.join(SRC, "pieces", "overhead"), os.path.join(SRC, "pieces", "rules")):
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
        if int(cls[i]) > 11:
            continue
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


# ------------------------------------------------------------------------------------------------
# viewing angle (same function as the coordinator's angle_stats.pose, so bins compare directly)
# ------------------------------------------------------------------------------------------------
ELEV_BINS = [(0, 30), (30, 45), (45, 60), (60, 75), (75, 91)]


def view_angles(c, w, h, f=None):
    """elevation (90 = straight down), azimuth offset from oriented corners a1,h1,h8,a8 (px), image size, focal (solved when None)."""
    from geometry import h_from_corners

    c = np.asarray(c, float) - [w / 2, h / 2]
    Hm = h_from_corners(c)
    Hm = Hm / np.linalg.norm(Hm[:, 0])
    h1, h2 = Hm[:, 0], Hm[:, 1]
    if f is None or not np.isfinite(f):
        f2 = []
        den = h1[2] * h2[2]
        if abs(den) > 1e-12:
            f2.append(-(h1[0] * h2[0] + h1[1] * h2[1]) / den)
        den = h1[2] ** 2 - h2[2] ** 2
        if abs(den) > 1e-12:
            f2.append(-(h1[0] ** 2 + h1[1] ** 2 - h2[0] ** 2 - h2[1] ** 2) / den)
        f2 = [x for x in f2 if x > 0]
        f = np.sqrt(np.median(f2)) if f2 else np.nan
        if not np.isfinite(f) or not (0.4 * max(w, h) < f < 3 * max(w, h)):
            f = 0.8 * max(w, h)
    M = np.diag([1 / f, 1 / f, 1]) @ Hm
    lam = (np.linalg.norm(M[:, 0]) + np.linalg.norm(M[:, 1])) / 2
    r1, r2, t = M[:, 0] / lam, M[:, 1] / lam, M[:, 2] / lam
    if t[2] < 0:
        r1, r2, t = -r1, -r2, -t
    R = np.c_[r1, r2, np.cross(r1, r2)]
    rel = -R.T @ t - [4, 4, 0]
    return float(np.degrees(np.arctan2(abs(rel[2]), np.hypot(rel[0], rel[1])))), float(np.degrees(np.arctan2(rel[0], -rel[1])) % 360)


# ------------------------------------------------------------------------------------------------
# more sets (image lists for inference; labels/corners attached where they exist)
# ------------------------------------------------------------------------------------------------
def load_video_all(src):
    """ALL fetched frames of the test videos of one source ('yunker' | 'chessflow'): id, path, fen labels (FEN orientation: a1 unknown), video; `vit` = the stored fully automatic ViT-S record
    (results/pieces/rules/<src>_test.pkl: {A (4,64,8), rolled corners}) or None when no board was found."""
    import glob
    import pickle

    from label_frames import fen_labels

    M = "data/pieces/multiset"
    files = {}
    for d in glob.glob(f"{M}/crops/{src}_test_s*"):
        if os.path.isdir(f"{d}/test"):
            files.update({f[:-4]: f"{d}/test/{f}" for f in os.listdir(f"{d}/test") if f.endswith(".jpg")})
    vit = pickle.load(open(f"results/pieces/rules/{src}_test.pkl", "rb"))
    out = []
    for ln in open(f"{M}/rows/{src}/data/test.jsonl"):
        r = json.loads(ln)
        if r["id"] in files and r["id"] in vit:
            out.append({"id": f"{src}all_{r['id']}", "path": files[r["id"]], "y": fen_labels(r["fen"]), "video": r["video_id"], "src": src, "vit": vit[r["id"]]})
    return out


def load_chessq():
    """50 photos. Each item carries the ViT-S corner sources: verified (30; orientation k_best = optimistic) and auto r2 (+ k_auto of the ViT-S rule)."""
    R = "results/pieces/real/stress"
    meta = load_chessq_meta()
    ver = json.load(open(f"{R}/chessq_corners_final_v2.json"))["verified"]
    auto = json.load(open(f"{R}/chessq_auto_r2.json"))
    from data import order_ccw_visual

    vit = {(r["id"], r["scenario"]): r for r in json.load(open(f"{R}/chessq_multiset_vits_upright_v2b.json"))}
    vit2 = {(r["id"], r["scenario"]): r for r in json.load(open(f"{R}/chessq_multiset_vits_upright_v2r2.json"))}
    out = []
    for pid in sorted(meta):
        it = {"id": f"chessq_{pid}", "path": f"data/pieces/stress/chessq/img/{pid}.jpg", "y": chessq_labels(meta[pid]), "src": "chessq", "set": meta[pid]["chess_set_type"], "corners_ver": None, "corners_auto": None}
        r = vit.get((pid, "verified"))
        if pid in ver and r and r["detected"]:
            it["corners_ver"] = np.roll(order_ccw_visual(np.asarray(ver[pid]["corners"], float)), -r["k_best"], axis=0)
            it["vit_ver"] = np.asarray(r["pred_best"])
        a = auto.get(pid)
        r2 = vit2.get((pid, "auto"))
        if a is not None and r2 and r2["detected"]:
            c = a["corners"] if isinstance(a, dict) else a[0]["corners"]
            it["corners_auto"] = np.roll(order_ccw_visual(np.asarray(c, float)), -r2["k_auto"], axis=0)
            it["vit_auto"] = np.asarray(r2["pred_auto"])
        out.append(it)
    return out


KRIPNER_KINDS = ["first", "last", "m25", "m50", "m75"]


def prepare_kripner():
    """Undistort the Kripner frames (first/last/m25/m50/m75 of every episode) once into WORK/kripner/; returns items with the fixed-camera consensus corners oriented by A1_HINT."""
    from score import A1_HINT, load_calib, oriented

    (m1, m2), hint = load_calib()
    cons = np.asarray(json.load(open("data/kripner_real/consensus.json"))["consensus"], float)
    co = oriented(cons, hint)
    moves = json.load(open("data/kripner_real/meta/moves.json"))["moves"]
    os.makedirs(f"{WORK}/kripner", exist_ok=True)
    out = []
    for ep in sorted(int(e) for e in moves):
        for kind in KRIPNER_KINDS:
            src = f"data/kripner_real/frames/ep{ep:03d}_{kind}.jpg"
            if not os.path.exists(src):
                continue
            dst = f"{WORK}/kripner/ep{ep:03d}_{kind}.jpg"
            im = None
            if not os.path.exists(dst):
                im = cv2.remap(cv2.imread(src), m1, m2, cv2.INTER_LINEAR)
                cv2.imwrite(dst, im, [cv2.IMWRITE_JPEG_QUALITY, 95])
            out.append({"id": f"kripner_{ep}_{kind}", "path": dst, "ep": ep, "kind": kind, "corners": co, "src": "kripner"})
    return out


def train_fit():
    """fit check (trained on): 400 random Yunker + 400 ChessFlow train frames + all samryan18"""
    it = load_video_items("items_cls_train_sam")
    rng = np.random.default_rng(0)
    out = []
    for src, n in (("yunker", 400), ("chessflow", 400), ("samryan", 10**6)):
        c = [x for x in it if x["src"] == src]
        out += [c[i] for i in rng.choice(len(c), min(n, len(c)), replace=False)]
    return out
