"""Shared code for the canonical-crop PiecePose experiment (branch yolo-canon-crop).

Two ideas on top of PR #19's detector (src/pieces/yolo/ycommon.py, whose camera model and box rule are reused unchanged):
  1. canonical crop: the detector never sees the whole photo. It sees the axis-aligned box that holds the board and anything
     standing on it (the 64 king-height rule cylinders, grown by a margin). The crop comes from the 4 board corners, which the
     robot always has (calibrated cameras or the board-corner model), so the scale of a piece at the model input is about the
     same for a phone photo, a broadcast crop and a robot camera whose board fills a quarter of the frame.
  2. two keypoints per piece: the centre of the base on the board and the top of the piece. The base point decodes to a
     square (and an offset inside it) through the board homography; base and top from two calibrated cameras give the 3D axis.
     Labels come from the same camera model as the rule boxes: no hand labels.

Conventions (project-wide): corners a1,h1,h8,a8 in px; squares r*8+f; classes 0 empty, 1-6 PNBRQK, 7-12 pnbrqk.
"""
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import ycommon as Y  # noqa: E402

REPO = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
MARGIN = 0.06  # of the longer side of the cylinder hull
KPT_NAMES = ["base", "top"]


def load_manifest(name, repo=REPO):
    return [json.loads(x) for x in open(os.path.join(repo, "dataset", "manifests", f"{name}.jsonl"))]


def canon_box(cam, W, H, margin=MARGIN):
    """(x0, y0, x1, y1) integer crop: bounding box of the 64 king-height rule cylinders, grown by margin, clipped to the image."""
    bs = [Y.piece_box(cam, s % 8, s // 8, 6) for s in range(64)]
    bs = np.array([b for b in bs if b is not None and np.isfinite(b).all()])
    if len(bs) == 0:
        return 0, 0, W, H
    x0, y0, x1, y1 = bs[:, 0].min(), bs[:, 1].min(), bs[:, 2].max(), bs[:, 3].max()
    m = margin * max(x1 - x0, y1 - y0)
    x0, y0 = int(max(0, np.floor(x0 - m))), int(max(0, np.floor(y0 - m)))
    x1, y1 = int(min(W, np.ceil(x1 + m))), int(min(H, np.ceil(y1 + m)))
    if x1 - x0 < 16 or y1 - y0 < 16:
        return 0, 0, W, H
    return x0, y0, x1, y1


def piece_kpts(cam, f, r, typ, dx=0.0, dy=0.0):
    """Image points (2,2) of the base centre and the top of an upright piece of type `typ` (1..6) on square (f, r), offset (dx, dy) squares from the centre."""
    h = Y.HEIGHT[typ]
    p, z = Y.project(cam, np.array([[f + 0.5 + dx, r + 0.5 + dy, 0.0], [f + 0.5 + dx, r + 0.5 + dy, h]]))
    return p, z


def img_to_board(corners):
    """3x3 homography image px -> board coordinates (X = file 0..8, Y = rank 0..8)."""
    return cv2.getPerspectiveTransform(np.asarray(corners, np.float32), Y.OUTER).astype(np.float64)


def to_board(Hib, pts):
    p = np.c_[np.asarray(pts, float).reshape(-1, 2), np.ones(len(np.asarray(pts).reshape(-1, 2)))] @ Hib.T
    return p[:, :2] / p[:, 2:3]


def decode_base(corners, base_xy, cls, conf):
    """Pose decoder: each detection goes to the square that holds its base keypoint; per square the most confident wins.
    Returns (pred13 (64,), score (64,), offset (64,2) in squares from the square centre)."""
    pred, score, off = np.zeros(64, int), np.zeros(64), np.zeros((64, 2))
    if len(base_xy) == 0:
        return pred, score, off
    B = to_board(img_to_board(corners), base_xy)
    for i in np.argsort(-np.asarray(conf)):
        X, Yb = B[i]
        if not (0 <= X < 8 and 0 <= Yb < 8) or int(cls[i]) > 11:
            continue
        s = int(Yb) * 8 + int(X)
        if pred[s] != 0:
            continue
        pred[s], score[s], off[s] = int(cls[i]) + 1, conf[i], (X - int(X) - 0.5, Yb - int(Yb) - 0.5)
    return pred, score, off


def relight(img, rng):
    """A dim, colour-cast, noisy copy of a BGR photo (the nov21 rig: one warm lamp, gain up). Geometry unchanged, so labels stay valid."""
    x = img.astype(np.float32) / 255.0
    x = x ** rng.uniform(1.3, 2.4)  # darker midtones
    if rng.random() < 0.7:  # warm cast
        g = np.array([rng.uniform(0.40, 0.80), rng.uniform(0.72, 0.95), rng.uniform(1.0, 1.15)], np.float32)
    else:  # green / cool cast
        g = np.array([rng.uniform(0.9, 1.15), rng.uniform(0.95, 1.1), rng.uniform(0.6, 0.9)], np.float32)
    x = x * g * rng.uniform(0.8, 1.5)
    x = x + rng.normal(0, rng.uniform(0.008, 0.03), x.shape).astype(np.float32)
    x = np.clip(x, 0, 1)
    if rng.random() < 0.35:
        x = cv2.GaussianBlur(x, (0, 0), rng.uniform(0.6, 1.3))
    out = (x * 255).astype(np.uint8)
    ok, enc = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, int(rng.integers(40, 85))])
    return cv2.imdecode(enc, cv2.IMREAD_COLOR) if ok else out


# ------------------------------------------------------------------------------------------------ local test sets
def test_items(name, repo=REPO):
    """Labelled local test sets from dataset/manifests (images in the repo): video_test (1,906), chessred_test (306), fenit (299), chessq (30), kripner (518)."""
    if name == "video_test":
        rows = [r for r in load_manifest("combined_test", repo) if r.get("store", "repo") == "repo" and r["source"] in ("yunkerchess", "chessflow")]
    elif name == "chessred_test":
        rows = [r for r in load_manifest("chessred2k", repo) if r["split"] == "test"]
    elif name == "chessred_val":
        rows = [r for r in load_manifest("chessred2k", repo) if r["split"] == "val"]
    elif name in ("fenit", "chessq", "kripner"):
        rows = [r for r in load_manifest(name, repo) if r.get("corners") is not None and r.get("labels") is not None]
    else:
        raise KeyError(name)
    out = []
    for r in rows:
        out.append({"id": r["path"], "path": os.path.join(repo, "dataset", r["path"]), "corners": np.asarray(r["corners"], float), "y": np.asarray(r["labels"], int), "f": r.get("f"), "src": r["source"], "elev": r.get("elev"), "group": r.get("group")})
    return out
