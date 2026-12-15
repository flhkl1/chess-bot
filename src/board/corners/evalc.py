"""Scoring and running the board-corner model on whole images (no augmentation).

run(model, img_bgr) -> corners (n, 3): x, y, score in the image's pixels.
score(model, items) -> precision, recall, F1 and the error of the matched corners, at TOL px:
  a detection within TOL of a visible corner is a hit (each corner matched once); a detection within TOL of an ignored corner, or (for
  sources in data.OFFBOARD_IGNORE) more than a square outside the board, counts for nothing; any other detection is a false one.
  Corners with no contrast around them are ignored, as in training (data.split_flat).
"""
import collections

import cv2
import numpy as np
import torch

import data as D
from model import decode

TOL = 3.0


@torch.no_grad()
def run(model, img, dev="cuda", thr=0.3):
    h, w = img.shape[:2]
    H, W = (h + 31) // 32 * 32, (w + 31) // 32 * 32
    pad = np.zeros((H, W, 3), np.uint8)
    pad[:h, :w] = img
    x = torch.from_numpy(pad[:, :, ::-1].transpose(2, 0, 1).copy()).float().div(255.0)[None].to(dev)
    with torch.autocast("cuda", dtype=torch.float16, enabled=str(dev).startswith("cuda")):      # half precision on a GPU only
        lh, lo = model(x)
    c = decode(lh[0].float(), lo[0].float(), thr=thr).cpu().numpy()
    return c[(c[:, 0] < w) & (c[:, 1] < h)]


def match(det, pos, ign, region=None, tol=TOL):
    """Returns hits (list of (det index, pos index, error)), the number of false detections, the number of missed corners."""
    pos, ign = np.asarray(pos, float).reshape(-1, 2), np.asarray(ign, float).reshape(-1, 2)
    used, hits, false = set(), [], 0
    order = np.argsort(-det[:, 2]) if len(det) else []
    for i in order:
        p = det[i, :2]
        if len(pos):
            d = np.linalg.norm(pos - p, axis=1)
            d[list(used)] = 1e9
            j = int(np.argmin(d))
            if d[j] <= tol:
                used.add(j)
                hits.append((int(i), j, float(d[j])))
                continue
        if len(ign) and np.linalg.norm(ign - p, axis=1).min() <= tol:
            continue
        if region is not None and region[min(int(p[1]), region.shape[0] - 1), min(int(p[0]), region.shape[1] - 1)]:
            continue
        false += 1
    return hits, false, len(pos) - len(used)


def score(model, items, dev="cuda", tol=TOL, thr=0.3, by=None, detect=None):
    """detect(img) -> (n, 3) replaces the model (e.g. the classical detector), scored the same way."""
    tot = collections.defaultdict(lambda: [0, 0, 0, []])
    for it in items:
        img = cv2.imread(it["img"])
        pos, ign = D.split_flat(img, it["pos"], it["ign"], it.get("all", it["pos"]))
        region = None
        if it.get("src") in D.OFFBOARD_IGNORE and it.get("quad"):
            q = np.asarray(it["quad"], float)
            q = q.mean(0) + (q - q.mean(0)) * 1.25
            region = D._poly_mask(img.shape[0], img.shape[1], [q]) == 0
        det = detect(img) if detect else run(model, img, dev, thr)
        hits, false, miss = match(det, pos, ign, region, tol)
        for key in ("all", it.get(by) if by else None):
            if key is None:
                continue
            t = tot[key]
            t[0] += len(hits)
            t[1] += false
            t[2] += miss
            t[3] += [e for _, _, e in hits]
    out = {}
    for key, (tp, fp, fn, err) in tot.items():
        p, r = tp / max(tp + fp, 1), tp / max(tp + fn, 1)
        out[key] = {"precision": round(p, 4), "recall": round(r, 4), "f1": round(2 * p * r / max(p + r, 1e-9), 4), "n_corners": tp + fn, "false": fp,
                    "err_median_px": round(float(np.median(err)), 3) if err else None, "err_p90_px": round(float(np.percentile(err, 90)), 3) if err else None}
    return out if by else out["all"]
