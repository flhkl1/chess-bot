"""ChessReD loader + per-square crop export.

Expected layout (check with `python chessred.py inspect data/chessred`):
  data/chessred/annotations.json, data/chessred/images/<game>/<file>.jpg
annotations.json (COCO-like): images[], annotations{pieces[], corners[]}, categories[], splits{...}.
Field names are read defensively, and `inspect` prints what's actually there.

ChessReD's corner labels are named by image position (top_left, ...), not by a1/h1/h8/a8. We recover the
board orientation by trying the 4 rotations and keeping the one under which each piece's labelled square
lands under that piece's bounding box.

  python chessred.py inspect data/chessred
  python chessred.py export data/chessred --out data/crops_chessred --px 32 --up 1.0
"""

import argparse
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "board"))
from crops import square_crops
from geometry import SQUARE_NAMES, apply_h, h_from_corners, rotate_corner_order

# 13 classes used everywhere in this project
CLASSES = ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]
NAME_TO_SYM = {"pawn": "p", "knight": "n", "bishop": "b", "rook": "r", "queen": "q", "king": "k"}


def category_to_class(cat_name):
    n = cat_name.lower().replace("_", "-").replace(" ", "-")
    if "empty" in n:
        return 0
    color = "w" if "white" in n else "b" if "black" in n else None
    for k, s in NAME_TO_SYM.items():
        if k in n and color:
            return CLASSES.index(s.upper() if color == "w" else s)
    raise ValueError(f"unknown category {cat_name}")


class ChessReD:
    def __init__(self, root):
        self.root = root
        self.ann = json.loads(Path(root, "annotations.json").read_text())
        self.images = {im["id"]: im for im in self.ann["images"]}
        cats = {c["id"]: c["name"] for c in self.ann["categories"]}
        self.cat_to_cls = {cid: category_to_class(n) for cid, n in cats.items()}
        A = self.ann["annotations"]
        self.pieces = {}
        for p in A.get("pieces", []):
            self.pieces.setdefault(p["image_id"], []).append(p)
        self.corners = {c["image_id"]: c["corners"] for c in A.get("corners", [])}
        self.splits = self.ann.get("splits", {})

    def image_path(self, iid):
        im = self.images[iid]
        for key in ("path", "file_name"):
            if key in im:
                p = os.path.join(self.root, im[key])
                if os.path.exists(p):
                    return p
                p2 = os.path.join(self.root, "images", im[key])
                if os.path.exists(p2):
                    return p2
        raise FileNotFoundError(f"image {iid}: {im}")

    def labels(self, iid):
        """64-vector of class ids in SQUARE_NAMES order (a1..h8)."""
        y = np.zeros(64, np.int64)
        for p in self.pieces.get(iid, []):
            sq = p["chessboard_position"].lower()
            y[SQUARE_NAMES.index(sq)] = self.cat_to_cls[p["category_id"]]
        return y

    def split_ids(self, name):
        """name like 'train' / 'chessred2k/train'. Returns image ids."""
        node = self.splits
        for k in name.split("/"):
            node = node[k]
        return node["image_ids"] if isinstance(node, dict) and "image_ids" in node else node

    def oriented_corners(self, iid):
        """Corners in a1,h1,h8,a8 order (image px), orientation chosen from piece bboxes."""
        c = self.corners[iid]
        quad = np.array([c[k] for k in ("bottom_left", "bottom_right", "top_right", "top_left")], np.float64)
        pcs = self.pieces.get(iid, [])
        best, best_err = None, np.inf
        for k in range(4):
            cand = rotate_corner_order(quad, k)
            H = h_from_corners(cand)
            if not pcs:
                return cand  # cannot disambiguate; assume a1 bottom-left
            err = 0.0
            for p in pcs:
                sq = SQUARE_NAMES.index(p["chessboard_position"].lower())
                r, f = divmod(sq, 8)
                ctr = apply_h(H, [[f + 0.5, r + 0.5]])[0]
                x, y, w, h = p["bbox"]
                base = np.array([x + w / 2, y + 0.85 * h])  # a piece's base sits near the bottom of its box
                err += np.linalg.norm(ctr - base) / max(w, 1)
            if err < best_err:
                best, best_err = cand, err
        return best


def inspect(root):
    ds = ChessReD(root)
    print(f"images {len(ds.images)}, with pieces {len(ds.pieces)}, with corners {len(ds.corners)}")
    print("categories:", [(c["id"], c["name"], ds.cat_to_cls[c["id"]]) for c in ds.ann["categories"]])

    def walk(node, pre=""):
        if isinstance(node, dict):
            for k, v in node.items():
                if isinstance(v, (dict, list)):
                    n = (
                        len(v["image_ids"])
                        if isinstance(v, dict) and "image_ids" in v
                        else (len(v) if isinstance(v, list) else "")
                    )
                    print(f"  split {pre}{k}: {n}")
                    if isinstance(v, dict) and "image_ids" not in v:
                        walk(v, pre + k + "/")

    walk(ds.splits)
    iid = next(iter(ds.corners))
    print("example image:", ds.images[iid])
    print("example corners:", ds.corners[iid])
    print("example piece:", ds.pieces.get(iid, [None])[0])
    img = cv2.imread(ds.image_path(iid))
    c = ds.oriented_corners(iid)
    for j, p in enumerate(c):
        cv2.circle(img, tuple(int(v) for v in p), 12, (0, 0, 255), -1)
        cv2.putText(img, ["a1", "h1", "h8", "a8"][j], tuple(int(v) + 14 for v in p), 0, 2, (0, 0, 255), 4)
    os.makedirs("results/chessred_inspect", exist_ok=True)
    cv2.imwrite("results/chessred_inspect/example_oriented.jpg", cv2.resize(img, None, fx=0.4, fy=0.4))
    print("wrote results/chessred_inspect/example_oriented.jpg")


def export(root, out, px=32, up=1.0, pad=0.1, max_side=1600):
    """Crops for every image with corner annotations -> memmapped X (N,h,w,3) uint8, y (N,), group (N,) = game."""
    ds = ChessReD(root)
    ids = sorted(ds.corners)
    os.makedirs(out, exist_ok=True)
    hh = int(round((1 + 2 * pad + up) * px))
    ww = int(round((1 + 2 * pad) * px))
    X = np.lib.format.open_memmap(os.path.join(out, "X.npy"), "w+", np.uint8, (len(ids) * 64, hh, ww, 3))
    y = np.zeros(len(ids) * 64, np.int64)
    grp = np.zeros(len(ids) * 64, np.int64)
    img_id = np.zeros(len(ids) * 64, np.int64)
    for n, iid in enumerate(ids):
        img = cv2.imread(ds.image_path(iid))
        s = min(1.0, max_side / max(img.shape[:2]))
        if s < 1:
            img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        H = h_from_corners(ds.oriented_corners(iid) * s)
        c, _ = square_crops(img, H, px_per_sq=px, pad=pad, up=up)
        c = c[:, :hh, :ww]
        X[n * 64 : (n + 1) * 64, : c.shape[1], : c.shape[2]] = c
        y[n * 64 : (n + 1) * 64] = ds.labels(iid)
        grp[n * 64 : (n + 1) * 64] = ds.images[iid].get("game_id", -1)
        img_id[n * 64 : (n + 1) * 64] = iid
        if n % 200 == 0:
            print(f"{n}/{len(ids)}", flush=True)
    X.flush()
    # official ChessReD2K split (game-disjoint: 14 / 3 / 3 games), so numbers compare with the paper
    split_of = {}
    for k in ("train", "val", "test"):
        try:
            for iid in ds.split_ids(f"chessred2k/{k}"):
                split_of[iid] = k
        except KeyError:
            pass
    split = np.array([split_of.get(int(i), "") for i in img_id])
    np.savez(
        os.path.join(out, "meta.npz"), y=y, group=grp, image_id=img_id, split=split, classes=np.array(CLASSES)
    )
    print(f"wrote {len(ids) * 64} crops {hh}x{ww} to {out}; class counts {np.bincount(y, minlength=13)}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["inspect", "export"])
    ap.add_argument("root")
    ap.add_argument("--out", default="data/crops_chessred")
    ap.add_argument("--px", type=int, default=32)
    ap.add_argument("--up", type=float, default=1.0)
    a = ap.parse_args()
    inspect(a.root) if a.cmd == "inspect" else export(a.root, a.out, a.px, a.up)
