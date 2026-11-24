"""For every item read the board in all 4 corner rotations (rotation k = corners rolled by k, k=0 is the true a1) and dump, per rotation, the
13-class logits (64,13) and the mean gray of each square sampled from the image (64,), so orientation.py can fit/measure the orientation term
(a1-dark parity + layout evidence) against the known truth.
  python orient_dump.py --arch dinov2_b --ckpt squares13.pt --items items.json --out out/name"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import torch

sys.path.insert(0, os.path.dirname(__file__))
import baseline_dump as bd
from pose import focal_elev
from train13 import Net13


def square_gray(im, corners, half=0.2, n=5):
    """mean gray at each square (index r*8+f in the frame where corners = a1,h1,h8,a8), sampled on an n x n grid of half-width `half` squares."""
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [8, 0], [8, 8], [0, 8]]), np.float32(corners))
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY).astype(np.float32)
    off = np.linspace(-half, half, n)
    out = np.zeros(64, np.float32)
    for k in range(64):
        f, r = k % 8, k // 8
        pts = np.array([[[f + 0.5 + dx, r + 0.5 + dy] for dy in off for dx in off]], np.float32)
        p = cv2.perspectiveTransform(pts, H)[0]
        x = np.clip(p[:, 0].round().astype(int), 0, g.shape[1] - 1)
        y = np.clip(p[:, 1].round().astype(int), 0, g.shape[0] - 1)
        out[k] = g[y, x].mean()
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    for a in ("arch", "ckpt", "items", "out"):
        ap.add_argument("--" + a, required=True)
    a = ap.parse_args()
    items = json.load(open(a.items))
    net = Net13(a.arch, pretrained=False).cuda().eval()
    net.load_state_dict({k: v.float() if v.is_floating_point() else v for k, v in torch.load(a.ckpt, map_location="cpu").items()})
    LG, GR, meta = [], [], []
    for n, it in enumerate(items):
        im = cv2.imread(it["path"])
        h, w = im.shape[:2]
        c = np.asarray(it["corners"], float)
        f = it.get("f") or focal_elev(c, w, h)[0]
        K = np.array(it["K"]) if it.get("K") else np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        lg, gr = [], []
        for k in range(4):
            ck = np.roll(c, -k, 0)
            o, _ = bd.read(net, im, ck, K)
            lg.append(o["logits"])
            gr.append(square_gray(im, ck))
        LG.append(np.stack(lg))
        GR.append(np.stack(gr))
        meta.append({"id": it["id"], "src": it.get("src", ""), "video": it.get("video", ""), "y": it["y"]})
        if n % 100 == 0:
            print(n, len(items), flush=True)
    np.savez_compressed(a.out + ".npz", logits=np.stack(LG), gray=np.stack(GR))
    json.dump(meta, open(a.out + ".meta.json", "w"))
