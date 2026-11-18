# ruff: noqa: SIM115
"""Part 2 (issue #7), step 1: fully automatic per-frame square probabilities for held-out (test) or calibration (train videos subset) YunkerChess/ChessFlow frames.
Per frame: round-2 BoardNet + lattice refinement (the candidate with most inliers; no FEN, no orientation prior), rectify, run the multiset ViT-S (upright crops, focal length from the
corners), and store for each of the 4 rotations of the board (which corner is a1; chosen later from the known position at t) the 64x8 array [P(empty), P(P..K) (7 types incl. empty),
lum] in chess square order.  Frames without a refined candidate are stored as None (counted as failures downstream).
  python frame_probs.py --src yunker --split test --out results/pieces/rules/yunker_test.npz [--videos file.json] [--threads 4]"""
import argparse
import glob
import json
import os
import pickle
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "real", "stress"), os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "board")]
from crop_models import make_net
from data import canonical_quad, canvas_perm, order_ccw_visual, warp_canvas
from models import BoardNet
from multiscale_detect import candidates as _cand
from pose import focal_elev, nadir_canvas
from refine import quad_ok, refine

GPU = threading.Lock()


def candidates(*a, **k):
    with GPU:
        return _cand(*a, **k)


def auto_corners(im, net):
    best, bn = None, -1
    for c, _ in candidates(net, im):
        if not quad_ok(c, im.shape):
            continue
        q, info = refine(im, c)
        if info.get("accepted") and info["inliers"] > bn:
            best, bn = q, info["inliers"]
    return best


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", required=True)
    ap.add_argument("--split", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--videos", default=None, help="json list of video ids (calibration subset of train)")
    ap.add_argument("--board", default="results/pieces/multiset/board_r2/board_last.pt")
    ap.add_argument("--arch", default="dinos-ft-upright")
    ap.add_argument("--ckpt", default="results/pieces/multiset/cls/vits_upright/squares.pt")
    ap.add_argument("--threads", type=int, default=4)
    a = ap.parse_args()
    M = "data/pieces/multiset"
    rows = [json.loads(ln) for ln in open(f"{M}/rows/{a.src}/data/{a.split}.jsonl")]
    files = {}
    for d in glob.glob(f"{M}/crops/{a.src}_{a.split}_s*"):
        if os.path.isdir(f"{d}/{a.split}"):
            for f in os.listdir(f"{d}/{a.split}"):
                if f.endswith(".jpg"):
                    files[f[:-4]] = f"{d}/{a.split}/{f}"
    keep = set(json.load(open(a.videos))) if a.videos else None
    rows = [r for r in rows if r["id"] in files and (keep is None or r["video_id"] in keep)]
    bn = BoardNet().cuda().eval()
    bn.load_state_dict(torch.load(a.board))
    net = make_net(a.arch).cuda().eval()
    net.load_state_dict(torch.load(a.ckpt))
    out = pickle.load(open(a.out, "rb")) if os.path.exists(a.out) else {}
    rows = [r for r in rows if r["id"] not in out]
    t0 = time.time()

    def work(r):
        im = cv2.imread(files[r["id"]])
        q = auto_corners(im, bn)
        if q is None:
            return r["id"], None
        rl = order_ccw_visual(np.asarray(q, float))
        qq, i0 = canonical_quad(rl)
        h, w = im.shape[:2]
        x = ((torch.from_numpy(warp_canvas(im, qq)).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25).cuda()
        fl = focal_elev(rl, w, h)[0]
        Kf = np.array([[fl, 0, w / 2], [0, fl, h / 2], [0, 0, 1.0]])
        with GPU, torch.autocast("cuda", dtype=torch.float16), torch.no_grad():
            o = net(x, torch.from_numpy(nadir_canvas(rl, Kf, qq))[None].cuda())
        pr = torch.softmax(o["type"].float(), -1)[0].cpu().numpy()
        lum = o["lum"].float()[0].cpu().numpy()
        arr = np.zeros((4, 64, 8), np.float16)
        for k in range(4):
            _, ik = canonical_quad(np.roll(rl, -k, axis=0))
            perm = canvas_perm(ik)
            arr[k][perm, :7] = pr
            arr[k][perm, 7] = lum
        return r["id"], {"A": arr, "rolled": rl}

    with ThreadPoolExecutor(a.threads) as ex:
        for n, (i, v) in enumerate(ex.map(work, rows)):
            out[i] = v
            if n % 100 == 0:
                pickle.dump(out, open(a.out, "wb"))
                print(n, len(rows), f"{time.time() - t0:.0f}s", flush=True)
    pickle.dump(out, open(a.out, "wb"))
    print("done", len(out), "no board:", sum(v is None for v in out.values()))
