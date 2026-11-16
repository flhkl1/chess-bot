# ruff: noqa: SIM115
"""Part 1, step 2: per-square class probabilities of Kripner's overhead frames for one classifier, on corners from corners.py oriented with the fixed-camera prior.
For every episode in the set and frame kind in {first,last,m25,m50,m75} and corner source in {median (episode median image), frame (that frame's own detection)}: undistort, rectify
with the oriented corners (a1 = the detected corner nearest to A1_HINT=(1280,0) of the raw view mapped through the undistortion), run the per-square model, store the 7-way type
probabilities (empty, P, N, B, R, Q, K; chess square order r*8+f, rank 1 first) and the luminance head.   python score.py --arch dinos-ft-upright --ckpt X --tag multiset"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "real", "stress"), os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "board")]
from crop_models import make_net
from data import canonical_quad, canvas_perm, order_ccw_visual, warp_canvas
from pose import focal_elev, nadir_canvas

A1_HINT = (1280.0, 0.0)


def load_calib(path="results/kripner_calib/overhead.json"):
    cal = json.load(open(path))
    K, D, newK, size = np.array(cal["K"]), np.array(cal["dist"]), np.array(cal["newK"]), tuple(cal["image_size"])
    maps = cv2.initUndistortRectifyMap(K, D, None, newK, size, cv2.CV_32FC1)
    hint = cv2.undistortPoints(np.array([[A1_HINT]], np.float32), K, D, P=newK).reshape(2)
    return maps, hint


def oriented(c, hint):
    """corners (any order) -> (a1,h1,h8,a8) with a1 = nearest to the hint, winding from order_ccw_visual (unmirrored board)"""
    rl = order_ccw_visual(np.asarray(c, float))
    k = int(np.argmin(np.linalg.norm(rl - hint, axis=1)))
    return np.roll(rl, -k, axis=0)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--arch", required=True)
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--corners", default="data/kripner_real/corners_raw.json")
    ap.add_argument("--frames", default="data/kripner_real/frames")
    ap.add_argument("--kinds", default="first,last,m25,m50,m75")
    a = ap.parse_args()
    (m1, m2), hint = load_calib()
    raw = json.load(open(a.corners))
    net = make_net(a.arch).cuda().eval()
    net.load_state_dict(torch.load(a.ckpt))
    cons = json.load(open("data/kripner_real/consensus.json"))["consensus"]  # fixed-camera consensus (median over episodes of the oriented median-image detections)
    eps = sorted({int(k[2:5]) for k in raw})
    out = {}
    for ep in eps:
        med = raw.get(f"ep{ep:03d}_median", {}).get("corners")
        for kind in a.kinds.split(","):
            f = f"{a.frames}/ep{ep:03d}_{kind}.jpg"
            if not os.path.exists(f):
                continue
            im = cv2.remap(cv2.imread(f), m1, m2, cv2.INTER_LINEAR)
            h, w = im.shape[:2]
            own = raw.get(f"ep{ep:03d}_{kind}", {}).get("corners")
            for src, c in (("median", med), ("frame", own), ("cons", cons)):
                if c is None:
                    continue
                co = oriented(c, hint)
                q, i = canonical_quad(co)
                x = ((torch.from_numpy(warp_canvas(im, q)).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25).cuda()
                with torch.autocast("cuda", dtype=torch.float16), torch.no_grad():
                    if getattr(net, "needs_nadir", False):
                        fl = focal_elev(co, w, h)[0]
                        Kf = np.array([[fl, 0, w / 2], [0, fl, h / 2], [0, 0, 1.0]])
                        o = net(x, torch.from_numpy(nadir_canvas(co, Kf, q))[None].cuda())
                    else:
                        o = net(x)
                pr = torch.softmax(o["type"].float(), -1)[0].cpu().numpy()
                lum = o["lum"].float()[0].cpu().numpy()
                perm = canvas_perm(i)
                P = np.zeros((64, 7), np.float32)
                Lm = np.zeros(64, np.float32)
                P[perm], Lm[perm] = pr, lum
                out[f"{ep}_{kind}_{src}"] = np.concatenate([P, Lm[:, None]], 1)
    os.makedirs("results/pieces/overhead", exist_ok=True)
    np.savez_compressed(f"results/pieces/overhead/probs_{a.tag}.npz", **out)
    print(a.tag, "stored", len(out))
