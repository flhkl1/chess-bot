# ruff: noqa: SIM115
"""Step 1 of the probe pipeline (issue #21): run the overhead model (multiset DINOv2 ViT-S, upright crops) ONCE on every evaluation photo and store its raw outputs per square
(logits of the 7 types, the occupancy logit, the luminance head, the 8-d colour embedding), in chess square order (r*8+f), with the ground-truth labels and the camera elevation. Everything else
(calibration, uncertainty, probing, fusion) is numpy on this file, so it needs no GPU.
Sets (corners = ground truth, orientation known): vid_val / vid_test (items_cls_val / items_test: held-out YunkerChess+ChessFlow frames), reds_val / reds_test (ChessReD2K),
fenit (299 photos, gt_all.json).
  dibs submit --cpus 4 --mem 8G --vram 3G --time 20m -- python src/pieces/probe/extract.py --out results/pieces/probe/raw.pkl"""
import argparse
import json
import os
import pickle
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
P = os.path.join(HERE, "..")
sys.path[:0] = [os.path.join(P, "real", "stress"), os.path.join(P, "real"), P, os.path.join(P, ".."), os.path.join(P, "..", "board"), os.path.join(P, "..", "data")]
from crop_models import make_net
from data import canonical_quad, canvas_perm, warp_canvas
from pose import focal_elev, nadir_canvas

CKPT = "/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/results/pieces/multiset/cls/vits_upright/squares.pt"


def items_video(name):
    return [dict(id=it["id"], set=f"vid_{name}", path=it["path"], corners=it["corners"], y=it["y"], f=it.get("f"), video=it.get("video", "")) for it in json.load(open(f"data/pieces/multiset/{'items_test' if name == 'test' else 'items_cls_val'}.json"))]


def items_reds():
    from data_real import CACHE, RealIndex

    idx = RealIndex()
    out = []
    for sp in ("val", "test"):
        for iid in idx.split(sp):
            im = idx.ds.images[iid]
            out.append(dict(id=f"reds{iid}", set=f"reds_{sp}", path=f"{CACHE}/{iid}.jpg", corners=idx.corners[iid].tolist(), y=idx.labels[iid].tolist(), f=idx.K(iid)[0, 0], video=f"g{im['game_id']}", move=im["move_id"], cam=im["camera"]))
    return out


def items_fenit():
    D = "data/pieces/stress/fenit"
    G = json.load(open(f"{D}/gt_all.json"))["gt"]
    return [dict(id=f"fenit_{k}", set="fenit", path=f"{D}/img/{k}.jpg", corners=g["corners"], y=g["y"], f=g["f"], video="fenit") for k, g in sorted(G.items())]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--ckpt", default=CKPT)
    ap.add_argument("--arch", default="dinos-ft-upright")
    ap.add_argument("--sets", default="vid_val,vid_test,reds_val,reds_test,fenit")
    a = ap.parse_args()
    items = items_video("val") + items_video("test") + items_reds() + items_fenit()
    items = [it for it in items if it["set"] in a.sets.split(",")]
    net = make_net(a.arch).cuda().eval()
    net.load_state_dict(torch.load(a.ckpt))
    rows = []
    for n, it in enumerate(items):
        im = cv2.imread(it["path"])
        h, w = im.shape[:2]
        c = np.asarray(it["corners"], float)
        q, i = canonical_quad(c)
        x = ((torch.from_numpy(warp_canvas(im, q)).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25).cuda()
        f = it.get("f") or float(max(h, w))
        K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        with torch.autocast("cuda", dtype=torch.float16), torch.no_grad():
            o = net(x, torch.from_numpy(nadir_canvas(c, K, q))[None].cuda()) if getattr(net, "needs_nadir", False) else net(x)
        perm = canvas_perm(i)
        r = {k: it[k] for k in ("id", "set", "video", "move", "cam") if k in it}
        r["y"] = np.asarray(it["y"], np.int8)
        r["elev"] = float(focal_elev(c, w, h)[1])
        for k in ("type", "occ", "lum", "emb"):
            v = o[k].float().cpu().numpy()[0]
            z = np.zeros_like(v)
            z[perm] = v
            r[k] = z.astype(np.float32)
        rows.append(r)
        if n % 200 == 0:
            print(n, len(items), flush=True)
    pickle.dump(rows, open(a.out, "wb"))
    print("saved", len(rows), a.out)


if __name__ == "__main__":
    main()
