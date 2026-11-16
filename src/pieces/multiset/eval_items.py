# ruff: noqa: SIM115
"""Score a per-square model on items [{path, corners a1,h1,h8,a8, y (64), f, video, src, id}] (accepted multi-style test frames, GT = validated labels; or any item list).
Writes <out>.rows.json (per frame: y, pred, elevation) and prints/writes <out>.stats.json: squares %, exact boards %, mean wrong squares, per-class recall, per src, per elevation
bin, per video (mean), each with 95% bootstrap CI over frames.
  python eval_items.py --arch dinos-ft-upright --ckpt <squares.pt> --items items.json --out results/.../name"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
R = os.path.join(HERE, "..", "real", "stress")
sys.path[:0] = [R, os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "board")]
from crop_models import make_net
from data import canonical_quad, canvas_perm, warp_canvas
from infer import decode_board
from pose import focal_elev, nadir_canvas

NAMES = ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]


def run(arch, ckpt, items):
    net = make_net(arch).cuda().eval()
    net.load_state_dict(torch.load(ckpt))
    rows = []
    for it in items:
        im = cv2.imread(it["path"])
        h, w = im.shape[:2]
        c = np.asarray(it["corners"], float)
        q, i = canonical_quad(c)
        x = ((torch.from_numpy(warp_canvas(im, q)).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25).cuda()
        f = it.get("f") or float(max(h, w))
        with torch.autocast("cuda", dtype=torch.float16), torch.no_grad():
            if getattr(net, "needs_nadir", False):
                K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
                o = net(x, torch.from_numpy(nadir_canvas(c, K, q))[None].cuda())
            else:
                o = net(x)
        oc = {k: v.float().cpu().numpy()[0] for k, v in o.items()}
        typ, side, occ, cl = decode_board(oc, canvas_perm(i), "lum")
        pred = np.where(typ == 0, 0, typ + 6 * (side == 1))
        rows.append({"id": it["id"], "video": it.get("video", ""), "src": it.get("src", ""), "y": list(map(int, it["y"])), "pred": pred.tolist(), "elev": focal_elev(c, w, h)[1]})
    return rows


def stats(rows, rng=np.random.default_rng(0)):
    if not rows:
        return None
    Y = np.array([r["y"] for r in rows])
    P = np.array([r["pred"] for r in rows])
    wrong = (Y != P).sum(1)
    B = [rng.integers(0, len(rows), len(rows)) for _ in range(500)]
    ci = lambda v: [float(np.percentile([v[b].mean() for b in B], q)) for q in (2.5, 97.5)]  # noqa: E731
    sq = 100 * (1 - wrong / 64)
    ex = 100.0 * (wrong == 0)
    rec = {NAMES[c]: round(100 * float(((P == c) & (Y == c)).sum() / max((Y == c).sum(), 1)), 1) for c in range(13)}
    return {"n": len(rows), "squares": float(sq.mean()), "squares_ci": ci(sq), "exact": float(ex.mean()), "exact_ci": ci(ex), "mean_wrong": float(wrong.mean()), "mean_wrong_ci": ci(wrong.astype(float)), "recall": rec}


def report(rows):
    out = {"all": stats(rows)}
    for key in sorted({r["src"] for r in rows}):
        out[f"src={key}"] = stats([r for r in rows if r["src"] == key])
    for lo, hi in ((0, 30), (30, 45), (45, 65), (65, 91)):
        s = stats([r for r in rows if lo <= r["elev"] < hi])
        if s:
            out[f"elev {lo}-{hi}"] = s
    vids = {}
    for r in rows:
        vids.setdefault(r["video"], []).append(r)
    pv = [(v, stats(rs)["squares"], stats(rs)["exact"], len(rs)) for v, rs in vids.items() if v]
    if pv:
        out["per_video"] = {"n_videos": len(pv), "squares_mean": float(np.mean([p[1] for p in pv])), "squares_min": float(np.min([p[1] for p in pv])), "exact_mean": float(np.mean([p[2] for p in pv]))}
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--arch", required=True)
    ap.add_argument("--ckpt", required=True)
    ap.add_argument("--items", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rows = run(a.arch, a.ckpt, json.load(open(a.items)))
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    json.dump(rows, open(a.out + ".rows.json", "w"))
    st = report(rows)
    json.dump(st, open(a.out + ".stats.json", "w"), indent=1)
    s = st["all"]
    print(f"{a.out}: n={s['n']} squares {s['squares']:.2f}% ({s['squares_ci'][0]:.2f}-{s['squares_ci'][1]:.2f}) exact {s['exact']:.1f}% mean wrong {s['mean_wrong']:.2f}")
