"""Do simulated occlusions line up with where the real model errs? Real photos with known FEN and estimated camera position
(Fenit gt corners; held-out video frames), simulated with king = 1.7 squares (a tournament-like set; the photos' real sets vary).
Run from the chess-bot-pieces worktree root (data/ lives there): python <this> OUT.json [n_video]"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from fit import in_frame, prism
from geom import CELL, K, Cam, cam_from_corners
from render import build_scene, occlusion

KING = 1.7 * CELL


def fit_K(cam, top):
    pts = prism(top)
    for s in np.linspace(1.3, 0.15, 60):          # shrink focal until the board fits
        Ks = K.copy()
        Ks[0, 0] = Ks[1, 1] = K[0, 0] * s
        import geom
        old = geom.K
        geom.K = Ks
        try:
            p, z = cam.proj(pts, Ks)
        finally:
            geom.K = old
        if (z > 10).all() and (p[:, 0] > 0).all() and (p[:, 0] < 1280).all() and (p[:, 1] > 0).all() and (p[:, 1] < 720).all():
            return Ks
    return None


def one(y, pred, cam):
    pieces = []
    for i, v in enumerate(y):
        if v > 0:
            pieces.append(("PNBRQK"[(v - 1) % 6] if v <= 6 else "pnbrqk"[(v - 7) % 6], i % 8, i // 8))
    items = build_scene(pieces, KING)
    Ks = fit_K(cam, KING)
    if Ks is None:
        return []
    occ = occlusion(items, cam, Ks)
    out = []
    for o in occ:
        i = o["r"] * 8 + o["f"]
        out.append(dict(vis=o["vis"], head=o["head"], base=o["base"], wrong=int(pred[i] != y[i]), t=int(y[i])))
    return out


if __name__ == "__main__":
    out, nv = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 300
    rows = []
    gt = json.load(open("data/pieces/stress/fenit/gt_all.json"))["gt"]
    for r in json.load(open("results/pieces/real/stress/fenit/fenit_all_multiset_vits_upright.json")):
        g = gt[r["id"]]
        cam = cam_from_corners(g["corners"], g["W"], g["H"], g.get("f") or 0.8 * max(g["W"], g["H"]))
        for q in one(r["y"], r["pred"], cam):
            rows.append(dict(set="Fenit", photo=r["id"], elev=r["elev"], **q))
    items = {it["id"]: it for it in json.load(open("data/pieces/multiset/items_test.json"))}
    vr = json.load(open("results/pieces/multiset/eval/multiset_vits_upright/video_test.rows.json"))
    rng = np.random.default_rng(0)
    for r in [vr[i] for i in rng.choice(len(vr), min(nv, len(vr)), replace=False)]:
        it = items[r["id"]]
        from PIL import Image
        w, h = Image.open(it["path"]).size
        cam = cam_from_corners(it["corners"], w, h, it.get("f") or 0.8 * max(w, h))
        for q in one(r["y"], r["pred"], cam):
            rows.append(dict(set="video", photo=r["id"], elev=r["elev"], **q))
    json.dump(rows, open(out, "w"))
    print(len(rows))
