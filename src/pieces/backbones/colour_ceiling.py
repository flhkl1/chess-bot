# ruff: noqa: SIM115
"""Colour ceiling on Fenit (cb-58): how many exact boards would a perfect BOARD-LEVEL side decision give? Rules, same net outputs and same type/occupancy for all:
  lum    : 2-means on the piece embeddings, the lighter cluster (mean predicted luminance) is White (what every table here uses)
  start  : same clusters, the cluster nearer rank 1 is White (what the robot's known start layout gives)
  oracle : same clusters, the better of the two assignments per board (ceiling of ANY board-level cluster-to-side rule)
  persq  : per-square logistic on (embedding, luminance), 5-fold grouped by photo cluster, trained ON Fenit labels (optimistic bound: how separable colour is in the embedding)
  python colour_ceiling.py --arch bb:dinov2_l --ckpt X --tag dinov2_l_comb   (cwd = data checkout chess-bot-pieces; GPU)"""
import argparse
import json
import os
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
S = os.path.join(HERE, "..", "real", "stress")
sys.path[:0] = [S, os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "board")]
from crop_models import make_net
from data import canonical_quad, canvas_perm, warp_canvas
from infer import decode_board
from pose import nadir_canvas

ap = argparse.ArgumentParser()
ap.add_argument("--arch", required=True)
ap.add_argument("--ckpt", required=True)
ap.add_argument("--tag", required=True)
a = ap.parse_args()
D = "data/pieces/stress/fenit"
G = json.load(open(f"{D}/gt_all.json"))["gt"]
net = make_net(a.arch).cuda().eval()
net.load_state_dict(torch.load(a.ckpt))
R = []
for st, g in sorted(G.items()):
    im = cv2.imread(f"{D}/img/{st}.jpg")
    c = np.array(g["corners"])
    q, i = canonical_quad(c)
    x = ((torch.from_numpy(warp_canvas(im, q)).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25).cuda()
    with torch.autocast("cuda", dtype=torch.float16), torch.no_grad():
        K = np.array([[g["f"], 0, g["W"] / 2], [0, g["f"], g["H"] / 2], [0, 0, 1.0]])
        o = net(x, torch.from_numpy(nadir_canvas(c, K, q))[None].cuda()) if getattr(net, "needs_nadir", False) else net(x)
    oc = {k: v.float().cpu().numpy()[0] for k, v in o.items()}
    perm = canvas_perm(i)
    typ, s_lum, occ, cl = decode_board(oc, perm, "lum")
    _, s_start, _, _ = decode_board(oc, perm, "start")
    emb = np.zeros((64, oc["emb"].shape[1]))
    lum = np.zeros(64)
    emb[perm], lum[perm] = oc["emb"], oc["lum"]
    R.append({"id": st, "elev": g["elev"], "y": np.array(g["y"]), "typ": typ, "lum": s_lum, "start": s_start, "cl": cl, "emb": emb, "l": lum})


def pred(typ, side):
    return np.where(typ == 0, 0, typ + 6 * (side == 1))


for r in R:
    r["p_lum"], r["p_start"] = pred(r["typ"], r["lum"]), pred(r["typ"], r["start"])
    cl = r["cl"]
    c0 = pred(r["typ"], np.where(cl < 0, -1, cl))
    c1 = pred(r["typ"], np.where(cl < 0, -1, 1 - cl))
    r["p_oracle"] = c0 if (c0 == r["y"]).sum() >= (c1 == r["y"]).sum() else c1
# per-square logistic, grouped folds (photos whose labels differ in <= 6 squares share a group)
def fit_logistic(X, t, l2=1e-2):
    """binary logistic regression by LBFGS (features standardised inside); returns predict(X) -> 0/1"""
    mu, sd = X.mean(0), X.std(0) + 1e-6
    Xt = torch.tensor((X - mu) / sd, dtype=torch.float32)
    tt = torch.tensor(t, dtype=torch.float32)
    w = torch.zeros(Xt.shape[1], requires_grad=True)
    b = torch.zeros(1, requires_grad=True)
    opt = torch.optim.LBFGS([w, b], max_iter=200)

    def closure():
        opt.zero_grad()
        loss = torch.nn.functional.binary_cross_entropy_with_logits(Xt @ w + b, tt) + l2 * (w**2).sum()
        loss.backward()
        return loss

    opt.step(closure)
    return lambda Z: ((torch.tensor((Z - mu) / sd, dtype=torch.float32) @ w + b) > 0).int().numpy()


Y = np.array([r["y"] for r in R])
par = list(range(len(R)))
find = lambda i: i if par[i] == i else find(par[i])  # noqa: E731
for i in range(len(R)):
    for j in range(i + 1, len(R)):
        if (Y[i] != Y[j]).sum() <= 6:
            par[find(i)] = find(j)
grp = np.array([find(i) for i in range(len(R))])
ug = np.unique(grp)
fold = {g_: k % 5 for k, g_ in enumerate(np.random.default_rng(0).permutation(ug))}
F = np.array([fold[g_] for g_ in grp])
for k in range(5):
    tr = [r for r, f in zip(R, F) if f != k]
    X = np.concatenate([np.c_[r["emb"][r["y"] > 0], r["l"][r["y"] > 0]] for r in tr])
    t = np.concatenate([(r["y"][r["y"] > 0] > 6).astype(int) for r in tr])
    clf = fit_logistic(X, t)
    for r, f in zip(R, F):
        if f == k:
            m = r["typ"] > 0
            side = np.where(m, clf(np.c_[r["emb"], r["l"]]), -1)
            r["p_persq"] = pred(r["typ"], side)
rules = ["p_lum", "p_start", "p_oracle", "p_persq"]
cls = {}
for i in range(len(R)):
    cls.setdefault(find(i), []).append(i)
cls = [np.array(v) for v in cls.values()]
rng = np.random.default_rng(1)
B = [np.concatenate([cls[k] for k in rng.integers(0, len(cls), len(cls))]) for _ in range(3000)]
ex = {k: np.array([(r[k] == r["y"]).all() for r in R], float) * 100 for k in rules}
sq = {k: np.array([(r[k] == r["y"]).mean() for r in R]) * 100 for k in rules}
band = np.array([45 <= r["elev"] < 60 for r in R])
out = {"n": len(R), "n_clusters": len(cls)}
for k in rules:
    d = {"exact": float(ex[k].mean()), "squares": float(sq[k].mean()), "exact_45_60": float(ex[k][band].mean())}
    if k != "p_lum":
        v = ex[k] - ex["p_lum"]
        bs = [v[b].mean() for b in B]
        d["exact_gain_vs_lum"] = [float(v.mean()), *[float(x) for x in np.percentile(bs, [2.5, 97.5])]]
    out[k[2:]] = d
# cluster purity: do the 2-means clusters follow colour at all?
pur = []
for r in R:
    m = r["y"] > 0
    if m.sum() > 1 and (r["cl"][m] >= 0).all():
        w = (r["y"][m] > 6).astype(int)
        a_ = (r["cl"][m] == w).mean()
        pur.append(max(a_, 1 - a_))
out["cluster_purity_mean"] = float(np.mean(pur))
out["boards_cluster_purity_below_0.95"] = int(sum(p < 0.95 for p in pur))
os.makedirs("results/pieces/backbones", exist_ok=True)
json.dump(out, open(f"results/pieces/backbones/colour_ceiling_{a.tag}.json", "w"), indent=1)
print(json.dumps(out, indent=1))
