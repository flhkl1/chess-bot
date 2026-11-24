"""Colour v2 (learned board context): a small set transformer over the occupied squares of ONE board decides which pieces are white, from RELATIVE
evidence only: each piece's Lab colour (median of two small disks on the piece, colour_v1.descriptors), its type (colour-agnostic) and its square.
The network never sees the absolute colours of a training set: during training every board's two sides are RECOLOURED independently on the real
descriptors (random lightness shift/scale, hue rotation, chroma scale per side, plus a global brightness / colour cast / noise), keeping the user's
convention that WHITE is the lighter side (so 'lighter' is the label rule, hue is free). Trained on real boards only (descriptors of real photos).

  extract : python colour_v2.py extract --items items.json --out feats.npz [--pred EVAL13_BASE --calib calib.json]   (GT occupancy/type, or the reader's)
  train   : python colour_v2.py train --feats train.npz --val val.npz --out model.pt
  eval    : python colour_v2.py eval  --feats f.npz --model model.pt
Features file: arrays concatenated over boards with `board` index: desc (n,3), typ (n,) 1..6, sq (n,) 0..63, white (n,) (-1 unknown), src per board."""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))


def extract(items_path, out, pred=None, calib=None):
    import cv2

    import calibrate as C
    import colour_v1 as CV

    items = json.load(open(items_path))
    P13 = None
    if pred:
        meta = json.load(open(pred + ".meta.json"))
        idx = {m["id"]: i for i, m in enumerate(meta)}
        c = json.load(open(calib))["T_plus_class_bias"]
        P13 = C.apply(np.load(pred + ".npz")["logits"], c["T"], np.array(c["bias"]))
    D, T, S, W, B, srcs, ids = [], [], [], [], [], [], []
    for bi, it in enumerate(items):
        y = np.array(it["y"])
        if P13 is not None:
            if it["id"] not in idx:
                continue
            P = P13[idx[it["id"]]]
            Pt = np.stack([P[:, 0]] + [P[:, t] + P[:, t + 6] for t in range(1, 7)], 1)
            typ = Pt.argmax(1)
            occ = np.where(typ > 0)[0]
            typ = typ[occ]
        else:
            occ = np.where(y > 0)[0]
            typ = np.where(y[occ] <= 6, y[occ], y[occ] - 6)
        if len(occ) == 0:
            continue
        im = cv2.imread(it["path"])
        if im is None:
            continue
        d = CV.descriptors(im, np.array(it["corners"]), occ)
        D.append(d)
        T.append(typ)
        S.append(occ)
        W.append(np.where(y[occ] < 0, -1, (y[occ] <= 6).astype(int)))
        B.append(np.full(len(occ), len(srcs)))
        srcs.append(it.get("src", ""))
        ids.append(it["id"])
    np.savez_compressed(out, desc=np.concatenate(D), typ=np.concatenate(T), sq=np.concatenate(S), white=np.concatenate(W), board=np.concatenate(B), src=np.array(srcs), ids=np.array(ids))
    print("boards", len(srcs), "pieces", sum(len(x) for x in D))


# ---------------------------------------------------------------------------------------------------------------- model
def make_model(d=64, layers=3, heads=4):
    import torch.nn as nn
    import torch

    class Net(nn.Module):
        def __init__(self):
            super().__init__()
            self.inp = nn.Linear(3 + 6 + 2 + 1, d)
            enc = nn.TransformerEncoderLayer(d, heads, 4 * d, dropout=0.1, batch_first=True)
            self.enc = nn.TransformerEncoder(enc, layers)
            self.out = nn.Linear(d, 1)

        def forward(self, x, pad):  # x (B,n,12), pad (B,n) True = padding
            h = self.enc(self.inp(x), src_key_padding_mask=pad)
            return self.out(h).squeeze(-1)
    return Net()


def tokens(desc, typ, sq, global_stats=True):
    """desc (n,3) Lab -> (n,12): board-normalised Lab (subtract the board's median, divide by 25), L* rank within the board, type one-hot, file/rank."""
    d = np.nan_to_num(desc, nan=0.0)
    med = np.median(d, 0)
    x = (d - med) / 25.0
    rankL = (np.argsort(np.argsort(d[:, 0])) / max(len(d) - 1, 1))[:, None]
    oh = np.eye(7)[typ][:, 1:]
    pos = np.stack([(sq % 8) / 7.0, (sq // 8) / 7.0], 1)
    return np.concatenate([x, oh, pos, rankL], 1).astype(np.float32)


def recolour(desc, white, rng):
    """Independent random recolouring of the two sides on real Lab descriptors; white stays the lighter side on average (user convention)."""
    d = desc.copy()
    out = d.copy()
    for side in (True, False):
        m = white == side
        if not m.any():
            continue
        L, a, b = d[m, 0], d[m, 1], d[m, 2]
        th = rng.uniform(0, 2 * np.pi)
        cs = rng.uniform(0.3, 2.0)
        ca, sa = np.cos(th), np.sin(th)
        a2, b2 = cs * (ca * a - sa * b), cs * (sa * a + ca * b)
        out[m, 1], out[m, 2] = a2, b2
        out[m, 0] = L * rng.uniform(0.7, 1.3) + rng.uniform(-10, 10)
    wl, bl = out[white == 1, 0], out[white == 0, 0]
    if len(wl) and len(bl) and wl.mean() < bl.mean() + 6:  # keep white lighter by a margin
        out[white == 1, 0] += (bl.mean() + 6 - wl.mean()) + rng.uniform(0, 15)
    out[:, 0] = out[:, 0] * rng.uniform(0.8, 1.2) + rng.uniform(-8, 8)  # global brightness
    out[:, 1:] += rng.uniform(-6, 6, 2)  # global colour cast
    out += rng.normal(0, 2.0, out.shape)
    return out


def boards_from(feats):
    Z = np.load(feats, allow_pickle=True)
    nb = len(Z["src"])
    idx = [np.where(Z["board"] == i)[0] for i in range(nb)]
    return Z, idx


def batchify(Z, idx, ids, aug, rng):
    xs, ys, pads = [], [], []
    n = max(len(idx[i]) for i in ids)
    for i in ids:
        j = idx[i]
        desc, w = Z["desc"][j], Z["white"][j]
        if aug and (w >= 0).all() and (w == 1).any() and (w == 0).any():
            desc = recolour(desc, w, rng)
        x = tokens(desc, Z["typ"][j], Z["sq"][j])
        pad = np.zeros(n, bool)
        pad[len(j):] = True
        xs.append(np.pad(x, ((0, n - len(j)), (0, 0))))
        ys.append(np.pad(w.astype(np.float32), (0, n - len(j)), constant_values=-1))
        pads.append(pad)
    return np.stack(xs), np.stack(ys), np.stack(pads)


def train(feats, val, out, epochs=30, bs=64, seed=0):
    import torch

    rng = np.random.default_rng(seed)
    torch.manual_seed(seed)
    Z, idx = boards_from(feats)
    Zv, idxv = boards_from(val)
    net = make_model()
    opt = torch.optim.AdamW(net.parameters(), 1e-3, weight_decay=1e-2)
    ids = np.arange(len(idx))
    best = -1
    for ep in range(epochs):
        net.train()
        rng.shuffle(ids)
        for k in range(0, len(ids) - bs + 1, bs):
            x, y, pad = batchify(Z, idx, ids[k:k + bs], True, rng)
            x, y, pad = map(torch.from_numpy, (x, y, pad))
            lo = net(x, pad)
            m = (y >= 0) & ~pad
            loss = torch.nn.functional.binary_cross_entropy_with_logits(lo[m], y[m])
            opt.zero_grad()
            loss.backward()
            opt.step()
        acc = evaluate(net, Zv, idxv)["piece_acc"]
        print(f"epoch {ep + 1} val piece acc {acc:.4f}", flush=True)
        if acc > best:
            best = acc
            torch.save(net.state_dict(), out)
    return best


def predict(net, Z, idx, bs=64):
    import torch

    net.eval()
    P = np.zeros(len(Z["desc"]))
    with torch.no_grad():
        for k in range(0, len(idx), bs):
            ids = list(range(k, min(k + bs, len(idx))))
            x, y, pad = batchify(Z, idx, ids, False, None)
            lo = net(torch.from_numpy(x), torch.from_numpy(pad)).numpy()
            for r, i in enumerate(ids):
                P[idx[i]] = 1 / (1 + np.exp(-lo[r, :len(idx[i])]))
    return P


def evaluate(net, Z, idx):
    P = predict(net, Z, idx)
    w = Z["white"]
    m = w >= 0
    pred = P > 0.5
    return {"piece_acc": float((pred[m] == (w[m] == 1)).mean()), "n_pieces": int(m.sum())}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["extract", "train", "eval"])
    ap.add_argument("--items")
    ap.add_argument("--out")
    ap.add_argument("--pred")
    ap.add_argument("--calib")
    ap.add_argument("--feats")
    ap.add_argument("--val")
    ap.add_argument("--model")
    ap.add_argument("--epochs", type=int, default=30)
    a = ap.parse_args()
    if a.cmd == "extract":
        extract(a.items, a.out, a.pred, a.calib)
    elif a.cmd == "train":
        print("best val piece acc", train(a.feats, a.val, a.out, a.epochs))
    else:
        import torch

        net = make_model()
        net.load_state_dict(torch.load(a.model))
        Z, idx = boards_from(a.feats)
        print(evaluate(net, Z, idx))
