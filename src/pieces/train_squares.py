# ruff: noqa: E741, SIM115, B007, B905, F841
"""Train SquareNet on the synthetic renders (rectified canvases from GT corners + simulated detector error).

python src/pieces/train_squares.py --roots data/pieces/synth/part0 data/pieces/synth/part1 --out results/pieces/squares --epochs 15
"""

import argparse
import json
import os
import time

import numpy as np
import torch
import torch.nn.functional as F
from models import SquareNet
from sides import assign_sides
from torch.utils.data import DataLoader

from data import SquareDataset, read_labels


def pair_loss(emb, side, usable, scale, bias):
    """emb (B,64,d); side (B,64) in {-1,0,1}; usable (B,64) bool. Same-side vs different-side logistic loss."""
    cos = emb @ emb.transpose(1, 2)
    same = (side[:, :, None] == side[:, None, :]).float()
    m = usable[:, :, None] & usable[:, None, :]
    m = m & ~torch.eye(64, dtype=torch.bool, device=emb.device)[None]
    l = F.binary_cross_entropy_with_logits(scale * cos + bias, same, reduction="none")
    return (l * m).sum() / m.sum().clamp(min=1)


def losses(out, b, params):
    typ, side, lum, occ = b["type"], b["side"], b["lum"], b["occ"]
    vis = occ < 0.5
    ce = F.cross_entropy(
        out["type"].reshape(-1, 7), typ.reshape(-1), reduction="none", weight=params["w"]
    ).view(typ.shape)
    l_type = (ce * vis).sum() / vis.sum().clamp(min=1)
    usable = (typ > 0) & vis
    l_pair = pair_loss(out["emb"], side, usable, params["scale"], params["bias"])
    l_lum = (
        F.smooth_l1_loss(out["lum"], lum, reduction="none", beta=0.1) * usable
    ).sum() / usable.sum().clamp(min=1)
    l_occ = F.binary_cross_entropy_with_logits(out["occ"], occ)
    return l_type, l_pair, l_lum, l_occ


@torch.no_grad()
def evaluate(model, dl):
    model.eval()
    n = ok_t = ok_occ = n_vis = 0
    boards = boards_t = boards_full = 0
    for b in dl:
        with torch.autocast("cuda", dtype=torch.float16):
            out = model(b["x"].cuda())
        pt = out["type"].argmax(-1).cpu().numpy()
        po = (out["occ"] > 0).cpu().numpy()
        emb = out["emb"].float().cpu().numpy()
        lum = out["lum"].float().cpu().numpy()
        typ, side, occ = b["type"].numpy(), b["side"].numpy(), b["occ"].numpy()
        for i in range(len(typ)):
            vis = occ[i] < 0.5
            ok_occ += int(((po[i]) == (occ[i] > 0.5)).sum())
            n += 64
            ok_t += int(((pt[i] == typ[i]) & vis).sum())
            n_vis += int(vis.sum())
            if vis.all():
                boards += 1
                boards_t += int((pt[i] == typ[i]).all())
                pred_side, cl = assign_sides(emb[i], pt[i] > 0, lum[i], rule="oracle")
                good = (pt[i] == typ[i]).all()
                if good and (typ[i] > 0).any():
                    m = typ[i] > 0
                    a = (cl[m] == side[i][m]).all() or (cl[m] == 1 - side[i][m]).all()
                    boards_full += int(a)
    return {
        "type_acc_visible_squares": ok_t / n_vis,
        "occluded_head_acc": ok_occ / n,
        "boards_unoccluded": boards,
        "board_type_exact": boards_t / max(boards, 1),
        "side_clusters_oracle_given_types_right": boards_full / max(boards_t, 1),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--roots", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--epochs", type=int, default=15)
    ap.add_argument("--bs", type=int, default=12)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--val", type=int, default=150)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--max_n", type=int, default=0)
    ap.add_argument("--init", default=None)
    a = ap.parse_args()
    items = [(r, rec) for r in a.roots for rec in read_labels(r)]
    if a.max_n:
        items = items[: a.max_n]
    tr, va = items[: -a.val], items[-a.val :]
    os.makedirs(a.out, exist_ok=True)
    dl = DataLoader(
        SquareDataset(tr, True),
        batch_size=a.bs,
        shuffle=True,
        num_workers=a.workers,
        drop_last=True,
        persistent_workers=True,
    )
    dv = DataLoader(SquareDataset(va, False), batch_size=a.bs, num_workers=4)
    m = SquareNet().cuda()
    if a.init:
        sd = {k: v for k, v in torch.load(a.init).items() if k.startswith("trunk.")}
        print("init from", a.init, "keys", len(sd), m.load_state_dict(sd, strict=False).unexpected_keys)
    w = torch.tensor([0.5, 1, 1.5, 1.5, 1.2, 1.5, 1.5]).cuda()
    scale = torch.nn.Parameter(torch.tensor(6.0).cuda())
    bias = torch.nn.Parameter(torch.tensor(-2.0).cuda())
    opt = torch.optim.AdamW(list(m.parameters()) + [scale, bias], lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, a.lr, total_steps=a.epochs * len(dl))
    scaler = torch.amp.GradScaler()
    hist = []
    for ep in range(a.epochs):
        m.train()
        t0 = time.time()
        acc = np.zeros(4)
        for b in dl:
            b = {k: v.cuda(non_blocking=True) for k, v in b.items()}
            with torch.autocast("cuda", dtype=torch.float16):
                out = m(b["x"])
            out = {k: v.float() for k, v in out.items()}
            ls = losses(out, b, {"w": w, "scale": scale, "bias": bias})
            loss = ls[0] + 0.5 * ls[1] + 2.0 * ls[2] + 0.3 * ls[3]
            opt.zero_grad()
            scaler.scale(loss).backward()
            scaler.step(opt)
            scaler.update()
            sched.step()
            acc += np.array([x.item() for x in ls])
        ev = evaluate(m, dv)
        hist.append(
            {
                "epoch": ep + 1,
                "loss_type_pair_lum_occ": (acc / len(dl)).round(4).tolist(),
                **ev,
                "sec": time.time() - t0,
            }
        )
        print(json.dumps(hist[-1]), flush=True)
        torch.save(m.state_dict(), os.path.join(a.out, "squares.pt"))
    json.dump(hist, open(os.path.join(a.out, "history.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
