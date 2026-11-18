# ruff: noqa: E741, SIM115, B007, B905, F841
"""Train BoardNet on the synthetic renders.

python src/pieces/train_board.py --roots data/pieces/synth/part0 data/pieces/synth/part1 --out results/pieces/board --epochs 12
"""

import argparse
import json
import os
import time

import torch
from models import BoardNet
from torch.utils.data import DataLoader

from data import BoardDataset, read_labels


def loss_fn(logit, t):
    p = torch.sigmoid(logit)
    w = 1 + 25 * t
    return ((p - t) ** 2 * w).mean() * 100


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--roots", nargs="+", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--epochs", type=int, default=12)
    ap.add_argument("--bs", type=int, default=16)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--val", type=int, default=150)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--max_n", type=int, default=0)
    a = ap.parse_args()
    items = [(r, rec) for r in a.roots for rec in read_labels(r)]
    if a.max_n:
        items = items[: a.max_n]
    tr, va = items[: -a.val], items[-a.val :]
    os.makedirs(a.out, exist_ok=True)
    dl = DataLoader(
        BoardDataset(tr, True),
        batch_size=a.bs,
        shuffle=True,
        num_workers=a.workers,
        drop_last=True,
        persistent_workers=True,
    )
    dv = DataLoader(BoardDataset(va, False), batch_size=a.bs, num_workers=4)
    m = BoardNet().cuda()
    opt = torch.optim.AdamW(m.parameters(), lr=a.lr, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, a.lr, total_steps=a.epochs * len(dl))
    scaler = torch.amp.GradScaler()
    hist = []
    for ep in range(a.epochs):
        m.train()
        t0, tot = time.time(), 0
        for x, hm in dl:
            x, hm = x.cuda(non_blocking=True), hm.cuda(non_blocking=True)
            with torch.autocast("cuda", dtype=torch.float16):
                out = m(x)
            loss = loss_fn(out.float(), hm)
            opt.zero_grad()
            scaler.scale(loss).backward()
            scaler.step(opt)
            scaler.update()
            sched.step()
            tot += loss.item()
        m.eval()
        vl = 0
        with torch.no_grad():
            for x, hm in dv:
                vl += loss_fn(m(x.cuda()).float(), hm.cuda()).item() * len(x)
        hist.append({"epoch": ep + 1, "train": tot / len(dl), "val": vl / len(va), "sec": time.time() - t0})
        print(hist[-1], flush=True)
        torch.save(m.state_dict(), os.path.join(a.out, "board.pt"))
    json.dump(hist, open(os.path.join(a.out, "history.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
