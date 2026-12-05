"""Train the board-corner model (model.CornerNet) on data.CornerSet.

  python train.py --synth 'work/synth/wrist_v1/part0[0-9]' 'work/synth/wrist_v1/part10' --real work/corners/real_train/items.jsonl \
      [--robot ITEMS.jsonl] --val_synth work/synth/wrist_v1/part11 --val_real work/corners/real_val/items.jsonl --out work/corners/runs/NAME

Shares per sample: synthetic 3, real photos 1 (split evenly over their sources), robot frames --robot_share (if given).
Loss: CenterNet focal loss on the heatmap (weight map from data.targets: no loss around ignored corners) + L1 on the offsets of corner cells.
After every epoch: precision / recall / median error at 3 px on the validation sets, without augmentation (eval.score).
"""
import argparse
import collections
import glob
import json
import math
import os
import sys
import time

import numpy as np
import torch
import torch.nn.functional as F

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import data as D  # noqa: E402
import evalc as E  # noqa: E402
from model import CornerNet  # noqa: E402


def focal(logit, heat, wgt, a=2.0, b=4.0):
    p = torch.sigmoid(logit).clamp(1e-4, 1 - 1e-4)
    pos = (heat >= 0.999).float()
    lp = -((1 - p) ** a) * torch.log(p) * pos
    ln = -((1 - heat) ** b) * (p ** a) * torch.log(1 - p) * (1 - pos)
    n = pos.sum().clamp(min=1.0)
    return ((lp + ln) * wgt).sum() / n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--synth", nargs="+", required=True)
    ap.add_argument("--real", required=True)
    ap.add_argument("--robot", default=None)
    ap.add_argument("--robot_share", type=float, default=1.0)
    ap.add_argument("--val_synth", required=True)
    ap.add_argument("--val_real", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--weights", default="yolo11s-pose.pt")
    ap.add_argument("--init", default=None, help="start from this CornerNet checkpoint")
    ap.add_argument("--epochs", type=int, default=24)
    ap.add_argument("--per_epoch", type=int, default=30000)
    ap.add_argument("--batch", type=int, default=32)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--workers", type=int, default=10)
    ap.add_argument("--jaws", default=None, help="folder of real jaw cutouts (jaws.py)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    if a.jaws:
        print("jaw cutouts", D.load_jaws(a.jaws), flush=True)
    json.dump(vars(a), open(f"{a.out}/args.json", "w"), indent=1)
    dirs = sorted({d for g in a.synth for d in glob.glob(g)})
    S = D.synth_items(dirs)
    R = D.load_items(a.real)
    by = collections.defaultdict(list)
    for it in R:
        by[it["src"]].append(it)
    groups, shares = [S], [3.0]
    for src in sorted(by):
        groups.append(by[src])
        shares.append(1.0 / len(by))
    if a.robot:
        groups.append(D.load_items(a.robot))
        shares.append(a.robot_share)
    print("synth dirs", len(dirs), "synth", len(S), "real", {k: len(v) for k, v in by.items()}, "robot", len(groups[-1]) if a.robot else 0, "shares", shares, flush=True)
    ds = D.CornerSet(groups, shares, a.per_epoch)
    dl = torch.utils.data.DataLoader(ds, batch_size=a.batch, shuffle=False, num_workers=a.workers, drop_last=True, persistent_workers=False, pin_memory=True)
    vs, vr = D.synth_items([a.val_synth])[:400], D.load_items(a.val_real)
    dev = "cuda"
    m = CornerNet(a.weights).to(dev)
    if a.init:
        m.load_state_dict(torch.load(a.init, map_location=dev))
    opt = torch.optim.AdamW(m.parameters(), lr=a.lr, weight_decay=1e-4)
    steps = a.epochs * (a.per_epoch // a.batch)
    warm = 500
    sched = torch.optim.lr_scheduler.LambdaLR(opt, lambda s: min(1.0, (s + 1) / warm) * 0.5 * (1 + math.cos(math.pi * min(s, steps) / steps)))
    scaler = torch.cuda.amp.GradScaler()
    log = open(f"{a.out}/log.jsonl", "a")
    best = -1
    step = 0
    for ep in range(a.epochs):
        ds.epoch = ep
        m.train()
        t0, tl, th, to = time.time(), 0.0, 0.0, 0.0
        for k, (x, heat, off, offm, wgt) in enumerate(dl):
            x, heat, off, offm, wgt = (t.to(dev, non_blocking=True) for t in (x, heat, off, offm, wgt))
            with torch.autocast("cuda", dtype=torch.float16):
                lh, lo = m(x)
            lh, lo = lh.float(), lo.float()
            l_h = focal(lh, heat, wgt)
            l_o = (F.l1_loss(lo, off, reduction="none") * offm).sum() / offm.sum().clamp(min=1.0)
            loss = l_h + l_o
            opt.zero_grad(set_to_none=True)
            scaler.scale(loss).backward()
            scaler.unscale_(opt)
            torch.nn.utils.clip_grad_norm_(m.parameters(), 10.0)
            scaler.step(opt)
            scaler.update()
            sched.step()
            step += 1
            tl, th, to = tl + loss.item(), th + l_h.item(), to + l_o.item()
            if k % 200 == 0:
                print(f"ep {ep} it {k} loss {loss.item():.4f} (heat {l_h.item():.4f} off {l_o.item():.4f}) lr {sched.get_last_lr()[0]:.2e} {time.time() - t0:.0f}s", flush=True)
        n = k + 1
        m.eval()
        rs = E.score(m, vs, dev)
        rr = E.score(m, vr, dev)
        rec = {"epoch": ep, "loss": tl / n, "heat": th / n, "off": to / n, "val_synth": rs, "val_real": rr, "s": round(time.time() - t0)}
        print(json.dumps(rec), flush=True)
        log.write(json.dumps(rec) + "\n")
        log.flush()
        torch.save(m.state_dict(), f"{a.out}/last.pt")
        f1 = (rs["f1"] + rr["f1"]) / 2
        if f1 > best:
            best = f1
            torch.save(m.state_dict(), f"{a.out}/best.pt")


if __name__ == "__main__":
    main()
