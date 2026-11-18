# ruff: noqa: SIM115
"""Train BoardNet or SquareNet on REAL ChessReD2K photos only, from ImageNet initialisation.

  python src/pieces/real/train_real.py --net board   --out results/pieces/real/base_board   [--elev_lt 45 | --white_half]
  python src/pieces/real/train_real.py --net squares --out results/pieces/real/base_squares [--elev_lt 45 | --white_half]
Train photos: ChessReD2K train split (optionally filtered by camera elevation / azimuth for the leave-angles-out runs); the
validation photos get the SAME filter (so no held-out angle leaks through model selection). The best epoch on validation is
kept (board: val heatmap loss; squares: val per-square 13-class accuracy with ground-truth corners). The test split is never read.
"""

import argparse
import json
import shutil
import os
import sys
import time

import numpy as np
import torch
import torch.nn.functional as F
from torch.utils.data import DataLoader

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), HERE, os.path.join(HERE, "stress")]
from data_real import RealBoardDataset, RealIndex, RealSquareDataset
from models import BoardNet, SquareNet
from sides import assign_sides
from train_board import loss_fn as board_loss
from train_squares import losses as sq_losses


@torch.no_grad()
def val_squares(model, dl):
    model.eval()
    ok = n = 0
    for b in dl:
        with torch.autocast("cuda", dtype=torch.float16):
            out = model(b["x"].cuda(), b["nadir"].cuda()) if getattr(model, "needs_nadir", False) else model(b["x"].cuda())
        pt = out["type"].argmax(-1).cpu().numpy()
        emb, lum = out["emb"].float().cpu().numpy(), out["lum"].float().cpu().numpy()
        typ, side = b["type"].numpy(), b["side"].numpy()
        for i in range(len(typ)):
            ps, _ = assign_sides(emb[i], pt[i] > 0, lum[i], np.zeros(64), "lum")
            good = (pt[i] == typ[i]) & ((typ[i] == 0) | (ps == side[i]))
            ok += good.sum()
            n += 64
    return ok / n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--net", choices=["board", "squares"], required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--bs", type=int, default=12)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--workers", type=int, default=12)
    ap.add_argument("--elev_lt", type=float, default=None)
    ap.add_argument("--white_half", action="store_true")
    ap.add_argument("--arch", default="squares", help="squares | r18-current | r18-tight | dinos-frozen-current | dinos-ft-current | ... (stress/crop_models.py)")
    ap.add_argument("--bs_sq", type=int, default=0)
    ap.add_argument("--extra", default=None, help="JSON list of multi-style frames [{path, corners}] added to the TRAIN set (board net)")
    ap.add_argument("--resume", action="store_true", help="continue from <out>/ckpt.pt (model, optimizer, scheduler, scaler, epoch, batch)")
    ap.add_argument("--ckpt_every", type=int, default=1000, help="batches between full checkpoints")
    ap.add_argument("--save_last", action="store_true", help="also save the final-epoch weights as <net>_last.pt (selection by ChessReD val alone can pick a barely-adapted epoch in self-training)")
    ap.add_argument("--init", default=None, help="state_dict to start from (self-training rounds start from the previous BoardNet)")
    ap.add_argument("--extra_val", default=None, help="JSON list of multi-style val frames (square net monitoring)")
    ap.add_argument("--real_repeat", type=int, default=1, help="repeat the ChessReD train photos this many times in the epoch")
    ap.add_argument("--views", default=None, help="JSON list of accepted generated views [photo id, elev, az, dist, err] added to the TRAIN set only")
    a = ap.parse_args()
    idx = RealIndex()
    tr = idx.split("train", a.elev_lt, a.white_half)
    va = idx.split("val", a.elev_lt, a.white_half)
    n_real = len(tr)
    tr = tr * a.real_repeat
    if a.extra:
        tr = tr + json.load(open(a.extra))
    if a.views:
        vw = json.load(open(a.views))
        tr = tr + [tuple(v[:4]) for v in vw if int(v[0]) in set(tr)]  # views of train photos only (never val/test)
    if a.extra_val and a.net == "squares":
        va = va + json.load(open(a.extra_val))
    print(f"{a.net}: train {n_real} real photos + {len(tr) - n_real} generated views, val {len(va)} photos", flush=True)
    os.makedirs(a.out, exist_ok=True)
    DS = RealBoardDataset if a.net == "board" else RealSquareDataset
    bs = (a.bs_sq or a.bs) if a.net == "squares" else 16
    class EpochSampler(torch.utils.data.Sampler):
        """batches of indices for one epoch, a permutation seeded by the epoch; skip = batches already trained before a resume (skipped without loading any data)"""

        def __init__(self, n, bs_):
            self.n, self.bs, self.epoch, self.skip = n, bs_, 0, 0

        def __len__(self):
            return self.n // self.bs

        def __iter__(self):
            g = torch.Generator()
            g.manual_seed(1234 + self.epoch)
            perm = torch.randperm(self.n, generator=g).tolist()
            for k in range(self.skip, self.n // self.bs):
                yield perm[k * self.bs : (k + 1) * self.bs]

    train_ds = DS(idx, tr, True)
    sampler = EpochSampler(len(train_ds), bs)
    dl = DataLoader(train_ds, batch_sampler=sampler, num_workers=a.workers, persistent_workers=True)
    dv = DataLoader(DS(idx, va, False), batch_size=bs, num_workers=4)
    from crop_models import make_net, param_groups

    m = (BoardNet() if a.net == "board" else make_net(a.arch)).cuda()  # ImageNet-initialised trunk, no other weights
    if a.init:
        m.load_state_dict(torch.load(a.init))
    w = torch.tensor([0.5, 1, 1.5, 1.5, 1.2, 1.5, 1.5]).cuda()
    scale = torch.nn.Parameter(torch.tensor(6.0).cuda())
    bias = torch.nn.Parameter(torch.tensor(-2.0).cuda())
    opt = torch.optim.AdamW(param_groups(m, a.lr) + [{"params": [scale, bias], "lr": a.lr}], weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, [g["lr"] for g in opt.param_groups], total_steps=a.epochs * len(dl))
    scaler = torch.amp.GradScaler()
    best, hist = -1e9, []
    ck_path = os.path.join(a.out, "ckpt.pt")
    ep0, bi0, tot0 = 0, 0, 0.0

    def save_ckpt(ep_, bi_, tot_):
        if shutil.disk_usage(a.out).free < 2e9:
            print("  WARNING: < 2 GB free, checkpoint skipped", flush=True)
            return
        torch.save({"m": m.state_dict(), "opt": opt.state_dict(), "sched": sched.state_dict(), "scaler": scaler.state_dict(), "scale": scale.data, "bias": bias.data, "ep": ep_, "bi": bi_, "tot": tot_, "best": best, "hist": hist}, ck_path + ".tmp")
        os.replace(ck_path + ".tmp", ck_path)

    if a.resume and os.path.exists(ck_path):
        ck = torch.load(ck_path, map_location="cuda", weights_only=False)
        m.load_state_dict(ck["m"])
        opt.load_state_dict(ck["opt"])
        sched.load_state_dict(ck["sched"])
        scaler.load_state_dict(ck["scaler"])
        scale.data.copy_(ck["scale"])
        bias.data.copy_(ck["bias"])
        ep0, bi0, tot0, best, hist = ck["ep"], ck["bi"], ck["tot"], ck["best"], ck["hist"]
        print(f"RESUMED from epoch {ep0 + 1} batch {bi0} ({time.strftime('%H:%M:%S')})", flush=True)
    for ep in range(ep0, a.epochs):
        m.train()
        t0, tot = time.time(), (tot0 if ep == ep0 else 0.0)
        skip = bi0 if ep == ep0 else 0
        sampler.epoch, sampler.skip = ep, skip  # same shuffle order after a resume; the first `skip` batches are not loaded again
        for bi, b in enumerate(dl, start=skip):
            if a.net == "board":
                x, hm = b[0].cuda(non_blocking=True), b[1].cuda(non_blocking=True)
                with torch.autocast("cuda", dtype=torch.float16):
                    out = m(x)
                loss = board_loss(out.float(), hm)
            else:
                b = {k: v.cuda(non_blocking=True) for k, v in b.items()}
                with torch.autocast("cuda", dtype=torch.float16):
                    out = m(b["x"], b["nadir"]) if getattr(m, "needs_nadir", False) else m(b["x"])
                out = {k: v.float() for k, v in out.items()}
                ls = sq_losses(out, b, {"w": w, "scale": scale, "bias": bias})
                loss = ls[0] + 0.5 * ls[1] + 2.0 * ls[2] + 0.3 * ls[3]
            opt.zero_grad()
            scaler.scale(loss).backward()
            scaler.step(opt)
            scaler.update()
            sched.step()
            tot += loss.item()
            if (bi + 1) % 300 == 0:
                print(f"  ep {ep + 1} batch {bi + 1}/{len(sampler)} loss {tot / (bi + 1):.3f} {time.time() - t0:.0f}s", flush=True)
            if (bi + 1) % a.ckpt_every == 0:
                save_ckpt(ep, bi + 1, tot)
        if a.net == "board":
            m.eval()
            with torch.no_grad():
                vl = sum(board_loss(m(x.cuda()).float(), hm.cuda()).item() * len(x) for x, hm in dv) / len(va)
            score = -vl
            rec = {"epoch": ep + 1, "train": tot / len(dl), "val_loss": vl}
        else:
            score = val_squares(m, dv)
            rec = {"epoch": ep + 1, "train": tot / len(dl), "val_acc13": float(score)}
        rec["sec"] = time.time() - t0
        hist.append(rec)
        print(json.dumps(rec), flush=True)
        if a.save_last:
            torch.save(m.state_dict(), os.path.join(a.out, f"{a.net}_last.pt"))
        if score > best:
            best = score
            torch.save(m.state_dict(), os.path.join(a.out, f"{a.net}.pt"))
        save_ckpt(ep + 1, 0, 0.0)
    json.dump({"args": vars(a), "n_train": len(tr), "n_train_real": n_real, "n_val": len(va), "history": hist, "best_val": float(best)}, open(os.path.join(a.out, "history.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
