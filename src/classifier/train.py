"""Train the occupancy (2-class) or piece (13-class) square classifier on exported crops.

Input dir (from chessred.py export, or any source with the same format):
  X.npy (N,h,w,3) uint8 crops; meta.npz with y (N,) in 0..12 (0 = empty), group (N,) for game-wise split,
  image_id (N,) so that per-board accuracy (all 64 squares right) can be reported.
Split is by game (group) so the test boards come from games never seen in training.

  python train.py --data data/crops_chessred --task occupancy --epochs 5
  python train.py --data data/crops_chessred --task piece --epochs 15
Device: cpu (Claude's sandbox), mps (Mac), cuda (Colab) are all picked automatically.
"""

import argparse
import json
import os
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

CLASSES = ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]


class SmallNet(nn.Module):
    """~0.3M params; plenty for 32-64px square crops, fast on CPU."""

    def __init__(self, n_out):
        super().__init__()

        def blk(i, o):
            return nn.Sequential(
                nn.Conv2d(i, o, 3, padding=1, bias=False),
                nn.BatchNorm2d(o),
                nn.ReLU(inplace=True),
                nn.Conv2d(o, o, 3, padding=1, bias=False),
                nn.BatchNorm2d(o),
                nn.ReLU(inplace=True),
            )

        self.f = nn.Sequential(
            blk(3, 32),
            nn.MaxPool2d(2),
            blk(32, 64),
            nn.MaxPool2d(2),
            blk(64, 128),
            nn.MaxPool2d(2),
            blk(128, 128),
            nn.AdaptiveAvgPool2d(1),
        )
        self.head = nn.Sequential(nn.Flatten(), nn.Dropout(0.2), nn.Linear(128, n_out))

    def forward(self, x):
        return self.head(self.f(x))


def make_model(arch, n_out):
    if arch == "small":
        return SmallNet(n_out)
    import torchvision

    if arch == "resnet18":
        m = torchvision.models.resnet18(weights="IMAGENET1K_V1")
        m.fc = nn.Linear(m.fc.in_features, n_out)
        return m
    raise ValueError(arch)


def device():
    if torch.cuda.is_available():
        return "cuda"
    if getattr(torch.backends, "mps", None) and torch.backends.mps.is_available():
        return "mps"
    return "cpu"


def to_tensor(xb, train):
    x = torch.from_numpy(np.ascontiguousarray(xb)).permute(0, 3, 1, 2).float() / 255.0
    if train:  # light photometric + small geometric jitter
        b = x.shape[0]
        x = x * (0.75 + 0.5 * torch.rand(b, 1, 1, 1)) + 0.1 * (torch.rand(b, 3, 1, 1) - 0.5)
        if torch.rand(1) < 0.5:
            x = torch.flip(x, dims=[3])  # left-right mirror keeps piece identity
        sh = torch.randint(-2, 3, (2,))
        x = torch.roll(x, shifts=(int(sh[0]), int(sh[1])), dims=(2, 3))
    return (x.clamp(0, 1) - 0.5) / 0.25


def split_by_group(group, seed, frac_test=0.2, frac_val=0.1):
    g = np.unique(group)
    rng = np.random.default_rng(seed)
    rng.shuffle(g)
    nt = max(1, int(len(g) * frac_test))
    nv = max(1, int(len(g) * frac_val))
    test, val = set(g[:nt]), set(g[nt : nt + nv])
    s = np.array(["train"] * len(group), object)
    s[np.isin(group, list(test))] = "test"
    s[np.isin(group, list(val))] = "val"
    return s


def evaluate(model, X, y, idx, dev, bs=512, return_loss=False):
    """Predictions on clean (un-augmented) crops; optionally the plain mean cross-entropy too."""
    model.eval()
    preds = []
    tot = 0.0
    idx = np.sort(idx)
    with torch.no_grad():
        for i in range(0, len(idx), bs):
            j = idx[i : i + bs]
            logits = model(to_tensor(X[j], False).to(dev))
            if return_loss:
                tot += F.cross_entropy(logits, torch.from_numpy(y[j]).to(dev), reduction="sum").item()
            preds.append(logits.argmax(1).cpu().numpy())
    p = np.concatenate(preds) if preds else np.array([], int)
    return (p, tot / max(len(idx), 1)) if return_loss else p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--task", choices=["occupancy", "piece"], default="occupancy")
    ap.add_argument("--epochs", type=int, default=5)
    ap.add_argument("--bs", type=int, default=128)
    ap.add_argument("--lr", type=float, default=2e-3)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max_train", type=int, default=0, help="subsample training crops (CPU budget)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--arch", choices=["small", "resnet18"], default="small")
    ap.add_argument("--label_smoothing", type=float, default=0.0)
    ap.add_argument(
        "--split",
        choices=["auto", "official", "group"],
        default="auto",
        help="official = split stored in meta.npz (ChessReD2K's game-disjoint split); group = random game split",
    )
    ap.add_argument("--no_aug", action="store_true")
    ap.add_argument(
        "--time_budget",
        type=float,
        default=0,
        help="seconds; stop after the current epoch once exceeded, save a checkpoint, rerun to resume",
    )
    a = ap.parse_args()
    torch.manual_seed(a.seed)
    X = np.load(os.path.join(a.data, "X.npy"), mmap_mode="r")
    if X.nbytes < 6e9:
        X = np.ascontiguousarray(X)  # fits in RAM: much faster random batches
    meta = np.load(os.path.join(a.data, "meta.npz"))
    y13, group, image_id = meta["y"], meta["group"], meta["image_id"]
    y = (y13 > 0).astype(np.int64) if a.task == "occupancy" else y13
    n_out = 2 if a.task == "occupancy" else 13
    has_official = "split" in meta.files and (meta["split"] != "").any()
    if a.split == "official" or (a.split == "auto" and has_official):
        split = meta["split"].astype(object)
        a.split = "official"
    else:
        split = split_by_group(group, a.seed)
        a.split = "group"
    tr = np.nonzero(split == "train")[0]
    va = np.nonzero(split == "val")[0]
    te = np.nonzero(split == "test")[0]
    rng = np.random.default_rng(a.seed)
    if a.max_train and len(tr) > a.max_train:
        tr = rng.choice(tr, a.max_train, replace=False)
    dev = device()
    model = make_model(a.arch, n_out).to(dev)
    # class-balanced loss weights (empty squares dominate)
    cnt = np.bincount(y[tr], minlength=n_out).astype(np.float64)
    w = torch.tensor((cnt.sum() / np.maximum(cnt, 1) / n_out) ** 0.5, dtype=torch.float32, device=dev)
    opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=1e-4)
    steps = a.epochs * int(np.ceil(len(tr) / a.bs))
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, a.lr, total_steps=max(steps, 1))
    print(
        f"device {dev} | train {len(tr)} val {len(va)} test {len(te)} crops | classes {cnt.astype(int).tolist()}",
        flush=True,
    )
    out = a.out or os.path.join("results", f"classifier_{a.task}")
    os.makedirs(out, exist_ok=True)
    ckpt_path = os.path.join(out, "ckpt.pt")
    best, best_state, start_ep, t_start = -1, None, 0, time.time()
    history = []
    tr_probe = np.random.default_rng(1).choice(
        tr, min(len(tr), 20000), replace=False
    )  # clean train-loss probe
    if os.path.exists(ckpt_path):
        ck = torch.load(ckpt_path, weights_only=False)
        history = ck.get("history", [])
        model.load_state_dict(ck["model"])
        opt.load_state_dict(ck["opt"])
        sched.load_state_dict(ck["sched"])
        best, best_state, start_ep = ck["best"], ck["best_state"], ck["epoch"]
        rng = np.random.default_rng(a.seed + start_ep)
        print(f"resumed at epoch {start_ep}", flush=True)
    for ep in range(start_ep, a.epochs):
        model.train()
        t = time.time()
        perm = rng.permutation(tr)
        tot = 0
        for i in range(0, len(perm), a.bs):
            j = np.sort(perm[i : i + a.bs])
            xb = to_tensor(X[j], not a.no_aug).to(dev)
            yb = torch.from_numpy(y[j]).to(dev)
            loss = F.cross_entropy(model(xb), yb, weight=w, label_smoothing=a.label_smoothing)
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            tot += loss.item() * len(j)
        pv, vloss = evaluate(model, X, y, va, dev, return_loss=True)
        acc = float((pv == y[np.sort(va)]).mean()) if len(va) else float("nan")
        ptr, trloss = evaluate(model, X, y, tr_probe, dev, return_loss=True)
        tracc = float((ptr == y[np.sort(tr_probe)]).mean())
        history.append(
            {
                "epoch": ep + 1,
                "train_loss_aug": tot / len(tr),
                "train_loss": trloss,
                "train_acc": tracc,
                "val_loss": vloss,
                "val_acc": acc,
                "lr": sched.get_last_lr()[0],
                "sec": time.time() - t,
            }
        )
        Path(os.path.join(out, "history.json")).write_text(json.dumps(history, indent=1))
        print(
            f"epoch {ep + 1}/{a.epochs} train loss {trloss:.5f} (aug {tot / len(tr):.4f}) train acc {tracc:.5f} | "
            f"val loss {vloss:.4f} val acc {acc:.5f} ({time.time() - t:.0f}s)",
            flush=True,
        )
        if acc > best:
            best = acc
            best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
        if a.time_budget and ep + 1 < a.epochs:
            per_ep = (time.time() - t_start) / (ep + 1 - start_ep)
            if time.time() - t_start + per_ep > a.time_budget:
                torch.save(
                    {
                        "model": model.state_dict(),
                        "opt": opt.state_dict(),
                        "sched": sched.state_dict(),
                        "best": best,
                        "best_state": best_state,
                        "epoch": ep + 1,
                        "history": history,
                    },
                    ckpt_path,
                )
                print(
                    f"time budget reached after epoch {ep + 1}; checkpoint saved, rerun the same command to resume"
                )
                return
    model.load_state_dict(best_state)
    tes = np.sort(te)
    pt, test_loss = evaluate(model, X, y, tes, dev, return_loss=True)
    yt = y[tes]
    _, final_train_loss = evaluate(model, X, y, tr, dev, return_loss=True)
    sq_acc = float((pt == yt).mean())
    # per-board: all 64 squares correct (only boards whose 64 crops are all in test)
    boards = {}
    for i, (p, t_) in zip(tes, zip(pt, yt, strict=True), strict=True):
        boards.setdefault(int(image_id[i]), []).append(p == t_)
    full = [all(v) for v in boards.values() if len(v) == 64]
    errs_per_board = [64 - sum(v) for v in boards.values() if len(v) == 64]
    conf = np.zeros((n_out, n_out), int)
    for p, t_ in zip(pt, yt, strict=True):
        conf[t_, p] += 1
    res = {
        "task": a.task,
        "test_square_acc": sq_acc,
        "test_board_acc": float(np.mean(full)) if full else None,
        "mean_errors_per_board": float(np.mean(errs_per_board)) if errs_per_board else None,
        "n_test_squares": int(len(tes)),
        "n_test_boards": len(full),
        "best_val_acc": best,
        "train_loss_full": final_train_loss,
        "test_loss": test_loss,
        "split": a.split,
        "n_params": sum(p.numel() for p in model.parameters()),
        "per_class_recall": {
            (["empty", "occupied"] if n_out == 2 else CLASSES)[c]: float(conf[c, c] / max(conf[c].sum(), 1))
            for c in range(n_out)
        },
        "confusion": conf.tolist(),
        "device": dev,
        "args": vars(a),
    }
    if os.path.exists(ckpt_path):
        os.replace(ckpt_path, ckpt_path + ".done")
    Path(os.path.join(out, "metrics.json")).write_text(json.dumps(res, indent=1))
    torch.save(best_state, os.path.join(out, "model.pt"))
    np.savez(os.path.join(out, "test_preds.npz"), idx=tes, pred=pt, true=yt, image_id=image_id[tes])
    print(json.dumps({k: v for k, v in res.items() if k not in ("confusion", "args")}, indent=1))


if __name__ == "__main__":
    main()
