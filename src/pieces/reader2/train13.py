# ruff: noqa: SIM115
"""Direct 13-class per-square reader (percep-model, PR #173). Replaces type + 2-means side: ONE softmax over
0 empty, 1..6 PNBRQK, 7..12 pnbrqk per square. No legality/colour-count prior anywhere.
  python train13.py --arch dinov2_b --out OUT --manifest M.jsonl --val_manifest V.jsonl --image_root dataset [--no_photo] [--max_steps N]
Arms: default = photometric augmentation of the REAL photo ON (as the shipped recipe); --no_photo = OFF. Both are reported.
Per step: B boards, K squares each (up to 2/3 occupied): the sampled class prior differs from the true one, so calibration
(calibrate.py) fits temperature AND a per-class bias on full-board held-out logits, and the true prior is stored with the checkpoint.
Output: OUT/squares13.pt (fp16 state dict), OUT/history.json, OUT/val_logits.npz (full 64-square logits of the val boards, for calibration)."""
import argparse, json, os, sys, time
import numpy as np, torch, torch.nn as nn, torch.nn.functional as F
from torch.utils.data import DataLoader

HERE = os.path.dirname(os.path.abspath(__file__))
P = os.path.join(HERE, "..")
sys.path[:0] = [os.path.join(P, "backbones"), P, os.path.join(P, "real"), os.path.join(P, "real", "stress"), os.path.join(P, "..", "..")]


def y13(typ, side):
    return torch.where(typ == 0, torch.zeros_like(typ), typ + 6 * (side == 1).long())


class Net13(nn.Module):
    """BackboneNet trunk + head, with the 7-way type output widened to 13 and a 'blocked' logit (arm/occluder; trained when labels exist)."""

    def __init__(self, name, pretrained=True, grad_ckpt=False):
        super().__init__()
        from bbnets import BackboneNet
        self.net = BackboneNet(name, pretrained=pretrained, grad_ckpt=grad_ckpt)
        self.net.cls = nn.Linear(512, 13)
        self.blocked = nn.Linear(512, 1)
        for n in ("emb", "lum", "occ"):
            setattr(self.net, n, nn.Identity())  # unused

    def forward(self, canvas, nadir, sq=None):
        n = self.net
        B = canvas.shape[0]
        x = (canvas * 0.25 + 0.5)[:, [2, 1, 0]]
        crops = n.cut_upright(x.float(), nadir)
        if sq is not None:
            crops = crops.view(B, 64, *crops.shape[1:]).gather(1, sq.view(B, -1, 1, 1, 1).expand(-1, -1, *crops.shape[1:])).flatten(0, 1)
        K = crops.shape[0] // B
        h = n.head(n.features(crops)).view(B, K, -1)
        return {"logits": n.cls(h), "blocked": self.blocked(h).squeeze(-1)}


def pick_squares(y, K, frac_occ=2 / 3):
    r = torch.rand(y.shape, device=y.device)
    occ = y > 0
    n_occ = occ.sum(1).clamp(max=int(K * frac_occ))
    idx_o = torch.where(occ, r, r + 1.0).argsort(1)[:, :K]
    idx_e = torch.where(~occ, r, r + 1.0).argsort(1)[:, :K]
    ar = torch.arange(K, device=y.device)[None]
    return torch.where(ar < n_occ[:, None], idx_o, idx_e)


@torch.no_grad()
def val_logits(model, dl):
    model.eval()
    L, Y = [], []
    for b in dl:
        with torch.autocast("cuda", dtype=torch.bfloat16):
            o = model(b["x"].cuda(), b["nadir"].cuda())
        L.append(o["logits"].float().cpu().numpy())
        Y.append(y13(b["type"], b["side"]).numpy())
    return np.concatenate(L), np.concatenate(Y)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arch", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--manifest", nargs="+", required=True)
    ap.add_argument("--val_manifest", required=True)
    ap.add_argument("--image_root", default="dataset")
    ap.add_argument("--epochs", type=int, default=3)
    ap.add_argument("--bs", type=int, default=8)
    ap.add_argument("--k", type=int, default=24)
    ap.add_argument("--lr_head", type=float, default=1e-3)
    ap.add_argument("--lr_bb", type=float, default=5e-5)
    ap.add_argument("--llrd", type=float, default=0.85)
    ap.add_argument("--grad_ckpt", action="store_true")
    ap.add_argument("--no_photo", action="store_true", help="photometric augmentation of the real photos OFF")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--max_steps", type=int, default=0)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--init", default=None, help="start from this squares13.pt (fine-tuning)")
    ap.add_argument("--repeat", type=int, default=1, help="repeat the training rows this many times per epoch (tiny fine-tune sets)")
    ap.add_argument("--stop_after_epoch", type=int, default=0, help="test hook: exit after this many epochs (resume test)")
    ap.add_argument("--allow_missing", type=float, default=0.01, help="fraction of manifest rows allowed to have no image")
    a = ap.parse_args()
    import data_real
    if a.no_photo:
        data_real.photometric = lambda canvas, rng, p=0.8: canvas
    from bbnets import param_groups
    from data_real import RealSquareDataset

    missing = {"n": 0, "tot": 0}

    def rows(f):
        out = []
        for ln in open(f):
            r = json.loads(ln)
            p = os.path.join(a.image_root, r["path"])
            missing["tot"] += 1
            missing["n"] += not os.path.exists(p)
            if r.get("corners") and r.get("labels") and os.path.exists(p):
                out.append({"id": r["path"], "path": p, "corners": r["corners"], "y": r["labels"], "f": r.get("f") or 0, "group": r.get("group")})
        for it in out:
            if not it["f"]:
                del it["f"]
        return out

    tr = [it for f in a.manifest for it in rows(f)]
    va = rows(a.val_manifest)
    print(f"manifest rows without an image on disk: {missing['n']} of {missing['tot']}", flush=True)
    if missing["n"] > a.allow_missing * missing["tot"]:
        raise SystemExit(f"{missing['n']} of {missing['tot']} manifest rows have no image: refusing to train on a silently shrunk set (use --allow_missing FRACTION)")
    if a.limit:
        tr = tr[:: max(1, len(tr) // a.limit)]
    tr = tr * a.repeat
    print(f"{a.arch}: train {len(tr)} val {len(va)} photo_aug={not a.no_photo}", flush=True)
    os.makedirs(a.out, exist_ok=True)
    dl = DataLoader(RealSquareDataset(None, tr, True), batch_size=a.bs, shuffle=True, drop_last=True, num_workers=a.workers, persistent_workers=True, prefetch_factor=4)
    dv = DataLoader(RealSquareDataset(None, va, False), batch_size=4, num_workers=min(a.workers, 4))
    net = Net13(a.arch, pretrained=not a.init, grad_ckpt=a.grad_ckpt).cuda()
    if a.init:
        net.load_state_dict({k: v.float() if v.is_floating_point() else v for k, v in torch.load(a.init, map_location="cpu").items()})
    # param groups: trunk with layer decay, everything else at head lr
    groups = param_groups(net.net, a.lr_head, a.lr_bb, a.llrd)
    groups.append({"params": list(net.blocked.parameters()), "lr": a.lr_head})
    opt = torch.optim.AdamW(groups, weight_decay=1e-4)
    total = a.epochs * len(dl)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, [g["lr"] for g in groups], total_steps=total, pct_start=0.1)
    t_start, seen, step, hist = time.time(), 0, 0, []
    best, best_state = -1, None
    start_ep = 0
    rp = os.path.join(a.out, "resume.pt")
    if os.path.exists(rp) and not a.max_steps:  # a suspend/reboot costs at most one epoch
        ck = torch.load(rp, map_location="cpu", weights_only=False)
        net.load_state_dict(ck["net"]); opt.load_state_dict(ck["opt"]); sched.load_state_dict(ck["sched"])
        start_ep, hist, best, best_state, step = ck["epoch"], ck["hist"], ck["best"], ck["best_state"], ck["step"]
        torch.manual_seed(1000 + start_ep)
        print(f"RESUMED from {rp}: {start_ep} epochs done, best val_sq_acc {best:.4f}", flush=True)
    for ep in range(start_ep, a.epochs):
        net.train()
        tot = 0.0
        for bi, b in enumerate(dl):
            b = {k: v.cuda(non_blocking=True) for k, v in b.items()}
            y = y13(b["type"], b["side"])
            sq = pick_squares(y, a.k)
            with torch.autocast("cuda", dtype=torch.bfloat16):
                out = net(b["x"], b["nadir"], sq)
            loss = F.cross_entropy(out["logits"].float().reshape(-1, 13), y.gather(1, sq).reshape(-1)) + 0.0 * out["blocked"].sum()
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_([p for g in groups for p in g["params"]], 1.0)
            opt.step()
            sched.step()
            tot += loss.item()
            step += 1
            seen += a.bs * a.k
            if (bi + 1) % 50 == 0:
                print(f"  ep {ep + 1} {bi + 1}/{len(dl)} loss {tot / (bi + 1):.3f} {seen / (time.time() - t_start):.0f} crops/s", flush=True)
            if a.max_steps and step >= a.max_steps:
                r = {"arch": a.arch, "steps": step, "bs": a.bs, "k": a.k, "crops_per_s": seen / (time.time() - t_start), "boards_per_s": step * a.bs / (time.time() - t_start),
                     "sec": time.time() - t_start, "peak_gb": torch.cuda.max_memory_allocated() / 1e9, "gpu": torch.cuda.get_device_name(), "train_boards": len(tr), "grad_ckpt": a.grad_ckpt, "workers": a.workers, "final_loss": tot / (bi + 1)}
                json.dump(r, open(os.path.join(a.out, "pilot.json"), "w"))
                print("PILOT", json.dumps(r))
                return
        L, Y = val_logits(net, dv)
        pred = L.argmax(-1)
        rec = {"epoch": ep + 1, "train": tot / len(dl), "val_sq_acc": float((pred == Y).mean()), "val_exact": float((pred == Y).all(1).mean()), "sec": time.time() - t_start}
        hist.append(rec)
        print(json.dumps(rec), flush=True)
        if rec["val_sq_acc"] > best:
            best = rec["val_sq_acc"]
            best_state = {k: v.detach().to("cpu", copy=True) for k, v in net.state_dict().items()}
            np.savez_compressed(os.path.join(a.out, "val_logits.npz"), logits=L, y=Y, groups=np.array([v["group"] for v in va]))
        if not a.max_steps:
            torch.save({"net": net.state_dict(), "opt": opt.state_dict(), "sched": sched.state_dict(), "epoch": ep + 1, "hist": hist, "best": best, "best_state": best_state, "step": step}, rp + ".tmp")
            os.replace(rp + ".tmp", rp)
            if a.stop_after_epoch and ep + 1 >= a.stop_after_epoch:
                print("stop_after_epoch reached", flush=True)
                return
    torch.save({k: v.half() if v.is_floating_point() else v for k, v in best_state.items()}, os.path.join(a.out, "squares13.pt"))
    json.dump({"args": vars(a), "history": hist, "n_train": len(tr), "gpu": torch.cuda.get_device_name()}, open(os.path.join(a.out, "history.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
