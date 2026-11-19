# ruff: noqa: SIM115
"""ONE recipe to fine-tune any trunk of bbnets.ZOO on per-square upright crops (issue #58).
  python train.py --arch dinov2_b --out OUT [--lora 16] [--k 24] [--epochs 3] [--root /content/repo] [--items extra.json ...]
Data = ChessReD2K train photos (GT corners) + validated video frames (items json: {id,path,corners,y,f}); validation = ChessReD val + items_cls_val.
ChessQ, Fenit, Kripner and the held-out videos are never read. Per step: B boards, K squares per board (up to K*2/3 occupied, the rest empty), bf16.
Best epoch by val per-square 13-class accuracy (full 64 squares, side rule 'lum'). Output: OUT/squares.pt (fp16 state dict, LoRA merged, loads into
bbnets.BackboneNet / `--arch bb:<name>` scorers), OUT/history.json (incl. crops/s, peak memory, wall time)."""
import argparse
import json
import os
import sys
import time

import numpy as np
import torch
import torch.nn.functional as F
from torch.utils.data import DataLoader

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "real"), os.path.join(HERE, "..", "real", "stress")]


def pair_loss(emb, side, usable, scale, bias):
    cos = emb @ emb.transpose(1, 2)
    same = (side[:, :, None] == side[:, None, :]).float()
    K = emb.shape[1]
    m = usable[:, :, None] & usable[:, None, :] & ~torch.eye(K, dtype=torch.bool, device=emb.device)[None]
    l_ = F.binary_cross_entropy_with_logits(scale * cos + bias, same, reduction="none")
    return (l_ * m).sum() / m.sum().clamp(min=1)


def losses(out, typ, side, lum, w, scale, bias):
    ce = F.cross_entropy(out["type"].reshape(-1, 7), typ.reshape(-1), weight=w)
    usable = typ > 0
    l_pair = pair_loss(out["emb"], side, usable, scale, bias)
    l_lum = (F.smooth_l1_loss(out["lum"], lum, reduction="none", beta=0.1) * usable).sum() / usable.sum().clamp(min=1)
    l_occ = F.binary_cross_entropy_with_logits(out["occ"], torch.zeros_like(out["occ"]))
    return ce + 0.5 * l_pair + 2.0 * l_lum + 0.3 * l_occ


def pick_squares(typ, K, frac_occ=2 / 3):
    """(B,64) types -> (B,K) indices: up to K*frac_occ occupied squares, the rest empty (random)"""
    r = torch.rand(typ.shape, device=typ.device)
    occ = typ > 0
    key = torch.where(occ, r, r + 1.0)  # occupied first
    n_occ = occ.sum(1).clamp(max=int(K * frac_occ))
    idx_o = key.argsort(1)[:, :K]
    key_e = torch.where(~occ, r, r + 1.0)
    idx_e = key_e.argsort(1)[:, :K]
    ar = torch.arange(K, device=typ.device)[None]
    return torch.where(ar < n_occ[:, None], idx_o, idx_e)


@torch.no_grad()
def val_squares(model, dl):
    from sides import assign_sides

    model.eval()
    ok = n = 0
    for b in dl:
        with torch.autocast("cuda", dtype=torch.bfloat16):
            out = model(b["x"].cuda(), b["nadir"].cuda())
        pt = out["type"].argmax(-1).cpu().numpy()
        emb, lum = out["emb"].float().cpu().numpy(), out["lum"].float().cpu().numpy()
        typ, side = b["type"].numpy(), b["side"].numpy()
        for i in range(len(typ)):
            ps, _ = assign_sides(emb[i], pt[i] > 0, lum[i], np.zeros(64), "lum")
            ok += ((pt[i] == typ[i]) & ((typ[i] == 0) | (ps == side[i]))).sum()
            n += 64
    return ok / n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arch", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--root", default=".", help="repo root holding data/ (cwd is changed to it; Colab: /content/repo)")
    ap.add_argument("--items", nargs="*", default=["data/pieces/multiset/items_cls_train.json"], help="extra train frames (json lists); #59 scaled-up sets go here")
    ap.add_argument("--manifest", nargs="*", default=None, help="#59 combined manifests (jsonl rows: path, corners, labels, f); REPLACES the ChessReD split + --items. Paths are relative to --image_root")
    ap.add_argument("--val_manifest", default=None)
    ap.add_argument("--image_root", default="data/chess_data", help="folder that holds images/... of the manifests (Drive chess_data/images copied to <image_root>/images)")
    ap.add_argument("--val_items", default="data/pieces/multiset/items_cls_val.json")
    ap.add_argument("--epochs", type=int, default=3)
    ap.add_argument("--bs", type=int, default=8, help="boards per step")
    ap.add_argument("--k", type=int, default=24, help="squares per board per step")
    ap.add_argument("--lr_head", type=float, default=1e-3)
    ap.add_argument("--lr_bb", type=float, default=5e-5, help="trunk lr at the top block")
    ap.add_argument("--llrd", type=float, default=0.85)
    ap.add_argument("--lora", type=int, default=0, help="LoRA rank on the trunk linears (0 = full fine-tune)")
    ap.add_argument("--grad_ckpt", action="store_true")
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--auto", action="store_true", help="probe at start: gradient checkpointing OFF if the step fits in <= 85%% of GPU memory (about 30%% faster), else ON; workers = vCPU count. The recipe (boards per step, K, lr) is NOT changed.")
    ap.add_argument("--save_best", action="store_true", help="write squares_partial.pt whenever val improves (not for LoRA)")
    ap.add_argument("--max_steps", type=int, default=0, help="timing pilot: stop after this many steps")
    ap.add_argument("--limit_boards", type=int, default=0)
    a = ap.parse_args()
    os.chdir(a.root)
    from bbnets import BackboneNet, param_groups
    from data_real import RealIndex, RealSquareDataset

    torch.manual_seed(0)
    idx = RealIndex()
    def rows(f):  # manifest jsonl -> the item dicts RealSquareDataset takes
        out = []
        for ln in open(f):
            r = json.loads(ln)
            it = {"id": r.get("crop_id", r["path"]), "path": os.path.join(a.image_root, r["path"]), "corners": r["corners"], "y": r["labels"]}
            if r.get("f"):
                it["f"] = r["f"]
            out.append(it)
        return out

    if a.manifest:
        tr = [it for f in a.manifest for it in rows(f)]
        va = rows(a.val_manifest) if a.val_manifest else list(idx.split("val")) + json.load(open(a.val_items))
    else:
        tr = list(idx.split("train")) + [it for f in a.items for it in json.load(open(f))]
        va = list(idx.split("val")) + json.load(open(a.val_items))
    if a.limit_boards:
        tr = tr[:: max(1, len(tr) // a.limit_boards)]
    print(f"{a.arch}: train {len(tr)} boards, val {len(va)}, cpus {os.cpu_count()}, workers {a.workers}", flush=True)
    os.makedirs(a.out, exist_ok=True)
    if a.auto:
        a.workers = os.cpu_count() or a.workers
    dl = DataLoader(RealSquareDataset(idx, tr, True), batch_size=a.bs, shuffle=True, drop_last=True, num_workers=a.workers, persistent_workers=True, prefetch_factor=4)
    dv = DataLoader(RealSquareDataset(idx, va, False), batch_size=4, num_workers=min(a.workers, 4))
    net = BackboneNet(a.arch, pretrained=True, grad_ckpt=a.grad_ckpt).cuda()
    if a.lora:
        from peft import LoraConfig, get_peft_model

        cfg = LoraConfig(r=a.lora, lora_alpha=2 * a.lora, target_modules=r".*\.(qkv|q_proj|k_proj|v_proj|proj|fc1|fc2|w12|w3|fc|pwconv1|pwconv2)", lora_dropout=0.0)
        net.bb = get_peft_model(net.bb, cfg)  # trunk base weights frozen, adapters train; head always trains
        net.bb.print_trainable_parameters()
    if a.auto:
        tot = torch.cuda.get_device_properties(0).total_memory
        for ck in (False, True):
            net.bb.set_grad_checkpointing(ck) if hasattr(net.bb, "set_grad_checkpointing") else None
            torch.cuda.reset_peak_memory_stats()
            try:
                net.train()
                cv = torch.randn(a.bs, 3, 640, 640, device="cuda")
                nd = torch.tensor([[320.0, 1e4, 40.0]] * a.bs, device="cuda")
                with torch.autocast("cuda", dtype=torch.bfloat16):
                    o = net(cv, nd, torch.randint(0, 64, (a.bs, a.k), device="cuda"))
                sum(v.float().sum() for v in o.values()).backward()
                peak = torch.cuda.max_memory_allocated()
                net.zero_grad(set_to_none=True)
                print(f"auto: grad_ckpt={ck}: peak {peak / 1e9:.1f} of {tot / 1e9:.1f} GB", flush=True)
                if peak <= 0.85 * tot:
                    break
            except torch.OutOfMemoryError:
                net.zero_grad(set_to_none=True)
                torch.cuda.empty_cache()
                print(f"auto: grad_ckpt={ck}: OOM", flush=True)
        print(f"auto: using grad_ckpt={ck}, workers={a.workers}", flush=True)
    n_train = sum(p.numel() for p in net.parameters() if p.requires_grad) / 1e6
    if a.lora:  # adapters at 10x the full-FT trunk lr, no layer decay
        groups = [{"params": [p for n, p in net.named_parameters() if p.requires_grad and not n.startswith("bb.")], "lr": a.lr_head},
                  {"params": [p for n, p in net.named_parameters() if p.requires_grad and n.startswith("bb.")], "lr": a.lr_bb * 10}]
    else:
        groups = param_groups(net, a.lr_head, a.lr_bb, a.llrd)
    w = torch.tensor([0.5, 1, 1.5, 1.5, 1.2, 1.5, 1.5]).cuda()
    scale, bias = torch.nn.Parameter(torch.tensor(6.0).cuda()), torch.nn.Parameter(torch.tensor(-2.0).cuda())
    groups.append({"params": [scale, bias], "lr": a.lr_head})
    opt = torch.optim.AdamW(groups, weight_decay=1e-4)
    total = a.epochs * len(dl)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, [g["lr"] for g in groups], total_steps=total, pct_start=0.1)
    best, hist, step, t_start, crops_seen = -1, [], 0, time.time(), 0
    best_state = None
    for ep in range(a.epochs):
        net.train()
        t0, tot = time.time(), 0.0
        for bi, b in enumerate(dl):
            b = {k: v.cuda(non_blocking=True) for k, v in b.items()}
            sq = pick_squares(b["type"], a.k)
            g = lambda t: t.gather(1, sq)  # noqa: E731
            with torch.autocast("cuda", dtype=torch.bfloat16):
                out = net(b["x"], b["nadir"], sq)
            loss = losses({k: v.float() for k, v in out.items()}, g(b["type"]), g(b["side"]), g(b["lum"]), w, scale, bias)
            opt.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_([p for gr in groups for p in gr["params"]], 1.0)
            opt.step()
            sched.step()
            tot += loss.item()
            step += 1
            crops_seen += a.bs * a.k
            if (bi + 1) % 100 == 0:
                print(f"  ep {ep + 1} {bi + 1}/{len(dl)} loss {tot / (bi + 1):.3f} {crops_seen / (time.time() - t_start):.0f} crops/s", flush=True)
            if a.max_steps and step >= a.max_steps:
                break
        if a.max_steps and step >= a.max_steps:
            json.dump({"arch": a.arch, "steps": step, "bs": a.bs, "k": a.k, "crops_per_s": crops_seen / (time.time() - t_start), "sec": time.time() - t_start,
                       "peak_gb": torch.cuda.max_memory_allocated() / 1e9, "train_params_M": n_train, "boards": len(tr), "gpu": torch.cuda.get_device_name()},
                      open(os.path.join(a.out, "pilot.json"), "w"))
            print("PILOT", open(os.path.join(a.out, "pilot.json")).read())
            return
        acc = val_squares(net, dv)
        rec = {"epoch": ep + 1, "train": tot / len(dl), "val_acc13": float(acc), "sec": time.time() - t0}
        hist.append(rec)
        print(json.dumps(rec), flush=True)
        if acc > best:
            best = acc
            best_state = {k: v.detach().to("cpu", copy=True) for k, v in net.state_dict().items()}
            if a.save_best:  # preemption/deadline insurance: the best epoch so far is on disk (Drive) even if the run is stopped
                torch.save({k: v.half() if v.is_floating_point() else v for k, v in best_state.items()}, os.path.join(a.out, "squares_partial.pt"))
    net.load_state_dict(best_state)
    if a.lora:
        net.bb = net.bb.merge_and_unload()
    sd = {k: v.half() if v.is_floating_point() else v for k, v in net.state_dict().items()}
    torch.save(sd, os.path.join(a.out, "squares.pt"))
    json.dump({"args": vars(a), "history": hist, "best_val": float(best), "crops_per_s": crops_seen / (time.time() - t_start), "wall_s": time.time() - t_start,
               "peak_gb": torch.cuda.max_memory_allocated() / 1e9, "train_params_M": n_train, "n_train": len(tr), "gpu": torch.cuda.get_device_name()},
              open(os.path.join(a.out, "history.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
