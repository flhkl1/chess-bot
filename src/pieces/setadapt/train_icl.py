"""Episodic training of the in-context model (cb-9r03). Episodes = TRAINING videos (build_episodes.py TRAIN tier); features from extract.py
(--keep logits,h). Support = the board closest to the start (50%) or a random board of the same video (50%); query = another board of the video.
Checkpoint = best ICL-alone pieces-right on the TUNE videos (val; never test).
  python train_icl.py --feat DIR --ep DIR --out icl.pt [--steps 8000]"""
import argparse, json, sys, time, os
import numpy as np, torch, torch.nn.functional as F
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import methods as M


def load(prefix, ep_json):
    Fe = M.Feats(prefix, keys=("logits", "h"))
    eps = json.load(open(ep_json))
    H = torch.from_numpy(np.asarray(Fe.a["h"]))  # (V,64,512) fp16
    Y = torch.full((H.shape[0], 64), 0, dtype=torch.long)
    for bid, i in Fe.clean.items():
        Y[i] = torch.from_numpy(Fe.y[bid])
    E = []
    for e in eps:
        s = [Fe.clean[b] for b in e["support"] if b in Fe.clean]
        q = [Fe.clean[b] for b in e["queries"] if b in Fe.clean]
        if s and q:
            E.append((s[0], q))
    return H, Y, E


@torch.no_grad()
def eval_tune(model, H, Y, E, dev, swap=False):
    """pieces-right on the tune videos; swap=True flips white/black in BOTH support and query labels (only the support says which look is white)."""
    model.eval()
    ok = n = 0
    for s, qs in E:
        hs, ys = H[s:s + 1].float().to(dev), Y[s:s + 1].to(dev)
        if swap:
            ys = M.swap_colour(ys)
        for q in qs:
            pr = model(hs, ys, H[q:q + 1].float().to(dev)).argmax(-1)[0].cpu()
            yq = M.swap_colour(Y[q]) if swap else Y[q]
            occ = yq > 0
            ok += int((pr[occ] == yq[occ]).sum()); n += int(occ.sum())
    return ok / max(n, 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--feat", required=True); ap.add_argument("--ep", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--steps", type=int, default=8000); ap.add_argument("--bs", type=int, default=32); ap.add_argument("--lr", type=float, default=3e-4)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--persquare", action="store_true")
    ap.add_argument("--swap_p", type=float, default=0.0, help="prob. of swapping white/black labels of a whole episode (support and query)")
    ap.add_argument("--drop_max", type=float, default=0.0, help="max fraction of support squares hidden per episode")
    a = ap.parse_args()
    dev = "cuda"
    torch.manual_seed(a.seed); rng = np.random.default_rng(a.seed)
    Ht, Yt, Et = load(f"{a.feat}/train", f"{a.ep}/episodes_train.json")
    Hv, Yv, Ev = load(f"{a.feat}/tune", f"{a.ep}/episodes_tune.json")
    Ht = Ht.to(dev)
    Yt = Yt.to(dev)
    print(f"train episodes {len(Et)} boards {Ht.shape[0]}; tune episodes {len(Ev)}", flush=True)
    sd = float(Ht[:200].float().std())
    model = M.ICL(persquare=a.persquare).to(dev)
    opt = torch.optim.AdamW(model.parameters(), lr=a.lr, weight_decay=0.05)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, a.lr, total_steps=a.steps, pct_start=0.05)
    best, t0 = -1, time.time()
    for step in range(1, a.steps + 1):
        model.train()
        S, Q = [], []
        for _ in range(a.bs):
            s, qs = Et[rng.integers(len(Et))]
            pool = qs + [s]
            if rng.random() < 0.5:
                sup = s
            else:
                sup = pool[rng.integers(len(pool))]
            cand = [b for b in pool if b != sup]
            S.append(sup); Q.append(cand[rng.integers(len(cand))])
        hs, hq = Ht[S].float(), Ht[Q].float()
        hs = hs + 0.05 * sd * torch.randn_like(hs); hq = hq + 0.05 * sd * torch.randn_like(hq)
        ys, yq = Yt[S], Yt[Q]
        if a.swap_p > 0:
            sw = torch.from_numpy(rng.random(a.bs) < a.swap_p).to(dev)[:, None]
            ys, yq = torch.where(sw, M.swap_colour(ys), ys), torch.where(sw, M.swap_colour(yq), yq)
        drop = None
        if a.drop_max > 0:
            drop = torch.rand(a.bs, 64, device=dev) < (torch.rand(a.bs, 1, device=dev) * a.drop_max)
            drop[:, 0] = False
        loss = F.cross_entropy(model(hs, ys, hq, drop).flatten(0, 1), yq.flatten(), label_smoothing=0.02)
        opt.zero_grad(); loss.backward(); torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0); opt.step(); sched.step()
        if step % 500 == 0 or step == a.steps:
            acc0 = eval_tune(model, Hv, Yv, Ev, dev)
            acc1 = eval_tune(model, Hv, Yv, Ev, dev, swap=True) if a.swap_p > 0 else acc0
            acc = min(acc0, acc1)  # a model that ignores the support fails the swapped check
            print(f"step {step} loss {loss.item():.4f} tune pieces-right {acc0:.4f} colour-swapped {acc1:.4f} {time.time() - t0:.0f}s", flush=True)
            if acc > best:
                best = acc
                torch.save(model.state_dict(), a.out)
    print("best tune pieces-right", best, flush=True)


if __name__ == "__main__":
    main()
