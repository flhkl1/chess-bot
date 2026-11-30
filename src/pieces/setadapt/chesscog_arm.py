"""chesscog-style fine-tune arm for set adaptation (cb-nza0). Pre-registered in docs/setadapt/design.md (addendum 2026-11-28).

Per set: restart from the base reader, fine-tune on the set's labelled start-position photo(s) (real photos, augmented), read the queries.
Fixed schedule, no validation, no checkpoint picking:
  iterations 1-40  : head (512-d layer + 13-way classifier) at lr 1e-3, trunk frozen
  iterations 41-100: head and whole DINOv2-B trunk at lr 1e-4 (lr/10)
Variants per set: main, noshear (ablation), swap (support colours swapped, control). Wrong-set control = main model of another set (pass 2).

  python chesscog_arm.py --ep EPDIR --items items_eval.json --out OUT --tier T1,T2 [--sets name,..] [--pilot]
Writes OUT/<episode>.npz (query ids, labels, logits per variant) and OUT/models/<episode>.pt (main model, for the wrong-set control)."""
import argparse, json, os, sys, time
import cv2, numpy as np, torch
import torch.nn.functional as F

HERE = os.path.dirname(os.path.abspath(__file__))
P = os.path.join(HERE, "..")
sys.path[:0] = [os.path.join(P, "reader2"), os.path.join(P, "backbones"), os.path.join(P, "real", "stress"), P, os.path.join(P, "..", "..")]
from data import canonical_quad, canvas_perm, photometric, warp_canvas
from pose import focal_elev, nadir_canvas
from train13 import Net13

CKPT = os.path.expanduser("~/.cache/claude-scratch/percep-model/train13_B_full/squares13.pt")
STEPS1, STEPS2, WARM = 40, 60, 5
LR_HEAD, LR_ALL = 1e-3, 1e-4
SHEAR, SCALE, SHIFT, JIT = 0.08, 0.06, 0.15, 0.012  # design.md: shear of board height, scale, translate (squares), corner jitter (squares)


def swap_colour(y):
    y = np.asarray(y)
    return np.where(y >= 7, y - 6, np.where(y >= 1, y + 6, y))


def perturb(c, rng, shear_on):
    """Corners (a1,h1,h8,a8) -> shear/scale/translate/jitter in board coordinates (orientation independent)."""
    c = np.asarray(c, float)
    u, v = (c[1] - c[0]) / 8, (c[3] - c[0]) / 8
    p = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], float)
    sh = rng.uniform(-SHEAR, SHEAR) if shear_on else 0.0
    p = p + np.stack([sh * (p[:, 1] - 4), np.zeros(4)], 1)
    p = (p - 4) * (1 + rng.uniform(-SCALE, SCALE)) + 4 + rng.uniform(-SHIFT, SHIFT, 2) + rng.normal(0, JIT, p.shape)
    return c[0] + p[:, :1] * u + p[:, 1:] * v


def canvas_of(im, c, K, rng=None, shear_on=True, photo=0.6):
    """-> canvas tensor (1,3,640,640) normalised like extract.py, nadir tensor, canvas->chess permutation."""
    cc = perturb(c, rng, shear_on) if rng is not None else c
    q, i = canonical_quad(cc)
    cv = warp_canvas(im, q)
    if rng is not None and photo:
        cv = photometric(cv, rng, photo)
    x = ((torch.from_numpy(cv).permute(2, 0, 1).float()[None] / 255.0 - 0.5) / 0.25)
    nad = torch.from_numpy(nadir_canvas(cc, K, q))[None]
    return x, nad, canvas_perm(i)


def load_item(it):
    im = cv2.imread(it["path"])
    if im is None:
        raise SystemExit(f"cannot read {it['path']}")
    h, w = im.shape[:2]
    c = np.asarray(it["corners"], float)
    f = it.get("f") or focal_elev(c, w, h)[0]
    K = np.array(it["K"]) if it.get("K") else np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
    return im, c, K


def crops_of(net, x, nad):
    n = net.net
    return n.cut_upright((x.cuda() * 0.25 + 0.5)[:, [2, 1, 0]].float(), nad.cuda())


def new_net(base_sd, grad_ckpt):
    net = Net13("dinov2_b", pretrained=False).cuda()
    net.load_state_dict(base_sd)
    if grad_ckpt:
        net.net.bb.set_grad_checkpointing(True)
    net.eval()  # BUG FIX 2026-11-29: Net13 starts in train mode; the head's Dropout(0.2) was active in the base and wrong-set reads (fit() switches to eval itself)
    return net


def fit(net, supports, shear_on, swap, seed, views, log, clean_p=0.0):
    """supports: list of (im, c, K, y). Fixed schedule; returns the loss list."""
    rng = np.random.default_rng(seed)
    torch.manual_seed(seed)
    n = net.net
    net.train()
    head = list(n.head.parameters()) + list(n.cls.parameters())
    allp = [p for p in net.parameters() if p.requires_grad]
    for p in allp:
        p.requires_grad_(True)
    scaler = torch.amp.GradScaler("cuda")
    losses = []
    for it in range(STEPS1 + STEPS2):
        if it == 0:
            for p in n.bb.parameters():
                p.requires_grad_(False)
            opt = torch.optim.AdamW(head, lr=LR_HEAD, weight_decay=1e-4)
            base_lr, t0 = LR_HEAD, 0
        elif it == STEPS1:
            for p in n.bb.parameters():
                p.requires_grad_(True)
            opt = torch.optim.AdamW([p for p in net.parameters() if p.requires_grad], lr=LR_ALL, weight_decay=1e-4)
            base_lr, t0 = LR_ALL, STEPS1
        for g in opt.param_groups:
            g["lr"] = base_lr * min(1.0, (it - t0 + 1) / WARM)
        opt.zero_grad(set_to_none=True)
        tot = 0.0
        for _ in range(views):  # gradient accumulation over views == one batch of `views` support views
            im, c, K, y = supports[int(rng.integers(len(supports)))]
            x, nad, perm = canvas_of(im, c, K, None if rng.random() < clean_p else rng, shear_on)  # clean_p > 0: v2 mixes in un-augmented views
            yy = swap_colour(y) if swap else np.asarray(y)
            lab = torch.from_numpy(yy[perm]).long().cuda()  # canvas cell -> chess square label
            with torch.autocast("cuda", dtype=torch.float16):
                with torch.set_grad_enabled(it >= STEPS1):
                    feat = n.features(crops_of(net, x, nad))
                logits = n.cls(n.head(feat.detach() if it < STEPS1 else feat))
            loss = F.cross_entropy(logits.float(), lab) / views
            scaler.scale(loss).backward()
            tot += loss.item()
        scaler.step(opt)
        scaler.update()
        losses.append(tot)
        if it % 20 == 0 or it == STEPS1 + STEPS2 - 1:
            log(f"  it {it} loss {tot:.4f}")
    net.eval()
    return losses


@torch.no_grad()
def read(net, canv):
    """canv: list of (x, nad, perm) -> (Q,64,13) raw logits in chess order."""
    net.eval()  # every read path runs in eval mode (dropout bug 2026-11-29); tests/test_setadapt_arm.py
    n, out = net.net, []
    for x, nad, perm in canv:
        with torch.autocast("cuda", dtype=torch.float16):
            lg = n.cls(n.head(n.features(crops_of(net, x, nad)))).float().cpu().numpy()
        b = np.zeros_like(lg)
        b[perm] = lg
        out.append(b)
    return np.stack(out)


def query_canvases(items_by_id, qids):
    out = []
    for q in qids:
        im, c, K = load_item(items_by_id[q])
        out.append(canvas_of(im, c, K, None))
    return out


def pick_queries(qids, cap, seed=0):
    qids = sorted(qids)
    if len(qids) <= cap:
        return qids
    r = np.random.default_rng(seed)
    return sorted(r.choice(qids, cap, replace=False).tolist())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ep", required=True)
    ap.add_argument("--items", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--tier", default="T1,T2")
    ap.add_argument("--sets", default=None, help="comma list of episode names (default: pre-registered benchmark)")
    ap.add_argument("--max_dist", type=int, default=8)
    ap.add_argument("--cap_fenit", type=int, default=100)
    ap.add_argument("--cap_video", type=int, default=40)
    ap.add_argument("--views", type=int, default=2)
    ap.add_argument("--no_ckpt", action="store_true")
    ap.add_argument("--clean_p", type=float, default=0.0, help="v2 (post-hoc, design.md): probability that a training view is the clean, un-augmented support view")
    ap.add_argument("--pass2_only", action="store_true")
    ap.add_argument("--reread", action="store_true", help="recompute logits_base and logits_wrong (eval mode) in existing outputs, then exit")
    ap.add_argument("--pilot", action="store_true", help="3+3 iterations on one set, print peak VRAM/time, write nothing")
    ap.add_argument("--episodes_file", default="episodes_eval.json")
    a = ap.parse_args()
    eps = json.load(open(f"{a.ep}/{a.episodes_file}"))
    items = {i["id"]: i for i in json.load(open(a.items))}
    tiers = a.tier.split(",")
    eps = [e for e in eps if e["tier"] in tiers and (e["tier"] != "T2" or e["dist_from_start"] <= a.max_dist)]
    if a.sets:
        eps = [e for e in eps if e["name"] in a.sets.split(",")]
    os.makedirs(f"{a.out}/models", exist_ok=True)
    base_sd = {k: v.float() if v.is_floating_point() else v for k, v in torch.load(CKPT, map_location="cpu").items()}
    t0 = time.time()
    log = lambda s: print(f"[{time.time() - t0:.0f}s] {s}", flush=True)
    if a.pilot:
        global STEPS1, STEPS2
        STEPS1, STEPS2 = 3, 3
        e = eps[0]
        net = new_net(base_sd, not a.no_ckpt)
        sup = [(*load_item(items[s])[:3], items[s]["y"]) for s in e["support"]]
        torch.cuda.reset_peak_memory_stats()
        fit(net, sup, True, False, 0, a.views, log)
        log(f"pilot peak VRAM {torch.cuda.max_memory_allocated() / 2**30:.2f} GiB (alloc), reserved {torch.cuda.max_memory_reserved() / 2**30:.2f} GiB")
        q = query_canvases(items, e["queries"][:4])
        read(net, q)
        log(f"pilot peak after read {torch.cuda.max_memory_allocated() / 2**30:.2f} GiB; ok")
        return
    if a.reread:
        for ei, e in enumerate(eps):
            outp = f"{a.out}/{e['name']}.npz"
            if not os.path.exists(outp):
                continue
            r = dict(np.load(outp))
            canv = query_canvases(items, [str(q) for q in r["qids"]])
            r["logits_base"] = read(new_net(base_sd, not a.no_ckpt), canv)
            o = next(eps[(ei + j) % len(eps)] for j in range(1, len(eps)) if eps[(ei + j) % len(eps)]["set_id"] != e["set_id"])
            sd = {k: v.float() if v.is_floating_point() else v for k, v in torch.load(f"{a.out}/models/{o['name']}.pt", map_location="cpu").items()}
            r["logits_wrong"] = read(new_net(sd, not a.no_ckpt), canv)
            r["wrong_from"] = np.array(o["name"])
            np.savez_compressed(outp, **r)
            log(f"reread {e['name']}")
            torch.cuda.empty_cache()
        return
    if not a.pass2_only:
        for ei, e in enumerate(eps):
            outp = f"{a.out}/{e['name']}.npz"
            if os.path.exists(outp):
                continue
            cap = a.cap_fenit if e["tier"] == "T1" else a.cap_video
            qids = pick_queries([q for q in e["queries"] if os.path.exists(items[q]["path"])], cap)  # a few images are missing on disk
            log(f"set {ei + 1}/{len(eps)} {e['name']} support {e['support']} queries {len(qids)}")
            sup = [(*load_item(items[s])[:3], items[s]["y"]) for s in e["support"]]
            canv = query_canvases(items, qids)
            res = {"qids": np.array(qids), "y": np.array([items[q]["y"] for q in qids]), "sup_y": np.array([items[s]["y"] for s in e["support"]])}
            net = new_net(base_sd, not a.no_ckpt)
            res["logits_base"] = read(net, canv)
            for name, shear_on, swap in (("main", True, False), ("noshear", False, False), ("swap", True, True)):
                net = new_net(base_sd, not a.no_ckpt)
                res[f"loss_{name}"] = np.array(fit(net, sup, shear_on, swap, 0, a.views, log, a.clean_p))
                res[f"logits_{name}"] = read(net, canv)
                if name == "main":
                    torch.save({k: v.half() if v.is_floating_point() else v for k, v in net.state_dict().items()}, f"{a.out}/models/{e['name']}.pt")
                del net
                torch.cuda.empty_cache()
            np.savez_compressed(outp, **res)
            log(f"saved {outp}")
    # pass 2: wrong-set control = main model of the next episode of a different set, read on this set's queries
    for ei, e in enumerate(eps):
        outp = f"{a.out}/{e['name']}.npz"
        if not os.path.exists(outp):
            continue
        r = dict(np.load(outp))
        if "logits_wrong" in r:
            continue
        o = next(eps[(ei + j) % len(eps)] for j in range(1, len(eps)) if eps[(ei + j) % len(eps)]["set_id"] != e["set_id"])
        net = new_net({k: v.float() if v.is_floating_point() else v for k, v in torch.load(f"{a.out}/models/{o['name']}.pt", map_location="cpu").items()}, not a.no_ckpt)
        r["logits_wrong"] = read(net, query_canvases(items, [str(q) for q in r["qids"]]))
        r["wrong_from"] = np.array(o["name"])
        np.savez_compressed(outp, **r)
        log(f"wrong-set control {e['name']} <- {o['name']}")
        del net
        torch.cuda.empty_cache()


if __name__ == "__main__":
    main()
