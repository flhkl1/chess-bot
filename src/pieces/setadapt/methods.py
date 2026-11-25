"""Set-adaptation methods on cached per-square features (cb-9r03). Everything here works on arrays written by extract.py.

Posteriors are (64, 13) probabilities in chess-square order (a1 = 0); class 0 empty, 1..6 white PNBRQK, 7..12 black pnbrqk.
Each method returns a dict {name: probs} for ONE query board given the episode support. Fusion with the base reader is log-linear:
    log p = log p_base + w * log p_method      (w chosen on tune episodes only; w = 0 is the baseline)
Classes absent from the support get delta of the method's mass redistributed from the base posterior, so a mid-game support that lacks a queen falls back to the base reader for queens.
"""
import json, os
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

CALIB = os.path.expanduser("~/.cache/claude-scratch/percep-model/out/calib_B_full.json")
CKPT = os.path.expanduser("~/.cache/claude-scratch/percep-model/train13_B_full/squares13.pt")
DELTA = 0.02


def softmax(x, axis=-1):
    e = np.exp(x - x.max(axis, keepdims=True))
    return e / e.sum(axis, keepdims=True)


def calibrated(logits):
    c = json.load(open(CALIB))["T_plus_class_bias"]
    return softmax(logits / c["T"] + np.asarray(c["bias"]))


class Feats:
    """Memmapped arrays of one extract.py run + id -> view indices."""

    def __init__(self, prefix, keys=("logits", "h", "f", "g", "gray")):
        self.meta = json.load(open(prefix + ".meta.json"))
        self.a = {k: np.load(f"{prefix}.{k}.npy", mmap_mode="r") for k in keys if os.path.exists(f"{prefix}.{k}.npy")}
        self.clean, self.aug, self.y = {}, {}, {}
        for i, m in enumerate(self.meta):
            if m["aug"] == 0:
                self.clean[m["id"]] = i
                self.y[m["id"]] = np.array(m["y"]) if m.get("y") is not None else None
            else:
                self.aug.setdefault(m["id"], []).append(i)
        self._p0 = {}

    def base_probs(self, bid):
        if bid not in self._p0:
            self._p0[bid] = calibrated(np.asarray(self.a["logits"][self.clean[bid]], np.float32))
        return self._p0[bid]

    def get(self, key, bid, aug=False):
        idx = [self.clean[bid]] + (self.aug.get(bid, []) if aug else [])
        return np.asarray(self.a[key][idx], np.float32)  # (V,64,D)


def l2n(x):
    return x / (np.linalg.norm(x, axis=-1, keepdims=True) + 1e-8)


def with_fallback(p_m, present, p_base):
    """p_m: (64,13) over present classes (zeros elsewhere). Add DELTA of the base posterior restricted to the absent classes."""
    absent = np.ones(13, bool)
    absent[list(present)] = False
    out = (1 - DELTA * absent.any()) * p_m
    if absent.any():
        pb = p_base * absent[None]
        pb = pb / (pb.sum(1, keepdims=True) + 1e-12)
        out = out + DELTA * pb
    return out


def class_max(sim, ys):
    """sim (64q, Ns) similarities; ys (Ns,) support classes -> (64q,13) max similarity per class, -inf when absent."""
    out = np.full((sim.shape[0], 13), -np.inf, np.float32)
    for c in np.unique(ys):
        out[:, c] = sim[:, ys == c].max(1)
    return out


def sims_to_probs(score, tau):
    present = np.isfinite(score).any(0)
    s = np.where(np.isfinite(score), score, -1e9)
    return softmax(s / tau), set(np.nonzero(present)[0].tolist())


# ------------------------------------------------------------------ template matching (classical NCC, multi-scale)
def ncc_bank(gray, scales=(0.9, 1.0, 1.12), shifts=(-3, 0, 3)):
    """gray (64,48,36) uint8 -> normalised templates (V*64, 1728) with V scale/shift variants of every support square."""
    g = torch.from_numpy(np.asarray(gray, np.float32))[:, None] / 255.0
    outs = []
    for s in scales:
        for dx in shifts:
            for dy in shifts:
                th = torch.tensor([[1 / s, 0, dx * 2 / 36], [0, 1 / s, dy * 2 / 48]], dtype=torch.float32)[None].repeat(g.shape[0], 1, 1)
                grid = F.affine_grid(th, g.shape, align_corners=False)
                outs.append(F.grid_sample(g, grid, padding_mode="border", align_corners=False))
    t = torch.stack(outs, 0).flatten(2)  # (V,64,1728)
    t = t - t.mean(-1, keepdim=True)
    return F.normalize(t, dim=-1).numpy()


def ncc_scores(q_gray, bank, ys):
    q = torch.from_numpy(np.asarray(q_gray, np.float32)).flatten(1) / 255.0
    q = F.normalize(q - q.mean(1, keepdim=True), dim=-1).numpy()  # (64,1728)
    V = bank.shape[0]
    sim = np.einsum("qd,vsd->qvs", q, bank).max(1)  # best scale/shift per support square -> (64q,64s)
    return class_max(sim, ys)


def template_ncc(sup, qry, tau):
    ys = sup["y"]
    sc = ncc_scores(qry["gray"][0], sup["ncc_bank"], ys)
    return sims_to_probs(sc, tau)


def template_feat(sup, qry, tau):
    """Generic DINOv2 patch feature (not chess-tuned) cosine, max over support squares of the class."""
    sim = l2n(qry["g"][0]) @ l2n(sup["g"][0]).T
    return sims_to_probs(class_max(sim, sup["y"]), tau)


# ------------------------------------------------------------------ one-shot / few-shot prototypes on the reader embedding h
def one_shot(sup, qry, tau):
    ys = sup["y"]
    protos = np.zeros((13, 512), np.float32)
    have = np.zeros(13, bool)
    for sq in range(64):  # fixed square order: first support square of each class
        c = ys[sq]
        if not have[c]:
            protos[c], have[c] = l2n(sup["h"][0][sq]), True
    sim = l2n(qry["h"][0]) @ protos.T
    sim = np.where(have[None], sim, -np.inf)
    return sims_to_probs(sim, tau)


def few_shot(sup, qry, tau):
    ys = sup["y"]
    H = l2n(sup["h_aug"])  # (V,64,512)
    protos = np.zeros((13, 512), np.float32)
    have = np.zeros(13, bool)
    for c in np.unique(ys):
        protos[c] = l2n(H[:, ys == c].reshape(-1, 512).mean(0))
        have[c] = True
    sim = l2n(qry["h"][0]) @ protos.T
    sim = np.where(have[None], sim, -np.inf)
    return sims_to_probs(sim, tau)


# ------------------------------------------------------------------ test-time training of the head (trunk frozen, cached features f)
class HeadNet(nn.Module):
    def __init__(self):
        super().__init__()
        self.l1, self.cls = nn.Linear(1536, 512), nn.Linear(512, 13)

    def forward(self, f):
        return self.cls(F.relu(self.l1(f)))


_BASE_HEAD = None


def base_head_state():
    global _BASE_HEAD
    if _BASE_HEAD is None:
        sd = torch.load(CKPT, map_location="cpu")
        _BASE_HEAD = {"l1.weight": sd["net.head.0.weight"].float(), "l1.bias": sd["net.head.0.bias"].float(),
                      "cls.weight": sd["net.cls.weight"].float(), "cls.bias": sd["net.cls.bias"].float()}
    return _BASE_HEAD


def ttt_fit(sup, steps=50, lam=1e-2, lr=1e-3, dev="cpu"):
    """Fine-tune head (1536->512->13) on the support squares (clean + augmented views) with L2-SP toward the base head."""
    torch.manual_seed(0)
    net = HeadNet().to(dev)
    net.load_state_dict(base_head_state())
    ref = [p.detach().clone() for p in net.parameters()]
    X = torch.from_numpy(sup["f_aug"].reshape(-1, 1536)).to(dev)
    Y = torch.from_numpy(np.tile(sup["y"], sup["f_aug"].shape[0])).long().to(dev)
    cnt = torch.bincount(Y, minlength=13).float()
    w = (1.0 / cnt.clamp(min=1)).where(cnt > 0, torch.zeros_like(cnt))
    w = w / w[cnt > 0].mean()  # class-balanced
    opt = torch.optim.Adam(net.parameters(), lr=lr)
    for _ in range(steps):
        opt.zero_grad()
        loss = F.cross_entropy(net(X), Y, weight=w) + lam * sum(((p - r) ** 2).sum() for p, r in zip(net.parameters(), ref))
        loss.backward()
        opt.step()
    return net.eval()


@torch.no_grad()
def ttt_predict(net, qry, dev="cpu"):
    return net(torch.from_numpy(qry["f"][0]).to(dev)).cpu().numpy()


# ------------------------------------------------------------------ in-context model
class ICL(nn.Module):
    """Support tokens = [embedding h, label]; query tokens = [embedding h] (permutation-equivariant, no square index). Support attends to support only; queries attend to
    the support and to their own board. Trained episodically on training videos (see train_icl.py)."""

    def __init__(self, d=256, layers=4, heads=8, persquare=False):
        super().__init__()
        self.inp = nn.Sequential(nn.LayerNorm(512), nn.Linear(512, d))
        self.lab, self.typ = nn.Embedding(13, d), nn.Embedding(2, d)  # no square-position embedding: that would be a layout prior
        enc = nn.TransformerEncoderLayer(d, heads, 2 * d, 0.1, batch_first=True, norm_first=True)
        self.tf = nn.TransformerEncoder(enc, layers)
        self.out = nn.Sequential(nn.LayerNorm(d), nn.Linear(d, 13))
        m = torch.zeros(128, 128, dtype=torch.bool)
        m[:64, 64:] = True  # support tokens do not see queries
        if persquare:  # each query square sees only the support and itself: no board context, so no position statistics
            m[64:, 64:] = ~torch.eye(64, dtype=torch.bool)
        self.register_buffer("mask", m)

    def forward(self, hs, ys, hq, drop=None):
        """hs (B,64,512) support emb, ys (B,64) support labels, hq (B,64,512) query emb -> (B,64,13) query logits"""
        s = self.inp(hs) + self.lab(ys) + self.typ.weight[0]
        q = self.inp(hq) + self.typ.weight[1]
        kpm = None
        if drop is not None:  # (B,64) True = this support square is hidden from every token
            kpm = torch.cat([drop, torch.zeros_like(drop)], 1)
        x = self.tf(torch.cat([s, q], 1), mask=self.mask, src_key_padding_mask=kpm)
        return self.out(x[:, 64:])


@torch.no_grad()
def icl_logits(model, sup_h, sup_y, q_h, dev="cpu"):
    model.eval()
    hs = torch.from_numpy(np.asarray(sup_h, np.float32))[None].to(dev)
    ys = torch.from_numpy(np.asarray(sup_y)).long()[None].to(dev)
    hq = torch.from_numpy(np.asarray(q_h, np.float32))[None].to(dev)
    return model(hs, ys, hq)[0].float().cpu().numpy()


# ------------------------------------------------------------------ scoring
def board_stats(pred, y):
    """pred, y: (64,) class ids -> dict of counts for one board (y has no -1 here; hidden squares are filtered by the caller)."""
    occ = y > 0
    colour = lambda c: np.where(c == 0, -1, (c > 6).astype(int))
    typ = lambda c: np.where(c == 0, -1, (c - 1) % 6)
    ok = pred == y
    po = pred > 0
    both = occ & po
    col_only = both & (typ(pred) == typ(y)) & (colour(pred) != colour(y))
    typ_only = both & (typ(pred) != typ(y)) & (colour(pred) == colour(y))
    both_wrong = both & (typ(pred) != typ(y)) & (colour(pred) != colour(y))
    n_both = both.sum()
    # side flip: >= 60% of occupied-read squares have the wrong colour (and at least 4 pieces) -> the whole board's colours are swapped
    wrong_col = ((colour(pred) != colour(y)) & both).sum()
    flip = bool(n_both >= 4 and wrong_col >= 0.6 * n_both)
    return {"sq": int(ok.sum()), "n": int(len(y)), "occ": int(occ.sum()), "piece_ok": int((ok & occ).sum()), "exact": bool(ok.all()),
            "read_empty": int((occ & ~po).sum()), "empty_read_piece": int((~occ & po).sum()), "colour_only": int(col_only.sum()), "type_only": int(typ_only.sum()),
            "both_wrong": int(both_wrong.sum()), "flip": flip}


def ece(conf, correct, bins=15):
    edges = np.linspace(0, 1, bins + 1)
    e = 0.0
    for i in range(bins):
        m = (conf > edges[i]) & (conf <= edges[i + 1])
        if m.any():
            e += m.mean() * abs(correct[m].mean() - conf[m].mean())
    return float(e)


def swap_colour(y):
    """white <-> black labels (1..6 <-> 7..12), empty unchanged. Works on numpy and torch integer arrays."""
    return torch.where(y > 6, y - 6, torch.where(y > 0, y + 6, y)) if torch.is_tensor(y) else np.where(y > 6, y - 6, np.where(y > 0, y + 6, y))
