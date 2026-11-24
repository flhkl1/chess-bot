"""Calibration of the 13-class reader on held-out REAL boards (val_logits.npz from train13.py: logits (N,64,13), y (N,64), groups (N,)).
Fits temperature T and a per-class bias b (the training sampler over-represents occupied squares, so the class prior is shifted):
    p = softmax(logits / T + b)
by minimising NLL on FIT groups, and reports on DISJOINT groups (split by group id, so videos/sessions never straddle fit and eval).
Reports: ECE (15 bins), reliability, per-square NLL before/after, the board-level risk-coverage curve using
board_conf = prod_sq max_class p (naive-Bayes board confidence), and the gate row: boards with board_conf >= 0.99,
how many, how many exact, Clopper-Pearson 95% upper bound of the failure rate.
  python calibrate.py val_logits.npz out.json"""
import json, sys
import numpy as np
import torch
from scipy.stats import beta


def softmax(x):
    e = np.exp(x - x.max(-1, keepdims=True))
    return e / e.sum(-1, keepdims=True)


def fit(logits, y, bias=True, iters=200):
    L = torch.tensor(logits.reshape(-1, 13), dtype=torch.float64)
    Y = torch.tensor(y.reshape(-1))
    logT = torch.zeros(1, dtype=torch.float64, requires_grad=True)
    b = torch.zeros(13, dtype=torch.float64, requires_grad=bias)
    ps = [logT] + ([b] if bias else [])
    opt = torch.optim.LBFGS(ps, lr=0.5, max_iter=iters)

    def closure():
        opt.zero_grad()
        l = torch.nn.functional.cross_entropy(L / logT.exp() + b, Y)
        l.backward()
        return l
    opt.step(closure)
    return float(logT.exp()), b.detach().numpy()


def apply(logits, T, b):
    return softmax(logits / T + b)


def ece(conf, ok, bins=15):
    edges = np.linspace(0, 1, bins + 1)
    e, rel = 0.0, []
    for lo, hi in zip(edges[:-1], edges[1:]):
        s = (conf > lo) & (conf <= hi)
        if s.any():
            e += s.mean() * abs(conf[s].mean() - ok[s].mean())
            rel.append([float(conf[s].mean()), float(ok[s].mean()), int(s.sum())])
    return float(e), rel


def cp_upper(k, n, a=0.05):
    return float("nan") if n == 0 else (1.0 if k >= n else float(beta.ppf(1 - a / 2, k + 1, n - k)))


def report(P, y):
    pred = P.argmax(-1)
    top = P.max(-1)
    ok = pred == y
    e, rel = ece(top.ravel(), ok.ravel())
    nll = float(-np.log(np.clip(np.take_along_axis(P, y[..., None], -1), 1e-12, 1)).mean())
    bc = np.exp(np.log(np.clip(top, 1e-12, 1)).sum(1))
    ex = ok.all(1)
    out = {"n_boards": int(len(y)), "sq_acc": float(ok.mean()), "exact_boards": float(ex.mean()), "nll": nll, "ece": e, "reliability": rel, "gate": {}}
    for thr in (0.5, 0.9, 0.95, 0.99):
        s = bc >= thr
        out["gate"][str(thr)] = {"declared": int(s.sum()), "coverage": float(s.mean()), "failures": int((s & ~ex).sum()),
                                 "exact_among_declared": float(ex[s].mean()) if s.any() else None, "fail_cp95_upper": cp_upper(int((s & ~ex).sum()), int(s.sum()))}
    # per-square tail: P(correct | p > 0.99) and its error rate (needed 1e-4 for a 99% board)
    t = top > 0.99
    out["tail_p>0.99"] = {"squares": int(t.sum()), "error_rate": float((~ok[t]).mean()) if t.any() else None, "errors": int((~ok[t]).sum())}
    return out


def run(path, out=None, seed=0):
    d = np.load(path, allow_pickle=True)
    L, y, g = d["logits"], d["y"], d["groups"].astype(str)
    ug = np.unique(g)
    rng = np.random.default_rng(seed)
    rng.shuffle(ug)
    fit_g = set(ug[: len(ug) // 2])
    m = np.array([x in fit_g for x in g])
    res = {"n_groups": int(len(ug)), "fit_boards": int(m.sum()), "eval_boards": int((~m).sum())}
    res["uncalibrated_eval"] = report(softmax(L[~m]), y[~m])
    for name, bias in (("T_only", False), ("T_plus_class_bias", True)):
        T, b = fit(L[m], y[m], bias)
        res[name] = {"T": T, "bias": b.tolist(), "eval": report(apply(L[~m], T, b), y[~m])}
    if out:
        json.dump(res, open(out, "w"), indent=1)
    return res


if __name__ == "__main__":
    r = run(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None)
    for k in ("uncalibrated_eval", "T_only", "T_plus_class_bias"):
        v = r[k] if k == "uncalibrated_eval" else r[k]["eval"]
        print(k, {a: v[a] for a in ("n_boards", "sq_acc", "exact_boards", "nll", "ece")}, "gate.99", v["gate"]["0.99"], "T", r[k].get("T"))


# ------------------------------------------------------------------------------------------------ view-aware (elevation) calibration
ELEV_BINS = [(0, 45), (45, 60), (60, 75), (75, 91)]  # camera elevation above the board centre, degrees (from the 4 corners: pose.focal_elev)


def elevation_bin(el):
    return next(k for k, (lo, hi) in enumerate(ELEV_BINS) if lo <= el < hi) if el < 90 else len(ELEV_BINS) - 1


def fit_elevation_temperatures(boards, T0, bias, min_boards=2, min_squares=150):
    """boards: iterable of dicts {el: camera elevation (deg), L: (64,13) logits, y: (64,) labels, -1 = hidden}, FIT boards only.
    One extra temperature tau per elevation bin on top of the global calibration: z = L / T0 + bias, P = softmax(z / tau_bin). A bin with fewer than
    min_boards boards or min_squares labelled squares gets NO tau (None): it keeps the global calibration and is flagged untrusted by apply_view_aware."""
    boards = list(boards)
    tau, nb = {}, {}
    for k in range(len(ELEV_BINS)):
        g = [b for b in boards if elevation_bin(b["el"]) == k]
        nb[str(k)] = len(g)
        L = np.concatenate([b["L"][b["y"] >= 0] for b in g]) if g else np.zeros((0, 13))
        y = np.concatenate([b["y"][b["y"] >= 0] for b in g]) if g else np.zeros(0, int)
        if len(g) < min_boards or len(y) < min_squares:
            tau[str(k)] = None
            continue
        lt = torch.zeros(1, dtype=torch.float64, requires_grad=True)
        zt = torch.tensor(L / T0 + np.asarray(bias), dtype=torch.float64)
        yt = torch.tensor(y)
        opt = torch.optim.LBFGS([lt], lr=0.5, max_iter=100)

        def closure():
            opt.zero_grad()
            l = torch.nn.functional.cross_entropy(zt / lt.exp(), yt)
            l.backward()
            return l
        opt.step(closure)
        tau[str(k)] = float(lt.exp().item())
    return {"tau": tau, "fit_boards": nb, "T_global": float(T0), "bins_deg": ELEV_BINS,
            "note": "first estimate: fitted on the 17 fit-half human boards only (5/6/6/0 per bin); re-fit when percep-data's near-overhead boards arrive, keeping the held-out rule"}


def apply_view_aware(L, elevation, params, T0, bias):
    """Calibrated probabilities for one view. elevation None -> exactly the global calibration (bit-identical to apply()).
    A bin without a fitted temperature (the >= 75 degree bin today) uses the global T0 and is reported untrusted:
    info = {bin, trusted, reason}; callers must not certify from an untrusted view (send it to the wrist probe)."""
    if elevation is None:
        return apply(L, T0, bias), {"bin": None, "trusted": True, "reason": "global calibration"}
    k = elevation_bin(float(elevation))
    tau = (params.get("tau") or {}).get(str(k))
    if tau is None:
        return apply(L, T0, bias), {"bin": k, "trusted": False, "reason": "uncalibrated: probe"}
    return softmax((np.asarray(L) / T0 + np.asarray(bias)) / tau), {"bin": k, "trusted": True, "reason": "per-elevation temperature (first estimate)"}
