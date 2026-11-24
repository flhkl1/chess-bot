"""Fit and measure the orientation term (orientation.py) on boards of KNOWN orientation (rotation 0 is truth) from orient_dump.py.
Group-split (by video/source group) into fit and eval halves; the logistic weights are fitted on the fit half only.
  python fit_orientation.py out/orient_full out/calib.json weights_out.json"""
import json
import os
import sys

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(__file__))
import calibrate as C
import orientation as OR

base, calib, outp = sys.argv[1:4]
Z = np.load(base + ".npz")
M = json.load(open(base + ".meta.json"))
c = json.load(open(calib))["T_plus_class_bias"]
T, b = c["T"], np.array(c["bias"])
N = len(M)
P = C.apply(Z["logits"].reshape(-1, 64, 13), T, b).reshape(N, 4, 64, 13)
pred = P.argmax(-1)
top = P.max(-1)
conf = np.exp(np.log(np.clip(top, 1e-12, 1)).sum(-1))  # (N,4)
F = np.stack([OR.features(Z["gray"][i], pred[i]) for i in range(N)])  # (N,4,2)
src = np.array([m["src"] for m in M])
grp = np.array([f'{m["src"]}|{m["video"]}' for m in M])
ug = np.unique(grp)
rng = np.random.default_rng(0)
rng.shuffle(ug)
fit_g = set(ug[: len(ug) // 2])
fit = np.array([g in fit_g for g in grp])
# informative boards: a read where rotation changes the answer (some pair of rotations differs)
differs = np.array([any(not np.array_equal(pred[i, 0], pred[i, k]) for k in range(1, 4)) for i in range(N)])


def nll(w, idx):
    z = torch.tensor(F[idx], dtype=torch.float64) @ w
    return torch.nn.functional.cross_entropy(z, torch.zeros(len(idx), dtype=torch.long))


sel = np.where(fit & differs)[0]


def fit_w(mask):
    w = torch.zeros(2, dtype=torch.float64, requires_grad=True)
    opt = torch.optim.LBFGS([w], lr=0.5, max_iter=200)

    def closure():
        opt.zero_grad()
        wm = w * torch.tensor(mask, dtype=torch.float64)
        l = nll(wm, sel) + 1e-3 * (w ** 2).sum()
        l.backward()
        return l
    opt.step(closure)
    return (w.detach().numpy() * mask)


w_geo = fit_w(np.array([1.0, 0.0]))   # geometry only (default): parity weight, layout weight forced to 0
w_lay = fit_w(np.array([1.0, 1.0]))   # opt-in: parity + layout
res = {"weights_parity_layout": w_lay.tolist(), "weight_parity_geometry_only": float(w_geo[0]), "n_fit_boards": int(len(sel)), "n_boards": int(N)}
# strata that can fool the layout cue (true rotation is 0 for every board): few pieces, endgames, advanced pawns
Yall = np.array([m["y"] for m in M])
npieces = (Yall > 0).sum(1)
wp_rank = np.array([np.mean([k // 8 for k in np.where(y == 1)[0]]) if (y == 1).any() else np.nan for y in Yall])
bp_rank = np.array([np.mean([k // 8 for k in np.where(y == 7)[0]]) if (y == 7).any() else np.nan for y in Yall])
adv = (np.nan_to_num(wp_rank, nan=0) >= 4.0) | (np.nan_to_num(bp_rank, nan=9) <= 3.0)  # white pawns on average rank >= 5, or black pawns on average rank <= 4 (1-based)
STRATA = {"all": np.ones(N, bool), "few_pieces(<=6)": npieces <= 6, "endgame(<=12)": npieces <= 12, "advanced_pawns": adv, "endgame_or_advanced": (npieces <= 12) | adv}


def evaluate(mask, name, cfg="layout"):
    idx = np.where(mask & differs)[0]
    if len(idx) == 0:
        return None
    use = cfg == "layout"
    w = w_lay if use else w_geo
    pr = np.array([OR.orientation_probs(F[i], w, use_layout=use) for i in idx])
    acc = float((pr.argmax(1) == 0).mean()) if use else None  # geometry-only: 0 and 180 degrees tie exactly, argmax would pick index 0 = the truth by tie-break; not an accuracy
    ptrue = pr[:, 0]
    par_only = lay_only = pr
    # oriented confidence of each rotation's read; a "confident wrong read" = some rotation whose read differs from the true read has oriented conf >= 0.9
    n_conf_wrong = n_conf_right = n_decl = 0
    for i, p in zip(idx, pr):
        oc, best = OR.oriented_conf(conf[i], pred[i], p)
        wrong = [k for k in range(4) if not np.array_equal(pred[i, k], pred[i, 0]) and oc[k] >= 0.9]
        right = oc[0] >= 0.9
        n_conf_wrong += bool(wrong)
        n_conf_right += bool(right)
    # naive: board_conf alone (no orientation) >= 0.9 in more than one rotation with different reads
    naive_multi = int(sum(sum(1 for k in range(4) if conf[i, k] >= 0.9) > 1 and any(not np.array_equal(pred[i, 0], pred[i, k]) for k in range(1, 4)) for i in idx))
    bins = np.linspace(0, 1, 6)
    rel = []
    for lo, hi in zip(bins[:-1], bins[1:]):
        s = (ptrue >= lo) & (ptrue < hi + (1e-9 if hi == 1 else 0))
        if s.any():
            rel.append([float(ptrue[s].mean()), 1.0, int(s.sum())])  # P(true=0) vs outcome: here truth is rotation 0, so outcome = argmax==0 per row
    out = {"config": cfg, "n_boards": int(len(idx)), "orientation_acc_argmax": acc if use else "n/a (0/180 tie)", "mean_P_true": float(ptrue.mean()),
           "frac_true_or_180_in_top2": float(np.mean([(0 in np.argsort(-p)[:2]) and True for p in pr])),
           "boards_where_a_wrong_rotation_read_reaches_oriented_conf_0.9": int(n_conf_wrong), "boards_where_true_rotation_reaches_0.9": int(n_conf_right),
           "boards_naive_board_conf_>=0.9_in_>1_distinct_rotations": naive_multi}
    print(name, json.dumps(out))
    return out


for cfg in ("geometry", "layout"):
    res[f"{cfg}_eval_half"] = evaluate(~fit, f"eval[{cfg}]", cfg)
    res[f"{cfg}_by_src"] = {s: evaluate(~fit & (src == s), f"eval[{cfg}] {s}", cfg) for s in sorted(set(src))}
    res[f"{cfg}_strata_heldout"] = {k: evaluate(~fit & m, f"eval[{cfg}] stratum {k}", cfg) for k, m in STRATA.items()}
    res[f"{cfg}_strata_all_boards_in_sample_for_layout"] = {k: evaluate(m, f"ALL[{cfg}] stratum {k}", cfg) for k, m in STRATA.items()}
json.dump(res, open(outp, "w"), indent=1)
