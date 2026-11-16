# ruff: noqa: SIM115
"""Part 2 (issue #7): fit (T, colour slope, flag threshold) on TRAIN videos, evaluate the legal-move reader on the held-out TEST videos.
Pairs = consecutive fetched positions of one game; ply gap 1 = single move (the task), gap >= 2 = a jump (missing positions): used to measure the 'unexplained change' flag's hit rate.
Variants: all fetched frames (frames without a board count as failures) vs frames both accepted by the label validation; orientation of t+1 by corner alignment vs free (max over rotations).
  python run_rules.py"""
import json
import pickle
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, "src/pieces/rules")
sys.path.insert(0, "src/pieces/multiset")
import move_reader as MR
from label_frames import fen_labels

RP, M = "results/pieces/rules", "data/pieces/multiset"
acc_ids = {}
for ln in open(f"{M}/labels/cum_r2.jsonl"):
    r = json.loads(ln)
    acc_ids[r["id"]] = r["accepted"]


def prep(pairs):
    """per pair: rotation of t, legal-move label arrays, target labels (cached)"""
    out = []
    for a, b, ra, rb in pairs:
        if ra is None or rb is None:
            out.append({"a": a, "b": b, "fail": True})
            continue
        kt, agt = MR.rot_t(ra, a["fen"], 1.0)
        bd = MR.board_from(a["fen"], a["ply"])
        mv = MR.legal_moves(bd)
        Y = []
        for m in mv:
            b2 = bd.copy(stack=False)
            b2.push(m)
            Y.append(MR.labels_of(b2))
        Y = np.array(Y) if Y else np.zeros((0, 64), int)
        out.append({"a": a, "b": b, "ra": ra, "rb": rb, "kt": kt, "agt": agt, "Y": Y, "target": fen_labels(b["fen"]), "gap_ply": b["ply"] - a["ply"], "kn_align": MR.rot_next(ra, kt, rb)})
    return out


def score(p, T, col, free=False):
    if p.get("fail") or len(p["Y"]) == 0:
        return None
    best = None
    for kn in (range(4) if free else [p["kn_align"]]):
        P = MR.p13(p["rb"]["A"][kn], T, col)
        lp = np.log(P)
        ll = lp[np.arange(64)[None, :], p["Y"]].sum(1)
        i = int(ll.argmax())
        cand = (float(ll[i]), i, float(lp.max(1).sum()), bool((P.argmax(1) == p["target"]).all()), kn, ll)
        if best is None or cand[0] > best[0]:
            best = cand
    ll_best, i, unc, board_ok, kn, ll = best
    ok = bool((p["Y"][i] == p["target"]).all())
    # log-prob of the true move among the legal set (for fitting)
    tl = (p["Y"] == p["target"]).all(1)
    lse = np.log(np.exp(ll - ll.max()).sum()) + ll.max()
    Pb = MR.p13(p["rb"]["A"][kn], T, col)
    occ_diff = int(((Pb[:, 0] < 0.5) != (p["Y"][i] > 0)).sum())  # squares whose occupancy in the frame disagrees with the best legal move's position
    return {"ok": ok, "occ_diff": occ_diff, "gap": unc - ll_best, "board_ok": board_ok, "nll": float(lse - ll[tl].max()) if tl.any() else float("nan"), "true_legal": bool(tl.any())}


def load(src, split, videos=None):
    return prep(MR.load_pairs(src, split, videos))


if __name__ == "__main__":
    # ---------- fit on train calibration videos
    train = []
    for src in ("yunker", "chessflow"):
        vids = set(json.load(open(f"{M}/rows/{src}_calib_videos.json")))
        train += load(src, "train", vids)
    single = [p for p in train if not p.get("fail") and p["gap_ply"] == 1]
    print("train calibration: pairs", len(train), "single-ply with boards", len(single))
    grid = []
    for T in (0.7, 1.0, 1.5, 2.0, 3.0, 5.0):
        for col in (4, 8, 15, 30):
            rs = [score(p, T, col) for p in single]
            rs = [r for r in rs if r]
            grid.append((np.mean([r["ok"] for r in rs]), -np.nanmean([r["nll"] for r in rs]), T, col))
    grid.sort(reverse=True)
    acc_, _, T, col = grid[0]
    print("fit: T", T, "colour slope", col, "train top-1", round(acc_, 4), "(next:", [(round(g[0], 4), g[2], g[3]) for g in grid[1:3]], ")")
    rs = [score(p, T, col) for p in single]
    gaps = np.array([r["gap"] for r in rs if r])
    taus = {q: float(np.quantile(gaps, q)) for q in (0.90, 0.95, 0.99)}
    print("flag thresholds (quantiles of the gap on true train moves):", taus)
    od = np.array([r["occ_diff"] for r in rs if r])
    kocc = {}
    for k in (1, 2, 3):
        kocc[k] = float((od >= k).mean())
    print("train: share of true moves with occupancy disagreement >= k squares:", kocc)
    kmin = next((k for k in (1, 2, 3, 4) if (od >= k).mean() <= 0.05), 4)
    print("occupancy-flag threshold (smallest k with <= 5% false alarms on train true moves): >=", kmin)
    # ---------- test
    res = {"fit": {"T": T, "colour": col, "train_top1": float(acc_), "taus": taus, "n_train_single": len(single), "occ_k": kmin, "occ_train_share": kocc}}
    for src in ("yunker", "chessflow"):
        test = load(src, "test")
        for subset in ("all", "accepted"):
            for free in (False, True):
                sel = [p for p in test if subset == "all" or (acc_ids.get(p["a"]["id"]) and acc_ids.get(p["b"]["id"]))]
                sp = [p for p in sel if p["gap_ply"] == 1] if False else [p for p in sel if p["b"]["ply"] - p["a"]["ply"] == 1]
                jp = [p for p in sel if p["b"]["ply"] - p["a"]["ply"] >= 2]
                R = [score(p, T, col, free) for p in sp]
                nfail = sum(r is None for r in R)
                rr = [r for r in R if r]
                n = len(sp)
                top1 = sum(r["ok"] for r in rr)
                board = sum(r["board_ok"] for r in rr)
                legal = sum(r["true_legal"] for r in rr)
                J = [score(p, T, col, free) for p in jp]
                rj = [r for r in J if r]
                flags = {}
                for q, tau in taus.items():
                    fa = sum(r["gap"] > tau for r in rr)
                    hit = sum(r["gap"] > tau for r in rj)
                    # of the single-ply pairs whose best move is WRONG, how many are flagged
                    wr = [r for r in rr if not r["ok"]]
                    flags[str(q)] = {"false_alarm_on_true_moves": [fa, len(rr)], "hit_on_jumps": [hit, len(rj)], "wrong_moves_flagged": [sum(r["gap"] > tau for r in wr), len(wr)]}
                fa = sum(r["occ_diff"] >= kmin for r in rr)
                hit = sum(r["occ_diff"] >= kmin for r in rj)
                wr = [r for r in rr if not r["ok"]]
                flags["occ"] = {"false_alarm_on_true_moves": [fa, len(rr)], "hit_on_jumps": [hit, len(rj)], "wrong_moves_flagged": [sum(r["occ_diff"] >= kmin for r in wr), len(wr)]}
                key = f"{src}|{subset}|{'free' if free else 'aligned'}"
                res[key] = {"pairs_single": n, "no_board": nfail, "top1_move": [top1, n], "exact_board_t1": [board, n], "true_move_legal": [legal, len(rr)], "jump_pairs": len(jp), "flags": flags}
                print(key, "single pairs", n, "no board", nfail, f"top-1 move {100 * top1 / max(n, 1):.1f}% ({top1}/{n})  exact board at t+1 (unconstrained) {100 * board / max(n, 1):.1f}%  true move in legal set {legal}/{len(rr)}")
                if not free:
                    print("   flags:", {q: (f"FA {v['false_alarm_on_true_moves'][0]}/{v['false_alarm_on_true_moves'][1]}", f"hit {v['hit_on_jumps'][0]}/{v['hit_on_jumps'][1]}") for q, v in flags.items()})
    json.dump(res, open("results/pieces/rules/rules_eval.json", "w"), indent=1)
