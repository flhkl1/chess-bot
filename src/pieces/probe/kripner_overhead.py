"""How uncertain is the overhead model on Kripner's lone king (real robot overhead camera, ~57 deg at the board centre)? Uses the stored probabilities
results/pieces/overhead/probs_multiset.npz (consensus grid), a-f frames. Reports: confidence of the king call, P(K), calibrated with the val calibrator and with the Fenit regime calibrator,
and the rank of the king's square among the 64 by uncertainty (is it one of the squares a top-N probe policy would pick?).  python kripner_overhead.py"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from core import p13_from, uncertainty

OUT = "results/pieces/probe"
CAL = json.load(open(f"{OUT}/calib_models.json"))
d = np.load("/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/results/pieces/overhead/probs_multiset.npz")
mv = json.load(open("data/kripner_real/meta/moves.json"))["moves"]
SQ = [f"{'abcdefgh'[f]}{r + 1}" for r in range(8) for f in range(8)]
rows = []
for ep, m in mv.items():
    for kind, sq in (("first", m["source"]), ("last", m["target"])):
        k = f"{ep}_{kind}_cons"
        if k not in d.files:
            continue
        s = SQ.index(sq)
        if s % 8 > 5:
            continue
        A = d[k].astype(np.float64)
        rows.append((A, s))
res = {}
for name, (T, a, b) in {"raw": (1.0, 4.0, 0.475), "val_T": (CAL["val_T"]["T"], CAL["val_T"]["a"], CAL["val_T"]["b"]), "fenit_bin1": (CAL["fenit_Tbin"]["Tbin"][1], CAL["fenit_Tbin"]["a"], CAL["fenit_Tbin"]["b"])}.items():
    pK, conf, rank, acc, pw, ent_rank = [], [], [], [], [], []
    for A, s in rows:
        lg = np.log(np.clip(A[:, :7], 1e-6, 1))
        P = p13_from(lg, A[:, 7], T, a, b)
        u = uncertainty(P)
        occ_white_K = P[s, 6]
        pK.append(P[s, 6])
        conf.append(P[s].max())
        acc.append(P[s].argmax() == 6)
        rank.append(int((u["entropy"] > u["entropy"][s]).sum()) + 1)  # rank of the king's square by entropy (1 = most uncertain)
    res[name] = dict(n=len(rows), king_called_K=float(np.mean(acc)), mean_P_K=float(np.mean(pK)), mean_conf_of_call=float(np.mean(conf)), frac_conf_gt_0_8=float(np.mean(np.array(conf) > 0.8)),
                     king_square_entropy_rank_median=float(np.median(rank)), frac_king_in_top4_uncertain=float(np.mean(np.array(rank) <= 4)), frac_king_in_top8_uncertain=float(np.mean(np.array(rank) <= 8)))
    print(name, res[name])
json.dump(res, open(f"{OUT}/kripner_overhead_uncertainty.json", "w"), indent=1)
