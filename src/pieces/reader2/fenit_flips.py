"""Diagnose Fenit side flips (13-class vs 2-means): where do they sit (board-level colour swap vs per-square), by true colour, by square colour,
by board, and which boards carry them."""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import baseline_report as br
O = os.path.expanduser("~/.cache/claude-scratch/percep-model/out/")
Z13 = np.load(O + "eval13_full.npz"); M13 = json.load(open(O + "eval13_full.meta.json"))
Zo = dict(np.load(O + "base_B_all_cc.npz")); Mo = json.load(open(O + "base_B_all_cc.meta.json"))
Y = np.array([m["y"] for m in M13]); src = np.array([m["src"] for m in M13]); Zo["_y"] = Y
P13 = Z13["logits"].argmax(-1); Po = br.decode_all(Zo, "", "lum")
s = np.where(src == "fenit")[0]
sqpar = np.array([(k % 8 + k // 8) % 2 for k in range(64)])  # 0 = dark square (a1 dark), 1 = light
for name, P in (("13-class", P13), ("2-means", Po)):
    y, p = Y[s], P[s]
    side_y = np.where(y == 0, -1, (y > 6).astype(int)); side_p = np.where(p == 0, -1, (p > 6).astype(int))
    both = (y > 0) & (p > 0)
    tY, tP = np.where(y <= 6, y, y - 6), np.where(p <= 6, p, p - 6)
    flip = both & (side_y != side_p)  # colour wrong (any type)
    pure = flip & (tY == tP)
    per_board = flip.sum(1)
    pieces = (y > 0).sum(1)
    frac = per_board / np.maximum(pieces, 1)
    print(name, "flipped-colour squares", int(flip.sum()), "(pure side flips, type right:", int(pure.sum()), ")", "boards with >=1 flip", int((per_board > 0).sum()), "of", len(s))
    print("  boards where >=50% of pieces flip:", int((frac >= 0.5).sum()), " >=20%:", int((frac >= 0.2).sum()), " 1-3 squares:", int(((per_board >= 1) & (per_board <= 3)).sum()))
    print("  white read as black:", int((flip & (side_y == 0)).sum()), "black read as white:", int((flip & (side_y == 1)).sum()))
    print("  on dark squares:", int((flip & (sqpar == 0)[None]).sum()), "on light squares:", int((flip & (sqpar == 1)[None]).sum()), "| occupied dark/light:", int(((y > 0) & (sqpar == 0)[None]).sum()), int(((y > 0) & (sqpar == 1)[None]).sum()))
    byc = {}
    for t in range(1, 7):
        m = both & (tY == t) & (tP == t) | (flip & (tY == t))
        byc[t] = int((flip & (tY == t)).sum())
    print("  flips by true piece type P N B R Q K:", byc)
    worst = np.argsort(-per_board)[:6]
    print("  worst boards (flip counts / pieces):", [(Mo[s[i]]["video"][:28], int(per_board[i]), int(pieces[i])) for i in worst])
# shared: boards flipped by both heads
fa = ((Y[s] > 0) & (P13[s] > 0) & ((Y[s] > 6) != (P13[s] > 6))).sum(1); fb = ((Y[s] > 0) & (Po[s] > 0) & ((Y[s] > 6) != (Po[s] > 6))).sum(1)
print("boards flipped by both:", int(((fa > 0) & (fb > 0)).sum()), "13c only:", int(((fa > 0) & (fb == 0)).sum()), "old only:", int(((fa == 0) & (fb > 0)).sum()), "squares in common (flipped by both):",
      int(((Y[s] > 0) & (P13[s] > 0) & (Po[s] > 0) & ((Y[s] > 6) != (P13[s] > 6)) & ((Y[s] > 6) != (Po[s] > 6))).sum()))
