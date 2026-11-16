# ruff: noqa: SIM115
"""Deck slides for T2, T3, T5 and the overview / final slides. Run after deck_t1.py and deck_t46.py (all read results/pieces/real/stress/*)."""
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE]
import deck_lib as L

R = "results/pieces/real/stress"
F = json.load(open("data/pieces/stress/fenit/gt.json"))["gt"]


def fen(tag):
    return {r["id"]: r for r in json.load(open(f"{R}/fenit/fenit_{tag}.json"))}


def fst(tag):
    return json.load(open(f"{R}/fenit/fenit_{tag}_stats.json"))


def rep(name):
    return json.load(open(f"{R}/t2/{name}/report.json"))[name.rsplit("_", 1)[0] if name.endswith("_full") else name]


rr = {n: json.load(open(f"{R}/t2/{n}_full/report.json")) for n in ("r18", "r18tight", "r18upright", "vitft", "vitfrozen")}
cr = {n: v[n] for n, v in rr.items()}
# ----- T2 summary
fig = L.new("T2  Backbone: ImageNet ResNet-18 vs pretrained DINOv2 ViT-S (same crops, same data)")
cq = {"BASE SquareNet": 79.6, "ResNet-18": 81.7, "ViT-S frozen": 57.1, "ViT-S fine-tuned": 89.6}
ax = fig.add_axes([0.05, 0.12, 0.28, 0.7])
cols = [L.GREY, L.BLUE, L.BAD, L.GOOD]
ax.bar(range(4), list(cq.values()), color=cols)
for i, v in enumerate(cq.values()):
    ax.text(i, v + 1, f"{v:.1f}", ha="center")
ax.set_xticks(range(4), ["BASE", "R18", "ViT\nfrozen", "ViT\nfine-tuned"])
ax.set_ylim(0, 100)
ax.set_title("ChessQ, 18 photos, precise corners\nsquares right (%); 0 exact for all", fontsize=14, loc="left")
lao = {"ResNet-18": (86.6, 67.2), "ViT-S fine-tuned": (92.5, 83.6)}
ax = fig.add_axes([0.38, 0.12, 0.27, 0.7])
for k, (n, (a, b)) in enumerate(lao.items()):
    ax.bar(k - 0.2, a, 0.36, color=cols[1 + 2 * k], alpha=0.45, label="trained on all angles" if k == 0 else None)
    ax.bar(k + 0.2, b, 0.36, color=cols[1 + 2 * k], label="trained < 45 deg only" if k == 0 else None)
    ax.text(k - 0.2, a + 1, f"{a:.1f}", ha="center")
    ax.text(k + 0.2, b + 1, f"{b:.1f}", ha="center")
ax.set_xticks(range(2), ["ResNet-18", "ViT-S ft"])
ax.set_ylim(0, 100)
ax.legend(loc="lower left", fontsize=12)
ax.set_title("held-out elevation >= 45 deg (67 photos)\nexact boards (%), CI +-10", fontsize=14, loc="left")
ax = fig.add_axes([0.72, 0.12, 0.25, 0.7])
v = [cr[n]["all test"]["all64_gt"] * 100 for n in ("r18", "vitft")]
ax.bar(range(2), v, color=[L.BLUE, L.GOOD])
for i, x in enumerate(v):
    ax.text(i, x + 1, f"{x:.1f}", ha="center")
ax.set_xticks(range(2), ["ResNet-18", "ViT-S ft"])
ax.set_ylim(0, 100)
ax.set_title("ChessReD test (306 photos)\nexact boards (%), in-distribution", fontsize=14, loc="left")
L.slide("03-01_T2_backbone", fig, """T2 takeaway: a fine-tuned pretrained ViT-S beats ResNet-18 where it matters for generalisation: +8 points of squares on unseen ChessQ sets (89.6 vs 81.7; paired +6.9, CI 4.3 to 9.7) and +16 points of exact boards on held-out high angles (83.6 vs 67.2; paired CI +4.5 to +28.4), but not in-distribution (92.5 vs 90.5 exact, CIs overlap). Frozen DINOv2 features with an MLP head are far too weak (57% on ChessQ, 74% squares on ChessReD): fine-tuning is required. One seed; ViT-B not run.""")
# ----- T2 examples (ChessQ: ResNet vs ViT on the same photos)
sys.path.insert(0, os.path.join(HERE, ".."))
import sys as _s

_s.path[:0] = [os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "..", "board")]
from data import order_ccw_visual

ver = json.load(open(f"{R}/chessq_corners_final.json"))["verified"]
HAND = {"0008", "0010", "0011"}
ra = {r["id"]: r for r in json.load(open(f"{R}/chessq_r18_full.json")) if r["scenario"] == "verified" and r["detected"] and r["id"] not in HAND}
rv = {r["id"]: r for r in json.load(open(f"{R}/chessq_vitft_full.json")) if r["scenario"] == "verified" and r["detected"] and r["id"] not in HAND}
M = {m["id"]: m for m in map(json.loads, open("data/pieces/stress/chessq/metadata.jsonl"))}
acc = lambda r: (np.array(r["pred_auto"]) == np.array(r["y"])).mean() * 100  # noqa: E731
gain = sorted(rv, key=lambda i: acc(rv[i]) - acc(ra[i]))
sel = [gain[-1], gain[-2], gain[0]]
ims, labs = [], []
for i in sel:
    for tag, rows in (("R18", ra), ("ViT", rv)):
        r = rows[i]
        c = np.roll(order_ccw_visual(np.asarray(ver[i]["corners"], float)), -r["k_auto"], axis=0)
        ims.append(L.draw_preds(cv2.imread(f"data/pieces/stress/chessq/img/{i}.jpg"), c, r["y"], r["pred_auto"], 640))
        labs.append(f"{tag} {i} {M[i]['chess_set_type'][:12]} {acc(r):.0f}%")
L.image_slide("03-02_T2_examples", "T2  ChessQ: ResNet-18 (left) vs ViT-S (right), same photo", L.mosaic(ims, 2 * 1 + 4, 480, labs) if False else L.mosaic(ims, 4, 470, labs),
              "Rows: the two photos where the ViT gains most over the ResNet, and the one where it loses most. Left of each pair ResNet-18, right ViT-S, letters green right / red wrong (white = label). The ViT mainly fixes piece type on the unfamiliar (wooden / small / framed) sets.")
# ----- T3 by elevation
fig = L.new("T3  Crop shape by camera elevation")
bins = ["elev 20-30", "elev 30-40", "elev 40-50", "elev 50-60"]
ax = fig.add_axes([0.05, 0.12, 0.43, 0.7])
for k, (n, lab, c) in enumerate((("r18tight", "tight", L.GREY), ("r18", "headroom (current)", L.BLUE), ("r18upright", "upright", L.GOOD))):
    ax.bar(np.arange(4) + (k - 1) * 0.27, [cr[n][b]["all64_gt"] * 100 for b in bins], 0.26, color=c, label=lab)
ax.set_xticks(range(4), [f"{b[5:]} deg\n(n={cr['r18'][b]['n']})" for b in bins])
ax.set_ylabel("exact boards (%)")
ax.set_ylim(0, 105)
ax.legend(loc="lower left", fontsize=12)
ax.set_title("ChessReD test (306 photos, GT corners)", fontsize=15, loc="left")
ax = fig.add_axes([0.56, 0.12, 0.41, 0.7])
fb = ["0-45", "45-65", "65-91"]
for k, (n, lab, c) in enumerate((("r18tight", "tight", L.GREY), ("r18", "headroom", L.BLUE), ("r18upright", "upright", L.GOOD))):
    s = fst(n)
    ax.bar(np.arange(3) + (k - 1) * 0.27, [s[b]["squares"] for b in fb], 0.26, color=c, label=lab)
    for j, b in enumerate(fb):
        ax.text(j + (k - 1) * 0.27, s[b]["squares"] + 0.2, f"{s[b]['squares']:.0f}", ha="center", fontsize=11)
ax.set_xticks(range(3), [f"{b} deg\n(n={fst('r18')[b]['n']})" for b in fb])
ax.set_ylim(80, 100)
ax.set_ylabel("squares right (%)  [axis starts at 80]")
ax.set_title("Fenit (unseen board, incl. overhead 65-91 deg)", fontsize=15, loc="left")
L.slide("04-01_T3_crop_by_elevation", fig, """T3 takeaway: the tight crop is never better and is worse on the unseen board (-2.1 points, paired CI -2.9 to -1.4): tall pieces need their headroom. The upright crop (rotated to each square's projected vertical) is best at every elevation up to 65 degrees: exact boards on ChessReD 94.1 vs 90.5 (paired +3.6, CI 1.0 to 6.5), Fenit squares 95.1 vs 92.5 (13 vs 3 exact boards). At 20-30 degrees all arms are weak (58-71% exact) because tall pieces hide their neighbours. Overhead (65-91) gains least: the crop shape matters little when the vertical points into the image.""")
# ----- T5 Fenit
fig = L.new("T5  Fenit: a new board and piece set, 122 photos, 27-83 deg elevation (GT corners)")
tags = [("base", "BASE", L.GREY), ("r18", "R18", L.BLUE), ("r18upright", "R18 upright", L.GOOD), ("vitft", "ViT-S ft", L.ORANGE)]
ax = fig.add_axes([0.05, 0.12, 0.42, 0.7])
for k, (t, lab, c) in enumerate(tags):
    s = fst(t)
    ax.bar(np.arange(3) + (k - 1.5) * 0.2, [s[b]["squares"] for b in fb], 0.19, color=c, label=lab)
ax.set_xticks(range(3), [f"{b} deg\n(n={fst('r18')[b]['n']})" for b in fb])
ax.set_ylim(85, 100)
ax.set_ylabel("squares right (%)  [axis starts at 85]")
ax.legend(loc="upper right", ncol=2, fontsize=12)
ax.set_title("by camera elevation", fontsize=15, loc="left")
ax = fig.add_axes([0.56, 0.12, 0.41, 0.7])
mets = [("occupancy", "empty vs piece"), ("colour", "white vs black"), ("type", "piece type")]
for k, (t, lab, c) in enumerate(tags):
    s = fst(t)["all"]
    ax.bar(np.arange(3) + (k - 1.5) * 0.2, [s[m] for m, _ in mets], 0.19, color=c)
    ax.text(2 + (k - 1.5) * 0.2, s["type"] + 1, f"{s['type']:.0f}", ha="center", fontsize=11)
ax.set_xticks(range(3), [m[1] for m in mets])
ax.set_ylim(40, 101)
ax.set_title("what is wrong: type, not occupancy or colour", fontsize=15, loc="left")
L.slide("06-01_T5_fenit", fig, """T5 takeaway: on a board and piece set never seen in training, empty-vs-piece (99%) and white-vs-black (99.8-100%) are essentially solved at every elevation including overhead; the loss is piece TYPE (62-87%, kings, queens and knights worst; from directly above the tops of pieces look alike). Exact boards: BASE 0 of 122, upright crop 13. Fenit is one board and one set photographed in one flat: do not read these as a many-set number.""")
# ----- T5 examples: upright vs base on an overhead photo and a low photo
ub, uu = fen("base"), fen("r18upright")
ids = sorted(F, key=lambda i: F[i]["elev"])
over = [i for i in ids if F[i]["elev"] >= 65]
low = [i for i in ids if F[i]["elev"] < 45]
pick = []
for grp in (over, low):
    g = sorted(grp, key=lambda i: (np.array(uu[i]["pred"]) == np.array(uu[i]["y"])).mean() - (np.array(ub[i]["pred"]) == np.array(ub[i]["y"])).mean())
    pick += [g[-1], g[0]]
ims, labs = [], []
for i in pick:
    for tag, rows in (("BASE", ub), ("upright", uu)):
        r = rows[i]
        ims.append(L.draw_preds(cv2.imread(f"data/pieces/stress/fenit/img/{i}.jpg"), F[i]["corners"], r["y"], r["pred"], 560))
        labs.append(f"{tag} elev {F[i]['elev']:.0f} {100 * (np.array(r['pred']) == np.array(r['y'])).mean():.0f}%")
L.image_slide("06-02_T5_examples", "T5  Fenit examples: BASE vs upright crop (overhead top, low-angle bottom)", L.mosaic(ims, 4, 470, labs),
              "Pairs: BASE (left) vs r18 upright (right) on the photos where the upright crop gains most and least, for overhead (65-91 deg, top row) and lower (<45 deg, bottom row) cameras. Green right / red wrong (white = label). Typical errors: knights and bishops read as pawns, kings as queens or rooks; the grid sits on the squares (GT corners).")
