# ruff: noqa: SIM115
"""Deck slides for T1 (ChessQ): table/bars, per-set bars, success and failure examples with predictions drawn on the photos."""
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "..", "board")]
import deck_lib as L
from data import order_ccw_visual

R = "results/pieces/real/stress"
M = {m["id"]: m for m in map(json.loads, open("data/pieces/stress/chessq/metadata.jsonl"))}
ver = json.load(open(f"{R}/chessq_corners_final.json"))["verified"]
HAND = {"0008", "0010", "0011"}  # corners read by hand (+-0.3 square): excluded from the clean numbers
rows = {t: [r for r in json.load(open(f"{R}/chessq_{t}.json")) if r["scenario"] == "verified" and r["detected"] and r["id"] not in HAND] for t in ("base", "vitft_full", "r18_full")}
causes = json.load(open(f"{R}/chessq_fail_causes.json"))["cause"]
# ---- slide 02-01: bars
fig = L.new("T1  Unseen sets (ChessQ Test, 50 photos): the real-trained model, zero-shot")
ax = fig.add_axes([0.06, 0.1, 0.5, 0.74])
labs = ["automatic corners\n(all 50 photos)", "refined + checked corners\n(18 photos)"]
vals = {"BASE (ResNet-18)": (41.5, 79.6), "ViT-S fine-tuned (T2)": (47.7, 89.6)}
x = np.arange(2)
for k, (n, v) in enumerate(vals.items()):
    b = ax.bar(x + (k - 0.5) * 0.36, v, 0.34, label=n, color=[L.BLUE, L.GOOD][k])
    for xi, vi in zip(x + (k - 0.5) * 0.36, v, strict=True):
        ax.text(xi, vi + 1, f"{vi:.1f}%", ha="center", fontsize=15)
ax.axhline(96.8, color=L.GREY, ls="--")
ax.text(-0.45, 98, "published v4_large 96.8%", ha="left", color="#555", fontsize=13)
ax.axhline(83.4, color=L.GREY, ls=":")
ax.text(-0.45, 85, "published paper_large 83.4%", ha="left", color="#555", fontsize=13)
ax.set_xticks(x, labs)
ax.set_ylim(0, 105)
ax.set_ylabel("squares right (%)")
ax.legend(loc="upper left")
ax.set_title("0 exact boards in every bar (published: 6-52%)", fontsize=15, loc="left")
fig.text(0.6, 0.78, "Corners (how they were found)", fontsize=18, weight="bold")
fig.text(0.6, 0.74, "automatic: multi-scale BoardNet + lattice refinement: right on\n18 / 50 photos (31 gave a candidate, 13 of those wrong, 19 gave none).\n\nchecked: the 18 photos whose refined automatic lattice sits on the squares.\n3 more photos read by hand (+-0.3 sq) score ~40% for every model:\na corner artefact, excluded. 29 photos have no verified corners.\n\nOrientation: automatic rule (light square on White's right + White's\npieces side). Best-of-4 (uses labels) adds <= 1 point.\n\nCI over photos: BASE 73.6-85.4, ViT-S 85.4-93.1 (18 photos).\nPaired ViT - ResNet (21 photos): +6.9 points (4.3 to 9.7).", fontsize=13.5, va="top")
L.slide("02-01_T1_overview", fig, """T1 takeaway: zero-shot on unseen sets, the ChessReD-trained model recognises 80% of squares (ViT-S: 90%) when the board corners are right, and 0 of 18 boards exactly. Fully automatic it is 42% / 48% because the corner finder only succeeds on 18 of 50 photos. Published fully automatic models reach 72-97% squares and 6-52% exact boards (different photo subsets). Board finding AND per-square classification are both short of what a game needs.""")
# ---- slide 02-02: by set
fig = L.new("T1  By board set (checked corners, n photos in brackets)")
sets = {}
for t in ("base", "vitft_full"):
    for r in rows[t]:
        sets.setdefault(r["set"], {}).setdefault(t, []).append((np.array(r["pred_auto"]) == np.array(r["y"])).mean() * 100)
names = sorted(sets, key=lambda s: -np.mean(sets[s]["vitft_full"]))
ax = fig.add_axes([0.2, 0.08, 0.76, 0.78])
y = np.arange(len(names))
for k, (t, c, lab) in enumerate((("base", L.BLUE, "BASE ResNet-18"), ("vitft_full", L.GOOD, "ViT-S fine-tuned"))):
    ax.barh(y + (k - 0.5) * 0.38, [np.mean(sets[s][t]) for s in names], 0.36, color=c, label=lab)
ax.set_yticks(y, [f"{s} ({len(sets[s]['base'])})" for s in names])
ax.invert_yaxis()
ax.set_xlim(0, 100)
ax.set_xlabel("squares right (%)")
ax.legend(loc="lower right")
L.slide("02-02_T1_by_set", fig, """T1 by set: plain mats with plastic pieces (chessbar, google-brown/green tournament) are recognised at 95-97%; framed and wooden boards (susu, wooden) at 67-90%. Carved sets (gab, oleg) are NOT in this chart: their corners could only be read by hand (+-0.3 square) and so they cannot be scored fairly. 1-5 photos per set: each bar is an anecdote.""")


def preds_img(tag, i):
    r = [r for r in rows[tag] if r["id"] == i][0]
    rolled = order_ccw_visual(np.asarray(ver[i]["corners"], float))
    c = np.roll(rolled, -r["k_auto"], axis=0)
    img = cv2.imread(f"data/pieces/stress/chessq/img/{i}.jpg")
    return L.draw_preds(img, c, r["y"], r["pred_auto"], 640), (np.array(r["pred_auto"]) == np.array(r["y"])).mean() * 100


acc = {r["id"]: (np.array(r["pred_auto"]) == np.array(r["y"])).mean() * 100 for r in rows["vitft_full"]}
ids = sorted(acc, key=lambda i: -acc[i])
good, bad = ids[:3], ids[-3:]
for name, sel, title, cap in (("02-03_T1_successes", good, "T1  Successes (ViT-S fine-tuned, verified corners)",
                               "Best three verified ChessQ photos: pieces on a plain mat are read almost perfectly. Letters: P N B R Q K white, lower case black; green = correct, red = wrong with the true label in white."),
                              ("02-04_T1_classifier_failures", bad, "T1  Worst photos with precise corners (ViT-S): the classifier still misses",
                               "Worst three photos with refined (precise) corners, ViT-S: the grid sits on the squares and 67-81% of squares are still right, i.e. 12-21 wrong squares per board; many red letters are colour flips (right piece type, wrong side), a failure of the lighter-cluster-is-White rule on grey and brown pieces. This is the classifier gap, independent of board finding (the carved sets whose hand-read corners were too imprecise to score are not shown).")):
    ims, labs = [], []
    for i in sel:
        im, a = preds_img("vitft_full", i)
        ims.append(im)
        labs.append(f"{i} {M[i]['chess_set_type'][:16]} {a:.0f}%")
    L.image_slide(name, title, L.mosaic(ims, 3, 640, labs), cap)
# ---- slide 02-05: corner failures by cause with contact sheet
import collections

cnt = collections.Counter(causes.values())
fig = L.new("T1  Why the corners fail: 32 of 50 photos (primary cause by eye)")
ax = fig.add_axes([0.04, 0.55, 0.3, 0.3])
ks = ["style", "border", "crop", "markers"]
ax.bar(ks, [cnt[k] for k in ks], color=L.BAD)
for i, k in enumerate(ks):
    ax.text(i, cnt[k] + 0.3, str(cnt[k]), ha="center")
ax.set_ylabel("photos")
sheet = cv2.cvtColor(cv2.imread("data/pieces/stress/chessq/fail0.jpg"), cv2.COLOR_BGR2RGB)
ax2 = fig.add_axes([0.36, 0.04, 0.63, 0.88])
ax2.imshow(sheet)
ax2.axis("off")
fig.text(0.04, 0.45, "style: low-contrast / unusual squares,\nelectronic board with button strip\nborder: wide / decorated / dark frame\ncrop: corner or edge outside the frame\nmarkers: printed coordinates around the squares\n\nRed quad = automatic result (when any);\n'none' = no candidate.\nCamera angle was the cause of none.", fontsize=14, va="top")
L.slide("02-05_T1_corner_failures", fig, """Board finding failed on 32 of 50 ChessQ photos: board style 12, wide or decorated border 9, board partly out of frame 7, printed markers 4, camera angle 0. The red quads are what the automatic pipeline returned: often an inner sub-lattice, so the refinement's own consistency check cannot be trusted as the validator. Board finding is the larger gap on unseen sets (36% success), the classifier the second (0 exact boards even with right corners).""")
L.image_slide("02-06_T1_corner_failures_2", "T1  Corner failures, photos 0028-0047 (red = automatic quad)", cv2.imread("data/pieces/stress/chessq/fail1.jpg"), "The other 16 failed photos: blue/green/brown tournament boards with printed coordinates and clocks, framed boards, hands and glasses; automatic quads (red) land on inner sub-lattices or the wrong region.")
