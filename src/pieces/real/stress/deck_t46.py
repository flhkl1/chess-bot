# ruff: noqa: SIM115
"""Deck slides for T4 (corner jitter, detector error, refinement), T6 (hidden squares) and the T3 crop illustration."""
import json
import os
import pickle
import sys

import cv2
import numpy as np
import torch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "..", "board"), os.path.join(HERE, "..", "..", "..", "data")]
import deck_lib as L
from data import MARG_TOP, MARG_X, S, canonical_quad, warp_canvas
from data_real import RealIndex, load

R = "results/pieces/real/stress"
# ---------------- T4 curve
j = json.load(open(f"{R}/t4_jitter.json"))
ds = sorted(j, key=float)
fig = L.new("T4  Corner error: the per-square classifier tolerates about 0.1 square")
ax = fig.add_axes([0.06, 0.1, 0.42, 0.72])
x = [float(d) for d in ds]
ax.plot(x, [j[d]["squares"] for d in ds], "o-", color=L.BLUE, lw=3, label="squares right (%)")
ax.fill_between(x, [j[d]["squares_ci"][0] for d in ds], [j[d]["squares_ci"][1] for d in ds], color=L.BLUE, alpha=0.2)
ax.plot(x, [j[d]["exact"] for d in ds], "s-", color=L.BAD, lw=3, label="exact boards (%)")
for d in ds:
    ax.text(float(d), j[d]["squares"] + 3, f"{j[d]['squares']:.1f}", ha="center", color=L.BLUE)
    ax.text(float(d) + 0.01, j[d]["exact"] + 3, f"{j[d]['exact']:.1f}", color=L.BAD)
ax.set_xlabel("every corner moved by this many squares (random direction, ChessReD2K test, GT otherwise)")
ax.set_ylim(0, 105)
ax.legend(loc="center left")
rows = json.load(open("results/pieces/real/base/eval/board_rows.json"))
e = np.array([r["err_sq"] for r in rows])
ax2 = fig.add_axes([0.58, 0.1, 0.38, 0.72])
ax2.hist(np.clip(e, 0, 0.5), bins=np.linspace(0, 0.5, 26), color=L.ORANGE)
ax2.axvline(0.1, color="k", ls="--")
ax2.text(0.105, ax2.get_ylim()[1] * 0.9, "limit ~0.1 sq", fontsize=14)
ax2.set_xlabel("our BoardNet corner error on ChessReD2K test (max over 4 corners, squares)")
ax2.set_title(f"median {np.median(e):.2f} sq; {100 * (e <= 0.1).mean():.0f}% <= 0.1; {100 * (e <= 0.25).mean():.0f}% <= 0.25", fontsize=15, loc="left")
L.slide("05-01_T4_corner_jitter", fig, """T4 takeaway: with corners 0.1 square off, 90% of boards are still exactly right (99.8% of squares); at 0.25 square only 20% of boards (93% of squares); at 0.5 square 0.3% (73%). Our detector's own error on ChessReD (right) has a median 0.23 square and only 27% of boards are within 0.1: the detector alone is NOT precise enough for exact boards, a sub-square refinement step is needed. Caveat: all four corners moved by the same amount, harsher than a typical detector.""")
# ---------------- T4b refinement
if os.path.exists(f"{R}/t4b_refine.json"):
    b = json.load(open(f"{R}/t4b_refine.json"))
    fig = L.new("T4b  Lattice refinement of perturbed corners (ChessReD2K test, 3 seeds)")
    ax = fig.add_axes([0.06, 0.12, 0.5, 0.7])
    labs, w = [], 0.2
    for k, d in enumerate(("0.25", "0.5")):
        r = b[d]
        for m, (key, c, nm) in enumerate((("squares_before", L.GREY, "before refinement"), ("squares_after", L.GOOD, "after refinement"))):
            ax.bar(k + (m - 0.5) * 0.38, r[key], 0.36, color=c, label=nm if k == 0 else None)
            ax.text(k + (m - 0.5) * 0.38, r[key] + 1, f"{r[key]:.1f}%\nexact {r['exact_before' if m == 0 else 'exact_after']:.1f}%", ha="center", fontsize=13)
    ax.set_xticks([0, 1], ["start 0.25 sq off", "start 0.5 sq off"])
    ax.set_ylim(0, 112)
    ax.set_ylabel("squares right (%)")
    ax.legend(loc="lower left")
    t = "\n".join(f"start {d} sq: refinement accepted on {100 * b[d]['accepted']:.0f}% of boards;\n  median corner error {b[d]['err_before_median']:.2f} -> {b[d]['err_after_median']:.2f} sq;\n  after: {100 * b[d]['err_after_le0.1']:.0f}% within 0.1 sq, {100 * b[d]['err_after_le0.25']:.0f}% within 0.25 sq\n" for d in ("0.25", "0.5"))
    fig.text(0.6, 0.78, t, fontsize=15, va="top")
    L.slide("05-02_T4b_refinement", fig, """T4b takeaway: refining the corners by fitting the 49 inner lattice points (sub-pixel) plus a RANSAC homography raises exact boards from 20% to 69% when the starting corners are 0.25 square off, and from 0.3% to 24% when they are 0.5 off, with BASE unchanged. It is the cheapest step that moves the detector from the 0.23-square regime to the exact-board regime, but it is not enough alone: the corner error measured against the dataset annotation does not shrink (median stays at the start value; the annotated outer corners and the visible lattice disagree by ~0.2 square), 41% (start 0.25) to 75% (start 0.5) of accepted fits are still >0.25 from the annotation, and on ChessQ it accepted a wrong sub-lattice in 13 of 31 candidates. It needs a start within ~0.25 square and a better validator.""")
# ---------------- T4 examples
if os.path.exists(f"{R}/t4_examples.pkl"):
    ex = pickle.load(open(f"{R}/t4_examples.pkl", "rb"))
    ims, labs = [], []
    for (iid, d), (c, pred, y) in sorted(ex.items()):
        ims.append(L.draw_preds(load(iid), c, y, pred, 620))
        labs.append(f"photo {iid} d={d}: {100 * (pred == y).mean():.0f}% squares")
    L.image_slide("05-03_T4_examples", "T4  Same photos, corners 0 / 0.25 / 0.5 square off (BASE)", L.mosaic(ims, 3, 640, labs), "Rows: three test photos; columns: corner error 0, 0.25, 0.5 square. The cyan grid visibly slides by a fraction of a square, and pieces begin to be read from the neighbouring cell: letters change or turn red.")
# ---------------- T6
t = json.load(open(f"{R}/t6_hidden.json"))
fig = L.new("T6  Squares hidden behind a tall piece (ChessReD2K test, BASE, GT corners)")
ax = fig.add_axes([0.06, 0.12, 0.42, 0.7])
cats = ["all squares", "occupied", "empty"]
keys = [("hidden, all squares", "other, all squares"), ("hidden, occupied", "other, occupied"), ("hidden, empty", "other, empty")]
for k, (h, o) in enumerate(keys):
    for m, (nm, c) in enumerate(((h, L.BAD), (o, L.BLUE))):
        ax.bar(k + (m - 0.5) * 0.38, t[nm]["acc"], 0.36, color=c, label=("hidden" if m == 0 else "visible") if k == 0 else None)
        ax.text(k + (m - 0.5) * 0.38, t[nm]["acc"] + 0.02, f"{t[nm]['acc']:.2f}", ha="center", fontsize=13)
ax.set_xticks(range(3), cats)
ax.set_ylim(98, 100.4)
ax.set_ylabel("accuracy (%)  [axis starts at 98]")
ax.legend(loc="lower left")
ax = fig.add_axes([0.58, 0.12, 0.38, 0.7])
bins = ["elev 15-30", "elev 30-40", "elev 40-50", "elev 50-80"]
for k, bn in enumerate(bins):
    ax.bar(k - 0.19, t[bn]["hidden_acc"], 0.36, color=L.BAD, label="hidden" if k == 0 else None)
    ax.bar(k + 0.19, t[bn]["other_acc"], 0.36, color=L.BLUE, label="visible" if k == 0 else None)
    ax.text(k - 0.19, t[bn]["hidden_acc"] + 0.05, f"{t[bn]['hidden_acc']:.1f}", ha="center", fontsize=12)
ax.set_xticks(range(4), [b.replace("elev ", "") + "\n(%d photos)" % t[b]["photos"] for b in bins])
ax.set_xlabel("camera elevation (deg)")
ax.set_ylim(96, 100.6)
L.slide("07-01_T6_hidden_squares", fig, """T6 takeaway: squares behind a tall piece are slightly worse (99.56% vs 99.91%; occupied hidden squares 98.9% vs 99.7%), and the penalty is concentrated at low camera elevations (97.5% hidden vs 99.8% visible below 30 degrees, 635 hidden squares in 24 photos). On ChessReD it is a small effect because the model is at ceiling; it is where a low camera will lose squares. Piece heights are assumed typical ratios; the hidden set is geometric, not a visibility check.""")
# hidden example
P = pickle.load(open("results/pieces/real/base/eval/preds.pkl", "rb"))[("gt", "lum")]
idx = RealIndex()
ang = {a["iid"]: a for a in json.load(open("results/pieces/real/chessred2k_angles.json"))}
best = None
for iid in idx.split("test"):
    if ang[iid]["elev"] >= 30:
        continue
    typ, side = P[iid]
    pred = np.where(typ == 0, 0, typ + 6 * (side == 1))
    nw = int((pred != idx.labels[iid]).sum())
    if best is None or nw > best[0]:
        best = (nw, iid, pred)
if best and best[0] > 0:
    nw, iid, pred = best
    im = L.draw_preds(load(iid), idx.corners[iid], idx.labels[iid], pred, 1000)
    L.image_slide("07-02_T6_example", f"T6  Lowest-angle test photo with most errors (elev {ang[iid]['elev']:.0f} deg, {nw} wrong squares)", im, "A low-elevation photo from the test set with the most wrong squares: misreads cluster behind tall pieces (kings, queens) where the view of the square is partly blocked. Letters: green correct, red wrong (white = label).")
else:
    print("no errors in low-elev test photos")
# ---------------- T3 crop illustration
iid = [k for k in idx.split("test") if 30 <= ang[k]["elev"] <= 40 and (idx.labels[k] > 0).sum() >= 22][3]
q, i = canonical_quad(idx.corners[iid])
cv = warp_canvas(load(iid), q)
from crop_models import CropNet
from pose import nadir_canvas

net = CropNet("r18", "upright")
xx = torch.from_numpy(cv).permute(2, 0, 1).float()[None] / 255.0
nad = torch.from_numpy(nadir_canvas(idx.corners[iid], idx.K(iid), q))[None]
up = net.cut_upright(xx[:, [2, 1, 0]], nad)  # (64,3,182,140) RGB 0..1
tiles = []
from data import canvas_perm

perm = canvas_perm(i)
yy = idx.labels[iid]
cells = [(c // 8, c % 8) for c in range(64) if yy[perm[c]] in (5, 6, 11, 12, 3, 9, 2, 8) and 1 <= c // 8 <= 6][:4]
for rc, cc in cells:
    cell = cv[int((MARG_TOP + rc - 0.1) * S) : int((MARG_TOP + rc + 1.1) * S), int((MARG_X + cc - 0.1) * S) : int((MARG_X + cc + 1.1) * S)]
    cur = cv[int((MARG_TOP + rc - 2.4) * S) : int((MARG_TOP + rc + 1.3) * S), int((MARG_X + cc - 0.9) * S) : int((MARG_X + cc + 1.9) * S)]
    u = (up[rc * 8 + cc].permute(1, 2, 0).numpy()[:, :, ::-1] * 255).astype(np.uint8)
    col = [cv2.resize(t, (140, h)) for t, h in ((cell, 140), (cur, 182), (u, 182))]
    col = [cv2.copyMakeBorder(c_, 0, 182 - c_.shape[0], 0, 0, cv2.BORDER_CONSTANT, value=(255, 255, 255)) for c_ in col]
    tiles.append(np.hstack([np.hstack([c_, np.full((182, 10, 3), 255, np.uint8)]) for c_ in col]))
sheet = np.vstack(tiles[:2] + tiles[2:]) if False else np.hstack([np.vstack(tiles[:2]), np.full((364, 30, 3), 255, np.uint8), np.vstack(tiles[2:])])
sheet = cv2.resize(sheet, None, fx=2.2, fy=2.2, interpolation=cv2.INTER_CUBIC)
L.image_slide("04-02_T3_crop_shapes", "T3  The three crops of the same squares: tight | headroom (current) | upright", sheet, "Each group of three crops is one square: left tight (square + 0.1 margin), middle headroom crop (2.4 squares above, 0.9 each side), right upright crop (rotated so the piece stands vertically along the projected vertical). Tight crops lose the top of tall pieces, which identifies the piece type.")
