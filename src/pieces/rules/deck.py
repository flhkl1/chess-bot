# ruff: noqa: SIM115
"""Rules-layer deck: results/pieces/real/rules/feh/ (gitignored: video frames)."""
import glob
import json
import math
import os
import sys

import chess
import cv2
import numpy as np

sys.path[:0] = ["src/pieces/real/stress", "src/pieces/rules", "src/pieces/multiset"]
import deck_lib as L
import move_reader as MR
import run_rules as RR

L.OUT = "results/pieces/real/rules/feh"
R = json.load(open("results/pieces/rules/rules_eval.json"))


def wil(k, n, z=1.96):
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return 100 * p, 100 * (c - h), 100 * (c + h)


sets = [("yunker|all|aligned", "YunkerChess\nall fetched"), ("yunker|accepted|aligned", "YunkerChess\nvalidated"), ("chessflow|all|aligned", "ChessFlow\nall fetched"), ("chessflow|accepted|aligned", "ChessFlow\nvalidated")]
# 01 overview table
rows = []
for k, lab in sets:
    v = R[k]
    n = v["pairs_single"]
    t = wil(v["top1_move"][0], n)
    b = wil(v["exact_board_t1"][0], n)
    rows.append([lab.replace("\n", " "), n, v["no_board"], f"{t[0]:.1f}% ({t[1]:.0f}-{t[2]:.0f})", f"{b[0]:.1f}% ({b[1]:.0f}-{b[2]:.0f})", f"{v['true_move_legal'][0]}/{v['true_move_legal'][1]}"])
fig = L.new("Rules layer: reading the human's move with legal-move constraints (held-out test videos)")
ax = fig.add_axes([0.01, 0.05, 0.98, 0.78])
ax.axis("off")
t = ax.table(cellText=rows, colLabels=["test pairs (single ply)", "pairs", "frames without board", "top-1 MOVE accuracy (95% CI)", "exact board at t+1\n(no rules)", "true move in legal set"], cellLoc="center", loc="upper center")
t.auto_set_font_size(False)
t.set_fontsize(14)
t.scale(1, 3)
L.slide("01-01_overview", fig, "Overview. From the known position at t, every legal move is scored by the log-likelihood of the frame at t+1 under the multiset ViT-S square probabilities (fully automatic corners, no orientation prior); the argmax is the move. Held-out YunkerChess/ChessFlow test videos, consecutive single-ply pairs. The rules lift exact-board reading (51% / 25% on all fetched frames) to 84% / 68% move accuracy, and 93% / 90% where both frames passed the label validation. Frames without a detected board count as failures.")
# 02 bars
fig = L.new("Move accuracy vs exact-board accuracy")
ax = fig.add_axes([0.06, 0.12, 0.9, 0.72])
for j, (key, name, c) in enumerate((("top1_move", "top-1 move (legal-move reader)", L.GOOD), ("exact_board_t1", "exact board, unconstrained", L.GREY))):
    for i, (k, lab) in enumerate(sets):
        n = R[k]["pairs_single"]
        p, lo, hi = wil(R[k][key][0], n)
        ax.bar(i + (j - 0.5) * 0.38, p, 0.36, color=c, label=name if i == 0 else None, yerr=[[p - lo], [hi - p]], capsize=4)
        ax.text(i + (j - 0.5) * 0.38, p + 4, f"{p:.0f}", ha="center")
ax.set_xticks(range(4), [s[1] for s in sets])
ax.set_ylim(0, 105)
ax.set_ylabel("% of single-ply pairs")
ax.legend(loc="upper left")
L.slide("02-01_move_vs_board", fig, "Top-1 move accuracy (green) vs exact-board accuracy without rules (grey) with Wilson 95% CIs. The legal-move constraint repairs most of the isolated square errors: it only has to choose among about 30-40 legal successors, not classify 64 squares. ChessFlow (low broadcast cameras) is the hard case; its failures are mostly frames where no board is found (136 of 645 pairs).")
# 03 flag trade-off
fig = L.new("Unexplained-change flag (v1): false alarms on true moves vs hits on real jumps")
ax = fig.add_axes([0.06, 0.12, 0.42, 0.72])
for src, c in (("yunker", L.GOOD), ("chessflow", L.BLUE)):
    v = R[f"{src}|all|aligned"]["flags"]
    pts = [(100 * v[q]["false_alarm_on_true_moves"][0] / v[q]["false_alarm_on_true_moves"][1], 100 * v[q]["hit_on_jumps"][0] / v[q]["hit_on_jumps"][1], q) for q in v]
    ax.scatter([p[0] for p in pts], [p[1] for p in pts], color=c, s=90, label=src)
    for p in pts:
        ax.annotate({"0.9": "gap q90", "0.95": "gap q95", "0.99": "gap q99", "occ": "occupancy >= 4"}[p[2]], (p[0] + 0.4, p[1] + 1), fontsize=10)
ax.plot([0, 30], [0, 30], "k:", lw=1)
ax.set_xlabel("false alarms on true single moves (%)")
ax.set_ylabel("hits on non-single-ply jumps (%)")
ax.legend()
L.slide("03-01_flag_v1", fig, "The v1 'unexplained change' flag (thresholds from train videos). The log-likelihood gap barely separates jumps from true moves (dotted line = no skill) because confidently misread squares inflate the gap on true moves; the occupancy-disagreement statistic is better (46% of jumps at 12% false alarms on YunkerChess) but still far from reliable. v2 (three-class change between frames) follows.")
# 04 examples
T, col = R["fit"]["T"], R["fit"]["colour"]
files = {}
for d in glob.glob("data/pieces/multiset/crops/yunker_test_s*"):
    if os.path.isdir(f"{d}/test"):
        for f in os.listdir(f"{d}/test"):
            files[f[:-4]] = f"{d}/test/{f}"
test = [p for p in RR.load("yunker", "test") if not p.get("fail") and p["b"]["ply"] - p["a"]["ply"] == 1]
ok, bad = [], []
for p in test:
    r = RR.score(p, T, col)
    if r is None:
        continue
    (ok if r["ok"] else bad).append(p)


def best_move(p):
    P = MR.p13(p["rb"]["A"][p["kn_align"]], T, col)
    lp = np.log(P)
    ll = lp[np.arange(64)[None, :], p["Y"]].sum(1)
    bd = MR.board_from(p["a"]["fen"], p["a"]["ply"])
    mv = MR.legal_moves(bd)
    return bd.san(mv[int(ll.argmax())]), mv[int(ll.argmax())]


def tile(p, tag):
    im = cv2.imread(files[p["b"]["id"]])
    san, mv = best_move(p)
    true_bd = MR.board_from(p["a"]["fen"], p["a"]["ply"])
    rb = np.roll(p["rb"]["rolled"], -p["kn_align"], axis=0)
    H = cv2.getPerspectiveTransform(np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32), rb.astype(np.float32))
    for sq, colr in ((mv.from_square, (0, 140, 255)), (mv.to_square, (0, 220, 0))):
        c = cv2.perspectiveTransform(np.array([[[sq % 8 + 0.5, sq // 8 + 0.5]]], np.float32), H).reshape(2)
        cv2.circle(im, tuple(np.round(c).astype(int)), max(6, im.shape[1] // 40), colr, 3)
    s = 560 / max(im.shape[:2])
    im = cv2.resize(im, None, fx=s, fy=s)
    cv2.putText(im, f"{tag}: read {san} (orange from, green to)", (6, 24), 0, 0.6, (0, 0, 0), 4)
    cv2.putText(im, f"{tag}: read {san} (orange from, green to)", (6, 24), 0, 0.6, (255, 255, 255), 2)
    return im


rng = np.random.default_rng(3)
ims = [tile(ok[i], "OK") for i in rng.choice(len(ok), 4, replace=False)] + [tile(bad[i], "WRONG") for i in rng.choice(len(bad), 4, replace=False)]
L.image_slide("04-01_examples", "Frames at t+1 with the move the reader chose (top: right moves, bottom: wrong moves)", L.mosaic(ims, 4, 470), "Held-out YunkerChess frames (frame at t+1), orange ring = source square and green ring = target square of the argmax legal move. Top row: correct moves, found with a fully automatic grid. Bottom row: wrong moves, usually hands over the board, a piece hidden behind another one, or two moves that differ by a few squares of an occluded region. Real frames are research-only and not committed.")
# 04b robot-like false alarms (E2)
E2 = json.load(open("results/pieces/overhead/e2_robot_like.json"))
fig = L.new("Robot-like check: false alarms of the change flag on Kripner's fixed camera (no hands)")
ax = fig.add_axes([0.06, 0.12, 0.9, 0.72])
groups = ["all 259", "source and target both on a-f", "source or target on g-h (arm)"]
variants = [("multiset|single", "multiset, single frames", L.GOOD), ("multiset|burst3", "multiset, mean of 3 frames", L.BLUE), ("multiset|burst5", "multiset, mean of 5 frames", L.ORANGE), ("t2vit|single", "ChessReD-only ViT-S, single", L.GREY)]
for j, (k, lab, c) in enumerate(variants):
    v = [float(E2[k][g][">= 2"].split("%")[0]) for g in groups]
    ax.bar(np.arange(3) + (j - 1.5) * 0.2, v, 0.19, color=c, label=lab)
    for i, x in enumerate(v):
        ax.text(i + (j - 1.5) * 0.2, x + 1, f"{x:.0f}", ha="center", fontsize=10)
ax.set_xticks(range(3), [g.replace(" (arm)", "\n(arm)") for g in groups])
ax.set_ylabel("episodes with >= 2 extra changed squares (%)")
ax.set_ylim(0, 105)
ax.legend(loc="upper left")
L.slide("04-02_robot_like_false_alarms", fig, "False alarms of the change statistic (>= 2 extra changed squares besides the expected {source, target}) between the first and last frame of Kripner's episodes: fixed camera, no hands. The multiset ViT-S has 14% (squares on a-f) to 22% (all) false alarms at >= 2 extra squares and 3-5% at >= 3; averaging the probabilities over several first/last frames makes it worse (the arm is already moving), and the ChessReD-only ViT-S is much worse (75%). So hands were not the only source of false alarms; the parked arm and per-square misreads also matter.")
# 05 limits
fig = L.new("What this does and does not show")
txt = """SHOWS
  - Given the exact previous position, legal-move scoring reads the human's move on 84% of held-out YunkerChess single-ply pairs (93% on
    validated frames) with fully automatic corners, where an unconstrained reader gets the whole board right on 51%.
  - Castling, en passant and promotion are covered (the true move is in the legal set for 99.4-100% of pairs).

DOES NOT SHOW (yet)
  - Illegal moves: the v1 'unexplained change' flag is weak (jump hits 6-46% at 5-12% false alarms). v2 (change between 3-class reads, tested on
    out-of-turn and illegal-piece moves) is the next experiment.
  - Error propagation: the position at t is assumed exactly known; game-level runs of plies are the next measurement.
  - The robot's setting: these are human-game video frames with hands, not an overhead no-hands camera.
Limits: one frame per position (only positions that stood still), no takeback pair isolated, one seed, thresholds from 55 train videos."""
fig.text(0.03, 0.9, txt, fontsize=15, va="top", linespacing=1.5)
L.slide("05-01_limits", fig, "Limits and next steps of the rules-layer prototype.")
print("rules deck done")
