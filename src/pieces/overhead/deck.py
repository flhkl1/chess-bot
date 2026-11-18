# ruff: noqa: SIM115
"""Part 1 deck: results/pieces/real/overhead/feh/ (gitignored: contains frames from Kripner's dataset)."""
import json
import sys

import cv2
import numpy as np

sys.path[:0] = ["src/pieces/real/stress", "src/pieces/overhead", "src/pieces", "src/board"]
import deck_lib as L
import matplotlib.pyplot as plt
from eval_king import SQ, moves
from score import load_calib, oriented

L.OUT = "results/pieces/real/overhead/feh"
R = json.load(open("results/pieces/overhead/king_eval.json"))
X = json.load(open("results/pieces/overhead/king_extras.json"))
MOD = [("base", "BASE", L.GREY), ("t2vit", "ChessReD-only ViT-S", L.BLUE), ("multiset", "NEW multiset ViT-S upright", L.GOOD)]
num = lambda s: float(s.split("%")[0])  # noqa: E731
# ---- 01 overview
cells = []
for tag, lab, _ in MOD:
    for src, sl in (("cons", "fixed-camera consensus grid"), ("median", "per-episode median grid"), ("frame", "per-frame grid")):
        r = R[f"{tag}|{src}|all259"]
        both = r["move_by_region"]["src a-f / tgt a-f"]
        cells.append([lab, sl, r["a-f"]["king_called_occupied"].split(" (")[0], r["a-f"]["most_occupied_is_king"].split(" (")[0], r["g-h"]["king_called_occupied"].split(" (")[0], r["move"]["a_known_source_exact"].split(" (")[0], both["a_known_source"].split(" (")[0], r["move"]["b_no_prior_exact"].split(" (")[0], both["b_no_prior"].split(" (")[0]])
fig = L.new("Overhead camera (Kripner real, 259 episodes): can we read the move?")
ax = fig.add_axes([0.01, 0.03, 0.98, 0.84])
ax.axis("off")
t = ax.table(cellText=cells, colLabels=["classifier", "corners", "king on a-f:\ncalled occupied", "most-occupied\n= king", "king on g-h\n(arm): occupied", "MOVE (a) known\nsource, all", "(a) both squares\non a-f", "MOVE (b) no\nprior, all", "(b) both squares\non a-f"], cellLoc="center", loc="upper center")
t.auto_set_font_size(False)
t.set_fontsize(11)
t.scale(1, 2.4)
for (r_, c_), cell in t.get_celld().items():
    cell.set_edgecolor("#ccc")
    if r_ == 0:
        cell.set_facecolor("#e9eef5")
        cell.set_text_props(weight="bold")
    elif cells[r_ - 1][0].startswith("NEW"):
        cell.set_facecolor("#e3f3ef")
L.slide("01-01_overview", fig, "Overview. First and last frame of all 259 successful episodes, a lone white king moving source -> target. With the fixed-camera grid, the new multiset ViT-S calls the king's square occupied 99.4% and finds it as the most-occupied square 98.6% of the time when the king is on files a-f, and reads the exact move (source and target) in 99.2% of the 127 episodes whose source and target are both on a-f, with no prior at all (variant b). Over all 259 episodes the exact-move rate is 79.5% with the known source (a) and 71.4% with none (b): the loss is the parked arm covering files g-h at the start/end of every episode. A per-frame grid (arm in view) is unusable (see corner slides).")
# ---- 02 corners
sh = cv2.imread("data/kripner_real/qa/median_grid_0.jpg")
L.image_slide("02-01_corners_median_QA", "Corners from the per-episode median image: 20 of the 60 QA episodes (red dot = a1, from the fixed-camera prior)", sh, "Corner QA: 60 random episodes viewed by eye with the grid and the a1 marker; the grid is on the squares and a1 is top-right in 56 of 60 (93.3%). The 4 failures (ep 18, 24, 36, 91, all in the first 100 episodes) are sub-lattice fits; here 3 of them are in this sheet. Automatic proxy on all 259 episodes: 95.0% of the median grids lie within 0.25 square of the fixed-camera consensus grid. Orientation (a1) comes from the camera prior, not the automatic rule.")
L.image_slide("02-02_corners_per_frame", "Per-frame detection on first/last frames (arm parked over the left side): grid and its error vs the fixed-camera grid", cv2.imread("data/kripner_real/qa/frame_grids.jpg"), "Per-frame detection with the arm in view: only 27% of the first/last frames agree with the median grid within 0.25 square (median disagreement 1.05 square). The refinement locks onto a sub-lattice next to the arm (labels err = max corner error in squares vs the fixed-camera grid). Conclusion: use an arm-free image or the fixed calibration, never a per-frame detection with the arm over the board.")
# ---- 03 corner sources
fig = L.new("Corner source: consensus vs median image vs per-frame (NEW multiset ViT-S)")
ax = fig.add_axes([0.06, 0.12, 0.42, 0.72])
srcs = [("cons", "fixed-camera\nconsensus"), ("median", "per-episode\nmedian"), ("frame", "per-frame")]
for k, (m, lab) in enumerate([("a_known_source_exact", "move (a) known source"), ("b_no_prior_exact", "move (b) no prior")]):
    v = [num(R[f"multiset|{s}|all259"]["move"][m]) for s, _ in srcs]
    ax.bar(np.arange(3) + (k - 0.5) * 0.36, v, 0.34, color=[L.GOOD, L.BLUE][k], label=lab)
    for i, x in enumerate(v):
        ax.text(i + (k - 0.5) * 0.36, x + 1, f"{x:.0f}", ha="center")
ax.set_xticks(range(3), [s[1] for s in srcs])
ax.set_ylim(0, 100)
ax.set_ylabel("exact move, all 259 episodes (%)")
ax.legend(loc="upper right")
ax = fig.add_axes([0.56, 0.12, 0.42, 0.72])
for k, (m, lab) in enumerate([("king_called_occupied", "king called occupied"), ("most_occupied_is_king", "most-occupied = king")]):
    v = [num(R[f"multiset|{s}|all259"]["a-f"][m]) for s, _ in srcs]
    ax.bar(np.arange(3) + (k - 0.5) * 0.36, v, 0.34, color=[L.GOOD, L.BLUE][k], label=lab)
    for i, x in enumerate(v):
        ax.text(i + (k - 0.5) * 0.36, x + 1, f"{x:.0f}", ha="center")
ax.set_xticks(range(3), [s[1] for s in srcs])
ax.set_ylim(0, 100)
ax.set_ylabel("king on files a-f (%)")
L.slide("03-01_corner_source", fig, "How much the corners matter: with the per-frame detection the king is found 61% of the time and moves are read 50% / 28%; with the per-episode median grid 94.5% and 76% / 69%; with the fixed-camera consensus grid 98.6% and 80% / 71%. The consensus grid is what the robot will have (camera fixed to the table); it is derived from the detector outputs on the median images, without labels.")
# ---- 04 move by region
fig = L.new("Move detection by where the king starts and ends (fixed-camera grid)")
regs = ["src a-f / tgt a-f", "src g-h / tgt a-f", "src a-f / tgt g-h", "src g-h / tgt g-h"]
for row, (var, vname) in enumerate((("a_known_source", "(a) known source"), ("b_no_prior", "(b) no prior"))):
    ax = fig.add_axes([0.05, 0.54 - row * 0.45, 0.92, 0.34])
    for k, (tag, lab, c) in enumerate(MOD):
        v = [num(R[f"{tag}|cons|all259"]["move_by_region"][g][var]) for g in regs]
        ax.bar(np.arange(4) + (k - 1) * 0.27, v, 0.26, color=c, label=lab if row == 0 else None)
        for i, x in enumerate(v):
            ax.text(i + (k - 1) * 0.27, x + 1, f"{x:.0f}", ha="center", fontsize=10)
    ax.set_xticks(range(4), [f"{g}\n(n={R['multiset|cons|all259']['move_by_region'][g]['n']})" for g in regs])
    ax.set_ylabel(f"exact move {vname} (%)")
    ax.set_ylim(0, 105)
    if row == 0:
        ax.legend(ncol=3, loc="lower left", fontsize=11)
L.slide("04-01_move_by_region", fig, "Exact move rate by region of the board. Both squares on files a-f (127 episodes): the multiset ViT-S reads the move exactly in 126/127 (99.2%) with or without knowing the source; the ChessReD-only ViT-S 100% / 91% and BASE 53% / 82%. When the target is on g-h (the arm parks there at the end) the multiset model drops to 26-48% (ChessReD-only ViT-S 22-48%, BASE 4-37%); knowing the source helps only when the king starts under the arm. This is an arm-parking artefact of the recordings, not a limit of occupancy reading.")
# ---- 05 what the king is called
fig = L.new("What the lone king is called (files a-f frames, fixed-camera grid)")
ax = fig.add_axes([0.06, 0.12, 0.6, 0.72])
cls = ["K", "Q", "R", "B", "N", "P", "E"]
cols = [L.GOOD, L.BLUE, L.ORANGE, L.BAD, L.GREY, "#bbbbbb", "#333333"]
bot = np.zeros(3)
for c, col in zip(cls, cols, strict=True):
    v = np.array([100 * X[t]["king_called"][c] / sum(X[t]["king_called"].values()) for t, _, _ in MOD])
    ax.bar(range(3), v, bottom=bot, color=col, label={"E": "empty"}.get(c, c))
    for i, x in enumerate(v):
        if x > 4:
            ax.text(i, bot[i] + x / 2, f"{x:.0f}", ha="center", color="white")
    bot += v
ax.set_xticks(range(3), [m[1] for m in MOD])
ax.set_ylabel("% of the 363 frames")
ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1))
L.slide("05-01_king_called", fig, "From the overhead camera the piece TYPE is the weak point: the ChessReD-only ViT-S calls the king 'K' on 74% of frames (78% type recall), BASE 33%, but the new multiset ViT-S only 6% (it says bishop 62%). Occupancy and white/black colour are fine (99%); type from the top is where the video-trained model regresses, because the video data has no overhead views. Consequence for the Nov 21 decision: move-tracking from a known start (occupancy only) is feasible, reading piece types overhead is not yet.")
# ---- 06 examples
(m1, m2), hint = load_calib()
cons = np.array(json.load(open("data/kripner_real/consensus.json"))["consensus"])
d = np.load("results/pieces/overhead/probs_multiset.npz")
OUT = np.array([[0, 0], [8, 0], [8, 8], [0, 8]], np.float32)
Hc = cv2.getPerspectiveTransform(OUT, cons.astype(np.float32))


def example(ep, kind):
    im = cv2.remap(cv2.imread(f"data/kripner_real/frames/ep{ep:03d}_{kind}.jpg"), m1, m2, cv2.INTER_LINEAR)
    P = d[f"{ep}_{kind}_cons"]
    po = 1 - P[:, 0]
    ks = SQ.index(moves[str(ep)]["source" if kind == "first" else "target"])
    for s in range(64):
        c = cv2.perspectiveTransform(np.array([[[s % 8 + 0.5, s // 8 + 0.5]]], np.float32), Hc).reshape(2)
        if po[s] > 0.5:
            cv2.circle(im, tuple(np.round(c).astype(int)), 7, (0, 200, 0) if s == ks else (0, 0, 255), 2)
        elif s == ks:
            cv2.circle(im, tuple(np.round(c).astype(int)), 11, (255, 128, 0), 2)
    x0, y0 = np.maximum((cons.min(0) - 50).astype(int), 0)
    x1, y1 = (cons.max(0) + 50).astype(int)
    t = cv2.resize(im[y0:y1, x0:x1], (440, 440))
    cv2.putText(t, f"ep{ep} {kind} king@{SQ[ks]} top={SQ[int(po.argmax())]}", (5, 22), 0, 0.55, (255, 255, 255), 2)
    return t


good, bad = [], []
for ep in sorted(int(e) for e in moves if int(e) not in (20, 94)):
    r = [x for x in __import__("eval_king").evaluate(d, [ep], "cons") if x["kind"] == "move"]
    if r:
        (good if r[0]["b_exact"] else bad).append(ep)
ims = [example(ep, k) for ep in good[::40][:3] for k in ("first", "last")] + [example(ep, k) for ep in bad[::12][:3] for k in ("first", "last")]
labs = []
L.image_slide("06-01_examples", "Move reading: top = exact, bottom = failures (green: king found, red: false occupied, blue: king missed)", np.vstack([np.hstack(ims[i : i + 4]) for i in range(0, 12, 4)]) if len(ims) == 12 else np.vstack([np.hstack(ims[i : i + 4]) for i in range(0, len(ims) - len(ims) % 4, 4)]), "Real frames, first and last of an episode (undistorted, fixed-camera grid). Top: moves read exactly (king found as the only occupied square at both ends). Bottom: failures: the parked arm over files g-h is called occupied (red rings) and/or hides the king (blue ring = missed king).")
# ---- 07 old subset comparison
fig = L.new("Old 44-episode subset: against the 2026-11-06 baseline (ChessReD-only occupancy CNN)")
rows = [["2026-11-06 CNN (per-episode median grid)", "78.0%", "52.5%", "0.08", "-"]]
for tag, lab, _ in MOD:
    for src in ("median", "cons"):
        r = R[f"{tag}|{src}|old44"]
        rows.append([f"{lab} ({'median grid' if src == 'median' else 'consensus grid'})", r["a-f"]["most_occupied_is_king"].split(" (")[0], r["a-f"]["king_called_occupied"].split(" (")[0], str(r["a-f"]["false_occupied_per_frame_af"]), r["move"]["a_known_source_exact"].split(" (")[0]])
ax = fig.add_axes([0.01, 0.05, 0.98, 0.8])
ax.axis("off")
t = ax.table(cellText=rows, colLabels=["classifier", "most-occupied = king (a-f)", "king's square occupied (a-f)", "false-occupied squares / frame (a-f)", "move exact (a), 44 episodes"], cellLoc="center", loc="upper center")
t.auto_set_font_size(False)
t.set_fontsize(13)
t.scale(1, 2.6)
L.slide("06-02_old_subset", fig, "Direct comparison on the old 44-episode subset (every 6th episode, files a-f, first and last frames, 59 frames on a-f): the new model finds the king as the most-occupied square 89.8% (median grid) / 98.3% (consensus) vs 78.0% for the 2026-11-06 occupancy CNN, calls the king's square occupied 93-100% vs 52.5%, with 0.03-0.05 false-occupied squares per frame vs 0.08. 44 episodes: wide CIs (see RESULTS.md).")
# ---- 08 verdict
fig = L.new("Can the robot read the move from the overhead camera?")
txt = """YES for move tracking from a known position (occupancy only):
  - Both squares clear of the arm (127 of 259 episodes): exact move 126/127 = 99.2% (CI 96-100) without any prior (b), same with the source known (a).
  - All 259 episodes: 79.5% (a) / 71.4% (b). Every miss involves files g-h, where the recordings park the arm at the start/end of episodes
    (target on g-h: 43-48%). With the arm parked elsewhere the same code is at 99%.

NO (not yet) for piece TYPE from the overhead camera:
  - the new multiset ViT-S calls the lone king 'K' only 6% (62% bishop); the ChessReD-only ViT-S 74%. Video data has no overhead views.
  - Fenit overhead exact boards: 3% (multiset), so full-FEN reading from above is not ready.

CORNERS: per-frame detection with the arm in view is unreliable (27%); use the fixed-camera calibration (consensus grid) or an arm-free median image (93-95%).

DECISION INPUT FOR NOV 21: plan on move-tracking from a known start position (occupancy diff + legal-move rules), not on reading pieces overhead.
NEXT: (1) park the arm off the board before the photo; (2) add overhead-view training data (SO-101 frames with the same FEN-validated labelling, not Fenit);
(3) part 2: the legal-move layer on video frames (issue #7)."""
fig.text(0.03, 0.9, txt, fontsize=15, va="top", linespacing=1.5)
L.slide("07-01_verdict", fig, "Verdict for the Nov 21 decision: occupancy-based move tracking works from the overhead camera when the arm is out of the way; piece-type reading from above is not good enough yet.")
print("deck done")
