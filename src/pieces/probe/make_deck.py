"""feh deck for the wrist-probe results: results/pieces/probe/feh/NN_name.png + captions/NN_name.txt.  python make_deck.py   then: feh -F --info 'cat captions/%n.txt' ... (see feh/README)"""
import json
import os
import pickle
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from core import ebin, uncertainty
from viewpoint import SQ, plan_viewpoint, square_xy

OUT = "results/pieces/probe"
D = f"{OUT}/feh"
os.makedirs(f"{D}/captions", exist_ok=True)
CAL = json.load(open(f"{OUT}/calib.json"))
PA = pickle.load(open(f"{OUT}/post_all.pkl", "rb"))
PR_S, PR_E = json.load(open(f"{OUT}/pairs_eval_same.json")), json.load(open(f"{OUT}/pairs_eval_t2.json"))
POOL = json.load(open(f"{OUT}/sim_pool.json"))
KR = json.load(open(f"{OUT}/kripner_overhead_uncertainty.json"))
plt.rcParams.update({"figure.figsize": (13, 7.2), "font.size": 13, "axes.spines.top": False, "axes.spines.right": False})
C = {"raw": "#9aa0a6", "val_T": "#1f77b4", "regime": "#d62728", "random": "#9aa0a6", "entropy": "#2ca02c", "eer": "#1f77b4", "oracle": "#111111"}


def save(name, cap):
    plt.tight_layout()
    plt.savefig(f"{D}/{name}.png", dpi=110)
    plt.close()
    open(f"{D}/captions/{name}.txt", "w").write(cap)


def rel(ax, P, y, label, col, nb=10):
    occ = y > 0
    pm, ok = P.max(1)[occ], (P.argmax(1) == y)[occ]
    o = np.argsort(pm)
    xs, ys = [], []
    for ch in np.array_split(o, nb):
        xs.append(pm[ch].mean())
        ys.append(ok[ch].mean())
    ax.plot(xs, ys, "o-", color=col, label=label)


# 01 reliability
fig, axs = plt.subplots(1, 3, figsize=(15, 5.5))
for ax, (nm, title, cns) in zip(axs, (("fenit", "Fenit (new set; 78% right)", ("raw", "val_T", "regime_Tbin(cv)")), ("vid_test", "held-out video frames (98%)", ("raw", "val_T", "regime_Tbin(fenit)")), ("reds_test", "ChessReD test (99%)", ("raw", "val_T", "regime_Tbin(fenit)")))):
    P, y, e = PA[nm]
    for cn, col, lab in zip(cns, (C["raw"], C["val_T"], C["regime"]), ("raw", "val-fitted T", "Fenit regime T")):
        rel(ax, P[cn], y, lab, col)
    ax.plot([0, 1], [0, 1], "k--", lw=1)
    ax.set_title(title)
    ax.set_xlabel("predicted confidence (occupied squares)")
    ax.set_xlim(0.2, 1.01)
    ax.set_ylim(0.2, 1.01)
axs[0].set_ylabel("observed accuracy")
axs[0].legend(loc="upper left")
save("01_reliability", "Reliability of the 13-class top-1 probability on occupied squares, 10 equal-mass bins. The val-fitted temperature is on the diagonal on in-distribution sets (video, ChessReD) but sits far BELOW it on Fenit (overconfident: it says 0.94 and is right 79%). The per-elevation temperature fitted on Fenit with game-grouped CV fixes Fenit and costs a little in distribution. Calibration must be fitted on the camera/set it will be used on.")

# 02 ECE
fig, ax = plt.subplots(figsize=(11, 6))
names = [("vid_test", "video test"), ("reds_test", "ChessReD test"), ("fenit", "Fenit")]
cn_map = {"vid_test": ("raw", "val_T", "regime_Tbin(fenit)"), "reds_test": ("raw", "val_T", "regime_Tbin(fenit)"), "fenit": ("raw", "val_T", "regime_Tbin(cv)")}
w = 0.26
for k, (cl, col) in enumerate(zip(("raw", "val-fitted T", "Fenit regime T"), (C["raw"], C["val_T"], C["regime"]))):
    v = [CAL["calib"][s][cn_map[s][k]]["all"]["ece_occ"] for s, _ in names]
    ax.bar(np.arange(3) + (k - 1) * w, v, w, color=col, label=cl)
    for i, x in enumerate(v):
        ax.text(i + (k - 1) * w, x + 0.003, f"{x:.3f}", ha="center", fontsize=11)
ax.set_xticks(range(3))
ax.set_xticklabels([n for _, n in names])
ax.set_ylabel("ECE, occupied squares (lower is better)")
ax.legend()
save("02_ece", "Expected calibration error of the top-1 probability on occupied squares (15 equal-mass bins). Raw model: 0.09-0.19 (underconfident in distribution, T = 0.68 would fix it). Val-fitted T: 0.003-0.013 in distribution but 0.15 on Fenit. Regime T (fitted on Fenit; for Fenit itself scored by grouped CV): 0.016-0.07. Empties are 65% of squares and flatter the pooled ECE, so occupied squares are reported.")

# 03 uncertainty predicts errors
fig, axs = plt.subplots(1, 2, figsize=(14, 6))
ks = [1, 2, 4, 8]
for key, lab, col, ls in (("fenit|regime_Tbin(cv)|score", "Fenit, 1-p_max", C["regime"], "-"), ("fenit|regime_Tbin(cv)|random", "Fenit, random", C["regime"], ":"), ("vid_test|val_T|score", "video test, 1-p_max", C["val_T"], "-"), ("vid_test|val_T|random", "video test, random", C["val_T"], ":"), ("reds_test|val_T|score", "ChessReD test, 1-p_max", C["entropy"], "-")):
    v = CAL["uncertainty"][key]["share_of_errors_in_top_k"]
    axs[0].plot(ks, [100 * v[str(k)] for k in ks], "o" + ls, color=col, label=lab)
axs[0].set_xlabel("k = most uncertain squares of the board (probe budget)")
axs[0].set_ylabel("% of the board's errors inside them")
axs[0].legend()
for key, lab, col in (("fenit|regime_Tbin(cv)", "Fenit", C["regime"]), ("vid_test|val_T", "video test", C["val_T"]), ("reds_test|val_T", "ChessReD test", C["entropy"])):
    r = CAL["risk_coverage"][key]
    axs[1].plot([100 * c for c in r["coverage"]], [100 * x for x in r["error_rate"]], "o-", color=col, label=lab)
axs[1].set_xlabel("coverage: % of occupied squares kept (most confident first)")
axs[1].set_ylabel("error rate among kept squares (%)")
axs[1].legend()
save("03_uncertainty_predicts_errors", "Left: share of a board's wrong squares that fall inside its k most uncertain squares (1 - p_max). With a budget of 4 looks, 45% of Fenit's errors (6% by chance), 79% on video and 70% on ChessReD are covered. Right: risk-coverage on occupied squares: dropping the 10% least confident squares cuts the Fenit error rate from 21% to 16%, and the video error rate from 2.2% to 0.3%.")

# 04 Kripner king
fig, ax = plt.subplots(figsize=(10, 6))
labs = ["raw", "val_T", "fenit_bin1"]
t4 = [100 * KR[k]["frac_king_in_top4_uncertain"] for k in labs]
t8 = [100 * KR[k]["frac_king_in_top8_uncertain"] for k in labs]
cf = [100 * KR[k]["frac_conf_gt_0_8"] for k in labs]
x = np.arange(3)
ax.bar(x - 0.27, t4, 0.27, label="king's square among the 4 most uncertain", color=C["eer"])
ax.bar(x, t8, 0.27, label="among the 8 most uncertain", color=C["entropy"])
ax.bar(x + 0.27, cf, 0.27, label="wrong call made with confidence > 0.8", color=C["regime"])
ax.set_xticks(x)
ax.set_xticklabels(["raw", "val-fitted T", "Fenit regime T (45-60 deg bin)"])
ax.set_ylabel("% of 363 Kripner frames (lone king, files a-f)")
ax.legend(loc="upper right", fontsize=11)
save("04_kripner_king", "Real robot overhead camera (Kripner, lone king, the model calls it K only 5.8% of the time). The king's square is among the 4 most uncertain squares of the board in 88% of frames with the raw posterior, so an uncertainty-driven probe would look at it. The val-fitted temperature (sharpening) would hide the problem: 57% of the wrong calls get confidence > 0.8. Calibrate on the robot camera.")

# 05 pairs
fig, axs = plt.subplots(1, 3, figsize=(17, 5.8))
BUD = [0, 1, 2, 4, 8, 64]
for ax, (nm, title, PR) in zip(axs, (("chessred", "ChessReD pairs (369, first look 45-67 deg)", PR_S), ("fenit", "Fenit pairs (78), same reader", PR_S), ("fenit", "Fenit pairs, probe read by the ChessReD-only ViT", PR_E))):
    for pol in ("random", "entropy", "eer", "oracle"):
        ys = [PR[nm]["rows"][f"{pol}|{N}"]["wrong_per_board"] if f"{pol}|{N}" in PR[nm]["rows"] else PR[nm]["rows"]["eer|0"]["wrong_per_board"] for N in BUD]
        ax.plot(range(len(BUD)), ys, "o-", color=C[pol], label={"eer": "expected error reduction"}.get(pol, pol))
    ax.set_xticks(range(len(BUD)))
    ax.set_xticklabels(["0", "1", "2", "4", "8", "all"])
    ax.set_xlabel("probes per board")
    ax.set_title(title, fontsize=12)
axs[0].set_ylabel("wrong squares per board (shared squares)")
axs[0].legend()
save("05_pairs_probe_curves", "Real square-level pairs (first look = steeper photo, probe = flatter photo of the same game within <= 8 changed squares, evaluated on the squares that did not change). ChessReD: 0.13 wrong squares/board and 11% of boards wrong fall to 0.04 and 3% with 4 uncertainty-chosen probes; random probes do nothing (0.10). Fenit (new piece set, 78% right): probes help only a little (2.7 -> 2.1 at 8 probes) because the probe photo is read as wrongly as the first look (errors are systematic: pawn->bishop, king->bishop), and the oracle shows the same ceiling. A different reader for the probe (right panel) decorrelates the errors: 1.41 when every square is probed.")

# 06 boards right
fig, axs = plt.subplots(1, 2, figsize=(14, 6))
for ax, (nm, title) in zip(axs, (("chessred", "ChessReD pairs"), ("fenit", "Fenit pairs"))):
    for pol in ("random", "eer", "oracle"):
        ys = [100 * PR_S[nm]["rows"][f"{pol}|{N}"]["boards_right"] if f"{pol}|{N}" in PR_S[nm]["rows"] else 100 * PR_S[nm]["rows"]["eer|0"]["boards_right"] for N in BUD]
        ax.plot(range(len(BUD)), ys, "o-", color=C[pol], label={"eer": "expected error reduction"}.get(pol, pol))
    ax.set_xticks(range(len(BUD)))
    ax.set_xticklabels(["0", "1", "2", "4", "8", "all"])
    ax.set_title(title)
    ax.set_xlabel("probes per board")
axs[0].set_ylabel("boards with every shared square right (%)")
axs[0].legend()
save("06_boards_right", "Boards fully right (all shared squares correct) against the number of probes. ChessReD: 89% -> 94% (1 probe) -> 97% (4) -> 98% (8), random probing stays at 89%. Fenit: 38% -> 45% with one probe, and then it is stuck at 46-47% (the piece-type confusions are the same in both looks).")

# 07 pool sim
fig, axs = plt.subplots(1, 2, figsize=(14, 6))
B2 = [0, 1, 2, 4, 8, 16]
for ax, pn, t in zip(axs, ("indist", "fenit"), ("probe accuracy = in-distribution 30-60 deg (optimistic)", "probe accuracy = Fenit 30-60 deg, other sequences (pessimistic)")):
    for pol in ("random", "entropy", "eer", "oracle"):
        ax.plot(range(len(B2)), [POOL[pn][f"tempered|{pol}|{N}"]["wrong_per_board"] for N in B2], "o-", color=C[pol], label={"eer": "expected error reduction"}.get(pol, pol))
    ax.set_xticks(range(len(B2)))
    ax.set_xticklabels([str(n) for n in B2])
    ax.set_title(t, fontsize=12)
    ax.set_xlabel("probes per board")
axs[0].set_ylabel(f"wrong squares per board (Fenit first looks >= 50 deg, n={POOL['n_first']})")
axs[0].legend()
save("07_class_pool_simulation", "Class-pool simulation: first look = steep Fenit photo; each probe returns a real calibrated reading of a random square of the same true class from 30-60 deg photos (independent errors). With the accurate in-distribution wrist look the board goes from the first-look error to far fewer errors in 16 probes; with the Fenit-quality wrist look the gain is small. The gap between the panels is the value of a good wrist look; our real close-range wrist accuracy is unmeasured.")

# 08 viewpoints
fig, ax = plt.subplots(figsize=(8.5, 8.5))
cls = np.zeros(64, int)
for s, c in ((27, 3), (19, 6), (28, 2), (35, 5), (36, 10), (20, 1), (26, 8)):
    cls[s] = c
for s in range(64):
    xy = square_xy(s)
    ax.add_patch(plt.Rectangle(xy - SQ / 2, SQ, SQ, color="#d9c3a0" if (s // 8 + s % 8) % 2 else "#8a6b4a"))
    if cls[s]:
        ax.text(*xy, "PNBRQKpnbrqk"[cls[s] - 1], ha="center", va="center", fontsize=13, weight="bold", color="white" if cls[s] > 6 else "black")
for tsq, col in ((27, "#d62728"), (36, "#1f77b4"), (19, "#2ca02c")):
    v = plan_viewpoint(tsq, cls)
    ax.plot(*v["position"][:2], "s", color=col, ms=11)
    ax.annotate("", xy=v["look_at"][:2], xytext=v["position"][:2], arrowprops=dict(arrowstyle="->", color=col, lw=2))
    ax.text(v["position"][0] + 5, v["position"][1] + 5, f"{v['elevation']:.0f} deg, az {v['azimuth_deg']:.0f}{'' if v['clear'] else ' (blocked)'}", color=col, fontsize=10)
ax.plot(0, -260, "k^", ms=14)
ax.text(8, -258, "robot base", fontsize=11)
ax.set_xlim(-230, 230)
ax.set_ylim(-290, 200)
ax.set_aspect("equal")
ax.set_xlabel("mm along the files (a to h)")
ax.set_ylabel("mm along the ranks (1 to 8)")
save("08_viewpoints", "Geometric wrist viewpoints (top view, board frame, mm; 30.9 mm squares): camera squares, arrows to the target's mid-height, 180 mm stand-off, 45 deg elevation (30-60 allowed). The azimuth is the candidate (8) that keeps the line of sight clear of taller neighbours, lies inside the arm's reach ring around the base, and is nearest the base side. A stated approximation: no FK/IK or joint limits (src/pieces/probe/viewpoint.py; the IK agent's wrist_cam.py will supply the real pose).")

# 00 overview (text)
fig = plt.figure(figsize=(13, 7.2))
fig.text(0.04, 0.93, "Wrist camera as a second look: what the numbers say", fontsize=24, weight="bold")
ce, fe = PR_S["chessred"]["rows"], PR_S["fenit"]["rows"]
lines = [  # noqa
    "1. Uncertainty is usable but must be calibrated per camera/set: val-fitted T gives ECE 0.003-0.013 in distribution",
    "    but 0.15 on Fenit (says 0.94, right 79%); per-elevation T fitted with grouped CV: 0.07 on Fenit.",
    f"2. It predicts errors: a board's 4 most uncertain squares hold 45% (Fenit), 79% (video),\n    70% (ChessReD) of its errors (random: 6-12%).",
    "3. On Kripner's robot overhead frames the king's square is among the 4 most uncertain squares in 88% of frames.",
    f"4. Real pairs, ChessReD: 4 probes cut wrong squares/board {ce['eer|0']['wrong_per_board']:.2f} -> {ce['eer|4']['wrong_per_board']:.2f}, boards right {100 * ce['eer|0']['boards_right']:.0f}% -> {100 * ce['eer|4']['boards_right']:.0f}%; random: {ce['random|4']['wrong_per_board']:.2f}.",
    f"5. Real pairs, Fenit (new set): only {fe['eer|0']['wrong_per_board']:.1f} -> {fe['eer|8']['wrong_per_board']:.1f} with 8 probes: errors of two looks are systematic; a different reader helps.",
    "6. Not measured: the real close-range wrist camera on pieces (needs the FK/hand-eye module); king test (5b) pending.",
]
for i, l in enumerate(lines):
    fig.text(0.04, 0.84 - i * 0.105, l, fontsize=14.5)
plt.savefig(f"{D}/00_overview.png", dpi=110)
plt.close()
open(f"{D}/captions/00_overview.txt", "w").write("Overview: calibrated per-square uncertainty, probe policy and fusion for the wrist camera second look (issue #21, PR #25). Slides: 01 reliability, 02 ECE, 03 uncertainty predicts errors, 04 Kripner king, 05-06 real pairs, 07 class-pool simulation, 08 viewpoints.")
print("deck ->", D)
