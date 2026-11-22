"""Local feh deck (shows Fenit photos: gitignored, results/pieces/backbones/feh_local/): old-data vs combined-data S/B/L, paired Fenit CIs, the 4 worst Fenit boards with the colour swaps marked.
  python deck_combined.py FENIT_DIR(with fenit_all_<m>.json)   (cwd = repo root; Fenit photos read from git origin/main:dataset/images/fenit)"""
import json
import os
import subprocess
import sys

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

FD = sys.argv[1]
O = "results/pieces/backbones/feh_local"
os.makedirs(f"{O}/captions", exist_ok=True)
T = {r["name"]: r for r in json.load(open("results/pieces/backbones/table.json"))}
plt.rcParams.update({"font.size": 14, "axes.spines.top": False, "axes.spines.right": False})
OLD, NEW = "#8aa0b8", "#1f6fb4"


def save(fig, name, cap):
    fig.savefig(f"{O}/{name}.png", dpi=110, bbox_inches="tight")
    plt.close(fig)
    open(f"{O}/captions/{name}.png.txt", "w").write(cap)


def val(m, k):
    r = T[m]
    return {"fenit": r["fenit"]["all"]["exact"], "chessq": r["chessq"]["auto50"]["exact"], "mean": r["unseen_mean_exact"], "video": r["video"]["exact"], "chessred": r["chessred"]["exact"]}[k]


S = [("DINOv2-S", "dinov2_s"), ("DINOv2-B", "dinov2_b"), ("DINOv2-L", "dinov2_l")]
f, ax = plt.subplots(1, 3, figsize=(19, 5.5))
for a, (k, t) in zip(ax, (("fenit", "Fenit (unseen sets, 299 photos)"), ("chessq", "ChessQ automatic 50 (unseen)"), ("video", "held-out videos (in-domain)"))):
    x = np.arange(3)
    a.bar(x - 0.2, [val(m, k) for _, m in S], 0.4, color=OLD, label="old data (13k boards)")
    a.bar(x + 0.2, [val(m + "_comb", k) for _, m in S], 0.4, color=NEW, label="combined data (26k boards)")
    for i, (_, m) in enumerate(S):
        a.text(i - 0.2, val(m, k) + 1, f"{val(m, k):.0f}", ha="center")
        a.text(i + 0.2, val(m + "_comb", k) + 1, f"{val(m + '_comb', k):.0f}", ha="center")
    a.set_xticks(x, [n for n, _ in S])
    a.set_title(t, fontsize=13)
    a.set_ylabel("boards fully right, %")
ax[0].set_ylim(0, 72)
ax[0].legend(loc="upper left", fontsize=11)
f.suptitle("00 Twice the data: large gains on Fenit for every trunk; ChessQ-50 (50 photos) mixed (S up, B and L slightly down)", fontsize=15)
save(f, "00_overview", "Same recipe, three trunks, trained on the old data (13k boards) and on the #59 combined data (26k boards: full ChessReD, YunkerChess, ChessFlow, samryan18, harvest). Exact boards, %. Fenit gains +5 (S), +16 (B), +12 (L) points; ChessQ-50 (only 50 photos, automatic corners) is mixed: S 10 to 24, B 32 to 30, L 36 to 32 (within its noise). DINOv2-L combined is the recommended reader.")

f, ax = plt.subplots(figsize=(13, 3.6))
ax.axis("off")
rows = [["trunk", "videos", "ChessReD", "ChessQ-50", "Fenit", "mean unseen", "Kripner king K"]]
for n, m in S:
    for suf, lab in (("", "old"), ("_comb", "combined")):
        r = T[m + suf]
        rows.append([f"{n} {lab}", f"{val(m + suf, 'video'):.1f}", f"{val(m + suf, 'chessred'):.1f}", f"{val(m + suf, 'chessq'):.0f}", f"{val(m + suf, 'fenit'):.0f}", f"{val(m + suf, 'mean'):.1f}", f"{r['kripner'].get('king_type', 0):.0f}%"])
tb = ax.table(cellText=rows[1:], colLabels=rows[0], loc="center", cellLoc="center")
tb.auto_set_font_size(False)
tb.set_fontsize(12)
tb.scale(1.15, 1.6)
tb.auto_set_column_width(list(range(7)))
for (i, j), c in tb.get_celld().items():
    if i > 0 and rows[i][0].endswith("combined"):
        c.set_facecolor("#dbe8f5")
save(f, "01_table", "Exact boards %, every column the same scorer. Videos, ChessReD: in-domain test sets. ChessQ-50 and Fenit: sets never trained on. Kripner: robot overhead camera, king called K (one set, noisy). Blue rows: combined data.")

P1 = json.load(open("results/pieces/backbones/paired_fenit_comb_vs_B.json"))
P2 = json.load(open("results/pieces/backbones/paired_fenit_comb_vs_L.json"))
rows_p = [("S: new data", None), ("B: new data", P1["dinov2_b_comb"]), ("L: new data", P2["dinov2_l_comb"]), ("L combined vs B combined", P2["dinov2_b_comb"])]
# S: gate numbers from the PR comment (paired, same bootstrap)
rows_p[0] = ("S: new data", {"all": {"exact_pts": [5.69, 0.41, 11.11]}, "elev45-60": {"exact_pts": [14.46, 7.14, 25.4]}})
# L combined vs B combined: B-comb vs L-old is in P2; compute here against L comb
f, ax = plt.subplots(figsize=(11, 4.8))
for i, (n, d) in enumerate(rows_p[:3]):
    for off, tag, c in ((-0.12, "all", NEW), (0.12, "elev45-60", "#c0392b")):
        v, lo, hi = d[tag]["exact_pts"]
        ax.errorbar(v, i + off, xerr=[[v - lo], [hi - v]], fmt="o", color=c, capsize=4, label=("all 299 photos" if tag == "all" else "elevation 45-60 deg (83 photos)") if i == 0 else None)
ax.axvline(0, color="k", lw=1)
ax.set_yticks(range(3), [n for n, _ in rows_p[:3]])
ax.set_xlabel("Fenit boards fully right, points gained from the combined data (95% CI, cluster bootstrap)")
ax.legend(loc="lower right", fontsize=11)
ax.set_title("02 Fenit: the gain holds for all three on all 299 photos (S only just);\nthe 45-60 deg robot band is wider and includes 0 for L", fontsize=15)
save(f, "02_paired_fenit", "Paired difference combined minus old data on Fenit, bootstrap over 133 clusters of near-identical photos. S +5.7 (0.4 to 11.1), B +15.7 (11.5 to 22.3), L +12.4 (6.7 to 17.2). At 45-60 deg (the robot camera band, 83 photos) the intervals are wider: L +9.6 (0 to 22). DINOv2-L combined is +5.4 points over DINOv2-B combined (0.4 to 10.0).")

# worst boards
NM = {0: ".", 1: "P", 2: "N", 3: "B", 4: "R", 5: "Q", 6: "K", 7: "p", 8: "n", 9: "b", 10: "r", 11: "q", 12: "k"}
R = json.load(open(f"{FD}/fenit_all_dinov2_l_comb.json"))
man = {json.loads(l)["group"]: json.loads(l) for l in open("dataset/manifests/fenit.jsonl")}
worst = sorted(R, key=lambda x: -sum(a != b for a, b in zip(x["y"], x["pred"])))[:4]
for k, x in enumerate(worst):
    img = subprocess.run(["git", "show", f"origin/main:dataset/images/fenit/{x['id']}.jpg"], capture_output=True).stdout
    im = cv2.imdecode(np.frombuffer(img, np.uint8), 1)
    c = np.array(man[x["id"]]["corners"], np.float32)
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [8, 0], [8, 8], [0, 8]]), c)
    sc = 1280 / im.shape[1]
    vis = cv2.resize(im, None, fx=sc, fy=sc)
    nsw = nother = 0
    for s in range(64):
        y, p = x["y"][s], x["pred"][s]
        if y == p:
            continue
        r_, f_ = divmod(s, 8)
        pt = cv2.perspectiveTransform(np.float32([[[f_ + 0.5, r_ + 0.5]]]), H)[0, 0] * sc
        swap = y and p and ((y <= 6) != (p <= 6)) and ((y - 1) % 6 == (p - 1) % 6)
        col = (0, 0, 255) if swap else (0, 140, 255)
        nsw += bool(swap)
        nother += not swap
        cv2.circle(vis, (int(pt[0]), int(pt[1])), 22, col, 3)
        cv2.putText(vis, f"{NM[y]}>{NM[p]}", (int(pt[0]) - 25, int(pt[1]) - 28), 0, 0.8, col, 2)
    nw = sum(a != b for a, b in zip(x["y"], x["pred"]))
    cv2.putText(vis, f"{nw} wrong squares: {nsw} colour swaps (red), {nother} other (orange)  elev {x['elev']:.0f} deg", (10, 30), 0, 0.9, (255, 255, 0), 2)
    cv2.imwrite(f"{O}/{3 + k:02d}_worst{k + 1}.jpg", vis)
    open(f"{O}/captions/{3 + k:02d}_worst{k + 1}.jpg.txt", "w").write(f"Worst Fenit board {k + 1} for DINOv2-L combined: {nw} wrong squares. Label true>predicted (capital = white, small = black). Red circles ({nsw}): same piece type, wrong colour (the brown pieces are the white side). Orange ({nother}): other errors; the '.>X' ones are GHOST pieces on empty squares that a tall piece covers from a low angle. Over all 299 photos colour swaps are 60% of wrong squares (slide 07).")
# error kinds
def kinds(m):
    c = {"colour swap": 0, "type": 0, "colour + type": 0, "ghost (empty read as piece)": 0, "missed piece": 0}
    for x in json.load(open(f"{FD}/fenit_all_{m}.json")):
        for y, p in zip(x["y"], x["pred"]):
            if y == p:
                continue
            if y == 0:
                c["ghost (empty read as piece)"] += 1
            elif p == 0:
                c["missed piece"] += 1
            elif (y <= 6) != (p <= 6):
                c["colour swap" if (y - 1) % 6 == (p - 1) % 6 else "colour + type"] += 1
            else:
                c["type"] += 1
    return c


a, b = kinds("dinov2_l"), kinds("dinov2_l_comb")
f, ax = plt.subplots(figsize=(11, 5))
x = np.arange(len(a))
ax.bar(x - 0.2, list(a.values()), 0.4, color=OLD, label="DINOv2-L old data")
ax.bar(x + 0.2, list(b.values()), 0.4, color=NEW, label="DINOv2-L combined data")
for i, k in enumerate(a):
    ax.text(i - 0.2, a[k] + 5, str(a[k]), ha="center")
    ax.text(i + 0.2, b[k] + 5, str(b[k]), ha="center")
ax.set_xticks(x, [k.replace(" (", "\n(") for k in a], fontsize=11)
ax.set_ylabel("wrong squares on Fenit (299 photos)")
ax.legend()
ax.set_title("07 What is left: piece colour (white vs black), not piece type", fontsize=15)
save(f, "07_error_kinds", f"Wrong squares of DINOv2-L on Fenit by kind. More data cut type errors ({a['type']} to {b['type']}) but not colour swaps ({a['colour swap']} to {b['colour swap']}): colour is {100 * b['colour swap'] // sum(b.values())}% of what is left. Only 20 boards are wrong purely through colour swaps, but 67 boards contain at least one. Ghosts: tall pieces read onto the empty square they cover.")
print("deck ok")
