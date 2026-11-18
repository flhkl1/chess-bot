# ruff: noqa: SIM115
"""Phase E deck: results/pieces/real/multiset/feh/<n>-<nn>_<what>.png + captions/<same>.txt (gitignored: contains video frames and test photos)."""
import glob
import json
import os
import random
import sys

import cv2
import numpy as np

sys.path[:0] = ["src/pieces/real/stress", "src/pieces/multiset", "src/pieces", "src/board"]
import deck_lib as L

L.OUT = "results/pieces/real/multiset/feh"
M = "data/pieces/multiset"
RM = "results/pieces/multiset"
RS = "results/pieces/real/stress"
NEW = "multiset_vits_upright"
MODELS = [("base", "BASE (ChessReD, ResNet-18)", L.GREY), ("vitft_headroom", "ChessReD-only ViT-S (T2)", L.BLUE), ("r18_upright", "ChessReD-only R18 upright (T3)", L.ORANGE), (NEW, "NEW multiset ViT-S upright", L.GOOD)]
HAVE = [m for m in MODELS if m[0] != NEW or os.path.exists(f"{RM}/eval/{NEW}/video_test.stats.json")]


def js(p):
    return json.load(open(p))


def vt(m):
    return js(f"{RM}/eval/{m}/video_test.stats.json")


def fenit(m):
    return js(f"{RS}/fenit/fenit_all_{m}_stats.json")["all"]


def chessq(m, which):
    """squares %, exact count, n for ChessQ: which in auto_after (r2 board), auto_before (base board), verified"""
    tag = {"auto_after": f"{m}_v2r2", "auto_before": f"{m}_v2b", "verified": f"{m}_v2r2"}[which]
    rows = [r for r in js(f"{RS}/chessq_{tag}.json") if r["scenario"] == ("verified" if which == "verified" else "auto")]
    if which == "verified":
        rows = [r for r in rows if r["detected"]]
    acc = [(np.array(r["pred_auto"]) == np.array(r["y"])).sum() if r["detected"] else 0 for r in rows]
    return 100 * float(np.mean(acc)) / 64, int(sum(a == 64 for a in acc)), len(rows)


def chessred(m):
    p = {"base": "results/pieces/real/report_base.json", "vitft_headroom": f"{RS}/t2/vitft_full/report.json", "r18_upright": f"{RS}/t2/r18upright_full/report.json", NEW: f"{RM}/eval/{NEW}/chessred_report.json"}[m]
    d = js(p)
    d = d.get("base") if m == "base" else d[next(iter(d))]
    return d["all test"]


# ---------------- 01 overview table
import matplotlib.pyplot as plt

cols = ["test set", "metric"] + [m[1] for m in HAVE]
rows = []
for label, fn in (
    ("ChessReD test (306 photos, GT corners)", lambda m: (f"{100 * chessred(m)['acc_gt']:.1f}%", f"{100 * chessred(m)['all64_gt']:.1f}%")),
    ("held-out YunkerChess videos (accepted frames)", lambda m: (f"{vt(m).get('src=yunker', vt(m)['all'])['squares']:.1f}%", f"{vt(m).get('src=yunker', vt(m)['all'])['exact']:.1f}%")),
    ("held-out ChessFlow videos (accepted frames)", lambda m: (f"{vt(m)['src=chessflow']['squares']:.1f}%", f"{vt(m)['src=chessflow']['exact']:.1f}%")),
    ("ChessQ fully automatic (50 photos)", lambda m: (f"{chessq(m, 'auto_after')[0]:.1f}%", f"{chessq(m, 'auto_after')[1]}/50")),
    ("ChessQ verified corners (30 photos)", lambda m: (f"{chessq(m, 'verified')[0]:.1f}%", f"{chessq(m, 'verified')[1]}/30")),
    ("Fenit (299 photos, GT corners)", lambda m: (f"{fenit(m)['squares']:.1f}%", f"{fenit(m)['exact_pct']:.1f}%")),
):
    try:
        v = [fn(m[0]) for m in HAVE]
    except Exception as e:  # noqa: BLE001
        print("missing", label, repr(e)[:80])
        continue
    rows.append([label, "squares right"] + [x[0] for x in v])
    rows.append(["", "exact boards"] + [x[1] for x in v])
fig = L.new("Multi-set dataset + ViT: new vs old on every test set")
ax = fig.add_axes([0.01, 0.02, 0.98, 0.86])
ax.axis("off")
t = ax.table(cellText=rows, colLabels=cols, cellLoc="center", colLoc="center", loc="upper center", colWidths=[0.27, 0.11] + [0.62 / len(HAVE)] * len(HAVE))
t.auto_set_font_size(False)
t.set_fontsize(12)
t.scale(1, 2.1)
for (r, c), cell in t.get_celld().items():
    cell.set_edgecolor("#ccc")
    if r == 0:
        cell.set_facecolor("#e9eef5")
        cell.set_text_props(weight="bold")
    elif c == len(cols) - 1 and HAVE[-1][0] == NEW:
        cell.set_facecolor("#e3f3ef")
L.slide("01-01_overview", fig, "Overview: per-square accuracy and exact-board rate of the BASE model, the two ChessReD-only ViT/R18 variants from the stress tests and the new multi-set ViT-S (upright crops) on every test set. Video test sets are the accepted frames of the held-out YunkerChess/ChessFlow videos (labels validated by the occupancy check, so an easier subset than all frames). ChessQ automatic = round-2 BoardNet + refinement + automatic orientation rule; ChessQ verified = 30 photos whose corners were checked by eye. Fenit = 299 photos with GT corners.")
print("overview done; further slides are built by deck_multiset2.py")
