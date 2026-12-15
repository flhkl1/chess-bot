"""Training curves of a PiecePose run from Ultralytics' results.csv (the run is trained with plots=False, so there is no results.png).

  python plot_curves.py RUN/results.csv OUT.png [TOTAL_EPOCHS]

Six small panels, one measure each (no shared or double axes): box, keypoint and class loss (train and val), box and keypoint mAP50-95 on val,
learning rate. The x axis runs to TOTAL_EPOCHS so an unfinished run shows how far it is. Colours: blue = train, orange = val everywhere.
"""
import csv
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.ticker import MaxNLocator  # noqa: E402

BLUE, ORANGE, INK, INK2, GRID, SURF = "#257de0", "#f47230", "#191919", "#666666", "#e8e8e8", "#ffffff"
TRAIN, VAL = ("train", BLUE), ("val", ORANGE)
PANELS = [
    ("Box loss", [(*TRAIN, "train/box_loss"), (*VAL, "val/box_loss")], "{:.2f}"),
    ("Keypoint loss", [(*TRAIN, "train/pose_loss"), (*VAL, "val/pose_loss")], "{:.2f}"),
    ("Class loss", [(*TRAIN, "train/cls_loss"), (*VAL, "val/cls_loss")], "{:.2f}"),
    ("Box mAP50-95, val", [(*VAL, "metrics/mAP50-95(B)")], "{:.3f}"),
    ("Keypoint mAP50-95, val", [(*VAL, "metrics/mAP50-95(P)")], "{:.3f}"),
    ("Learning rate", [("lr", INK2, "lr/pg0")], "{:.5f}"),
]

if __name__ == "__main__":
    src, out = sys.argv[1], sys.argv[2]
    rows = list(csv.DictReader(open(src)))
    R = {k.strip(): np.array([float(r[k]) for r in rows]) for k in rows[0]}
    ep = R["epoch"]
    total = int(sys.argv[3]) if len(sys.argv) > 3 else int(ep[-1])
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "text.color": INK, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2})
    fig, axes = plt.subplots(2, 3, figsize=(13, 7.2), dpi=150, facecolor=SURF)
    for ax, (title, series, fmt) in zip(axes.ravel(), PANELS):
        ax.set_facecolor(SURF)
        ends = []
        for name, color, col in series:
            y = R[col]
            ax.plot(ep, y, color=color, lw=2, solid_capstyle="round", solid_joinstyle="round", zorder=3)
            ax.plot(ep[-1], y[-1], "o", ms=8, color=color, mec=SURF, mew=2, zorder=4)
            ends.append((float(y[-1]), name))
        ax.set_xlim(0.5, total + 0.5)
        ax.set_xticks(sorted({1, *range(10, total + 1, 10)}))
        ax.yaxis.set_major_locator(MaxNLocator(nbins=5))
        ax.grid(axis="y", color=GRID, lw=1)
        ax.set_axisbelow(True)
        for s in ("top", "right", "left"):
            ax.spines[s].set_visible(False)
        ax.spines["bottom"].set_color(GRID)
        ax.tick_params(length=0)
        ax.set_title(title, loc="left", fontsize=11, color=INK, fontweight="semibold", pad=8)
        # value at the end of each line, in text ink; two labels that would touch are moved apart and tied to their line-ends by a leader
        lo, hi = ax.get_ylim()
        gap = 0.08 * (hi - lo)
        ends.sort()
        ypos = [e[0] for e in ends]
        if len(ypos) == 2 and ypos[1] - ypos[0] < gap:
            mid = 0.5 * (ypos[0] + ypos[1])
            ypos = [mid - 0.5 * gap, mid + 0.5 * gap]
        room = total - ep[-1] >= 0.2 * total  # is there space to the right of the last point?
        xl = ep[-1] + 0.03 * total if room else ep[-1] - 0.03 * total
        for (yv, name), yl in zip(ends, ypos):
            if abs(yl - yv) > 1e-12:
                ax.plot([ep[-1], xl], [yv, yl], color=INK2, lw=0.6, zorder=2)
            ax.text(xl + (0.01 if room else -0.01) * total, yl, (name + "  " if len(series) > 1 else "") + fmt.format(yv), va="center", ha="left" if room else "right",
                    fontsize=9, color=INK, bbox=None if room else {"fc": SURF, "ec": "none", "pad": 1.5})
    for ax in axes[1]:
        ax.set_xlabel("epoch")
    fig.legend(handles=[Line2D([], [], color=BLUE, lw=2, label="train"), Line2D([], [], color=ORANGE, lw=2, label="val")], loc="upper right",
               bbox_to_anchor=(0.98, 0.985), ncol=2, frameon=False, fontsize=10, handlelength=1.6)
    fig.text(0.05, 0.955, "PiecePose training curves", fontsize=14, fontweight="semibold", color=INK)
    fig.text(0.05, 0.918, f"Epoch {int(ep[-1])} of {total}. Train losses are measured on augmented images, val on plain validation images, so their levels are not comparable.",
             fontsize=9, color=INK2)
    fig.subplots_adjust(left=0.05, right=0.98, top=0.85, bottom=0.08, hspace=0.42, wspace=0.2)
    fig.savefig(out, facecolor=SURF)
    print("wrote", out, "epochs", int(ep[-1]), "of", total)
