#!/usr/bin/env python3
"""Figures for the long-arm verification: all-green frontier vs board border, border limits, layout diagram, spring torque (see spring_validate.py).
  python src/robot/analysis/plots_long.py --res results/arm_long"""
import argparse
import json
import sys
import textwrap
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "arms"))
import layout  # noqa: E402


def load(p):
    return json.load(open(p))


def fig_frontier(res, out):
    sets = {10: load(res.parent / "arm_57mm/frontier.json")}
    for w in (25, 40, 50):
        sets[w] = load(res / f"frontier_border{w}.json")
    fig, axs = plt.subplots(1, 4, figsize=(20, 5.6))
    for ax, (w, R) in zip(axs, sets.items()):
        for r in R:
            col = "#2ca02c" if r["W15_57"] else ("#ffdd57" if r["W30_57"] else "#d9d9d9")
            ax.add_patch(Rectangle((r["dF"] - 12.5, r["dU"] - 12.5), 25, 25, color=col, ec="w"))
            ax.text(r["dF"], r["dU"], f"{r['smax15']:.0f}", ha="center", va="center", fontsize=6)
        ax.plot(125, 125, "r*", ms=13); ax.annotate("+125/+125", (125, 125), (20, 215), arrowprops=dict(arrowstyle="->"), fontsize=8)
        ax.plot(150, 150, "b*", ms=13); ax.annotate("+150/+150 (chosen)", (150, 150), (140, 255), arrowprops=dict(arrowstyle="->"), fontsize=8)
        ax.plot(0, 0, "ks"); ax.set_xlim(-15, 315); ax.set_ylim(-15, 315); ax.set_aspect("equal"); ax.set_xlabel("forearm extension dF, mm"); ax.set_ylabel("upper-arm extension dU, mm")
        mt = min((r["dU"] + r["dF"] for r in R if r["W15_57"]), default=None)
        ax.set_title(f"border {w} mm: pan axis >= {w + 50} mm away\nall-green needs dU + dF >= {mt} mm", fontsize=9)
    fig.suptitle("57 mm squares: all-green (green, <= 15 deg), <= 30 deg only (yellow), not reachable (grey) vs link extensions beyond stock, by board border; numbers = largest all-green board, mm", fontsize=10)
    fig.savefig(out, dpi=95, bbox_inches="tight"); plt.close(fig)


def fig_margin(res, out):
    R = load(res / "robust_border51.json"); g = sorted({r["dU"] for r in R})
    fig, ax = plt.subplots(figsize=(8.5, 7))
    for r in R:
        col = "#2ca02c" if r["ok"] else "#d9d9d9"
        ax.add_patch(Rectangle((r["dF"] - 2.5, r["dU"] - 2.5), 5, 5, color=col, ec="w"))
        ax.text(r["dF"], r["dU"], str(r["n_d0"]) if r["ok"] else "", ha="center", va="center", fontsize=7)
    mt = min(r["dU"] + r["dF"] for r in R if r["ok"])
    ax.plot([mt - 160, mt - 110], [160, 110], "k--", lw=1)
    ax.plot(150, 140, "r*", ms=15); ax.annotate("long = +140 / +150", (150, 140), (112, 156), arrowprops=dict(arrowstyle="->"), fontsize=9)
    ax.plot(150, 150, "b*", ms=12); ax.annotate("long150", (150, 150), (152, 158), fontsize=8)
    ax.set_xlim(107, 163); ax.set_ylim(107, 163); ax.set_aspect("equal"); ax.set_xlabel("forearm extension dF, mm"); ax.set_ylabel("upper-arm extension dU, mm")
    ax.set_title("57 mm all-green under a 51 mm design border, base distance +-10 mm and board yaw +-1 deg\ngreen = robust; number = nominal base distances (1 mm steps) that work; minimum total %d mm" % mt, fontsize=9)
    fig.savefig(out, dpi=100, bbox_inches="tight"); plt.close(fig)


def fig_layout(out):
    s, b = 57.0, 25.0
    fig, ax = plt.subplots(figsize=(11, 8))
    half = 4 * s
    ax.add_patch(Rectangle((-half - b, -half - b), 2 * (half + b), 2 * (half + b), color="#c9a46a", ec="k"))
    for i in range(8):
        for j in range(8):
            ax.add_patch(Rectangle((-half + i * s, -half + j * s), s, s, color="#f0e6d0" if (i + j) % 2 == 0 else "#7a8b5a", ec="none"))
    gap = layout.near_gap(b); pan_y = -half - gap
    ax.add_patch(Circle((0, pan_y), layout.HOUSING_R, color="#ffd11f", ec="k", alpha=0.9)); ax.plot(0, pan_y, "k+", ms=12)
    ax.annotate("", xy=(0, -half), xytext=(0, pan_y), arrowprops=dict(arrowstyle="<->")); ax.text(8, (pan_y - half) / 2, f"pan axis to playing area\n= border {b:g} + housing {layout.HOUSING_R:g} + margin {layout.MARGIN:g} = {gap:g} mm", fontsize=9)
    ax.annotate("", xy=(half + b, 0), xytext=(half, 0), arrowprops=dict(arrowstyle="<->")); ax.text(half + 2, 12, "border\n25 mm", fontsize=8)
    ax.add_patch(Rectangle((half + b + layout.TRAY_GAP - 30, -45), 60, 90, color="#9ecae1", ec="k")); ax.text(half + b + layout.TRAY_GAP - 28, -8, "tray /\nclock", fontsize=8)
    ax.add_patch(Rectangle((-half - b - layout.TRAY_GAP - 30, -45), 60, 90, color="#9ecae1", ec="k")); ax.text(-half - b - layout.TRAY_GAP - 28, -8, "tray /\nclock", fontsize=8)
    ax.text(0, half + b + 18, "far side (border, then the arm reaches the far rank)", ha="center", fontsize=8)
    ax.set_xlim(-330, 330); ax.set_ylim(-half - gap - 60, half + b + 50); ax.set_aspect("equal")
    ax.set_title("Layout with a 25 mm border: the base cannot stand on the border (and a 50 mm border moves it to 100 mm)\nTray and clock centres are border + 35 mm beyond the playing area", fontsize=10)
    fig.savefig(out, dpi=100, bbox_inches="tight"); plt.close(fig)


def fig_border_table(res, out):
    L = load(res / "border_limit.json")
    rows = [["extension (dU / dF), mm", "total", "largest board border that stays all-green at 57 mm", "pan-axis window at a 25 mm border", "at a 50 mm border"]]
    for k, v in L.items():
        du, df = (float(x) for x in k.split("/"))
        w25 = v["windows"].get("24.0") or v["windows"].get("26.0"); w50 = v["windows"].get("50.0")
        rows.append([k, f"{du + df:g}", f"{v['max_border_mm']:g} mm" if v["max_border_mm"] is not None else "none", f"{w25[0]:g}-{w25[1]:g} mm" if w25 else "-", f"{w50[0]:g}-{w50[1]:g} mm" if w50 else "NOT all-green"])
    fig, ax = plt.subplots(figsize=(13, 3.6)); ax.axis("off")
    t = ax.table(cellText=rows[1:], colLabels=rows[0], loc="center", cellLoc="left"); t.auto_set_font_size(False); t.set_fontsize(9); t.scale(1, 1.8)
    ax.set_title("How big a board border each arm tolerates (57 mm squares, all squares <= 15 deg, carry, tray and clock)", fontsize=10)
    fig.savefig(out, dpi=100, bbox_inches="tight"); plt.close(fig)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--res", default="results/arm_long"); a = ap.parse_args()
    res = Path(a.res)
    fig_frontier(res, res / "fig_border_frontier.png"); fig_margin(res, res / "fig_margin_frontier.png"); fig_layout(res / "fig_layout_border.png"); fig_border_table(res, res / "fig_border_limits.png")


if __name__ == "__main__":
    main()
