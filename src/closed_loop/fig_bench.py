"""Benchmark figure for the slides: per-episode grasp and place errors, open loop vs one hover look vs the closed loop.

  python fig_bench.py NOMINAL_RUN STRESS_RUN OUT.png [--title "..."]

Rows: true grasp error at closing (|xy|, mm) and the place error (mm); columns: the two tiers. One dot per episode, a bar at the
median; the dashed line (grasp row) is the board grasp tolerance on the long rig (~2 mm). Missing places (grasp failed) are left out and
counted under the panel.
"""
import argparse
import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

CONDS = [("open", "open loop", "#257de0"), ("hover", "one hover look", "#f47230"), ("loop", "closed loop", "#00b894")]
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"


def rows(run):
    return [json.loads(l) for l in open(os.path.join(run, "episodes.jsonl")) if l.strip()]


def panel(ax, R, key, title, show_ylabel):
    rng = np.random.default_rng(0)
    top = 0.0
    missing = []
    for i, (c, name, col) in enumerate(CONDS):
        if key == "grasp":
            v = np.array([r["grasp"]["xy_mm"] for r in R if r["cond"] == c], float)
            miss = sum(1 for r in R if r["cond"] == c and not r["grasp"]["ok"])
        else:
            v = np.array([r["place"]["dist_mm"] for r in R if r["cond"] == c and r["place"]], float)
            miss = sum(1 for r in R if r["cond"] == c and not r["place"])
        if miss:
            missing.append(f"{name}: {miss} {'grasp failed' if key == 'grasp' else 'not placed'}")
        x = i + rng.uniform(-0.18, 0.18, len(v))
        ax.scatter(x, v, s=34, color=col, edgecolor="white", linewidth=1.0, zorder=3)
        if len(v):
            m = float(np.median(v))
            ax.plot([i - 0.3, i + 0.3], [m, m], color=INK, lw=2, solid_capstyle="round", zorder=4)
            ax.text(i + 0.33, m, f"{m:.1f}", va="center", ha="left", fontsize=10, color=INK)
            top = max(top, float(v.max()))
    if key == "grasp":
        ax.axhline(2.0, color=INK2, lw=1, ls=(0, (4, 3)), zorder=1)
        ax.text(-0.55, 2.0, "board grasp tolerance", va="bottom", ha="left", fontsize=8.5, color=INK2)
    ax.set_xticks(range(3), [n for _, n, _ in CONDS], fontsize=10, color=INK)
    ax.set_xlim(-0.6, 2.6)
    ax.set_ylim(0, max(4.0, top * 1.08))
    ax.set_title(title, fontsize=12, color=INK, loc="left")
    if show_ylabel:
        ax.set_ylabel(("grasp error at closing" if key == "grasp" else "place error") + " (mm)", fontsize=10, color=INK)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, length=0)
    if missing:
        ax.text(0.0, -0.16, "; ".join(missing), transform=ax.transAxes, fontsize=8.5, color=INK2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("nominal")
    ap.add_argument("stress")
    ap.add_argument("out")
    ap.add_argument("--title", default="")
    a = ap.parse_args()
    Rn, Rs = rows(a.nominal), rows(a.stress)
    fig, axs = plt.subplots(2, 2, figsize=(11, 7.5), dpi=160)
    n_n, n_s = len({r["episode"] for r in Rn}), len({r["episode"] for r in Rs})
    panel(axs[0, 0], Rn, "grasp", f"Nominal arm errors, {n_n} picks", True)
    panel(axs[0, 1], Rs, "grasp", f"Stress: 2x joint error, 3x hand-eye error, {n_s} picks", False)
    panel(axs[1, 0], Rn, "place", "Nominal, place", True)
    panel(axs[1, 1], Rs, "place", "Stress, place", False)
    if a.title:
        fig.suptitle(a.title, x=0.06, ha="left", fontsize=14, color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.96 if a.title else 1))
    fig.savefig(a.out, facecolor="white")
    print(a.out)


if __name__ == "__main__":
    main()
