"""The closed loop on every held-out test (each a fresh seed, run once with the code frozen), nominal and stress tier side by side.

  python fig_tests.py OUT.png "LABEL=NOMINAL_RUN,STRESS_RUN" ["LABEL=..." ...] [--title "..."]

One row per test: where the placed pieces ended up (distance from the target square's centre, one dot per pick, the median as a
bar), and at the right how many picks were held at the first close of the jaw, with what else happened (a retry, a pick the
controller stopped, a neighbour pushed more than 2 mm, a second pick-and-place after the look at the put-down piece).
"""
import argparse
import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
FAIL = "#ec4647"


def rows(run):
    return [r for r in (json.loads(l) for l in open(os.path.join(run, "episodes.jsonl")) if l.strip()) if r["cond"] == "loop"]


def panel(ax, tests, k, title, xmax):
    rng = np.random.default_rng(0)
    for i, (label, runs) in enumerate(tests):
        y = len(tests) - 1 - i
        R = rows(runs[k])
        P = [r["place"] for r in R if r["place"] and r["grasp"]["ok"] and np.isfinite(r["place"]["dist_mm"])]
        d = np.array([p["dist_mm"] for p in P], float)
        up = np.array([bool(p.get("standing", True)) for p in P])
        jit = y + rng.uniform(-0.13, 0.13, len(d))
        ax.scatter(d[up], jit[up], s=24, color=INK2, alpha=0.55, edgecolor="none", zorder=2)
        ax.scatter(d[~up], jit[~up], s=34, color=FAIL, marker="x", linewidths=1.6, zorder=3)
        m = float(np.median(d))
        ax.plot([m, m], [y - 0.27, y + 0.27], color=INK, lw=2.5, zorder=3)
        ax.text(m, y + 0.31, f"{m:.1f}", ha="center", va="bottom", fontsize=9.5, color=INK)
        held = np.array([r["grasp"]["ok"] for r in R])
        tries = np.array([r["grasp"].get("tries", 1) for r in R])
        first = int((held & (tries == 1)).sum())
        note = []
        if int((held & (tries > 1)).sum()):
            note.append(f"{int((held & (tries > 1)).sum())} after a retry")
        stopped = sum(1 for r in R if r["grasp"].get("stopped") or any("stopped" in str(w) for w in (r["grasp"].get("why") or [])))
        if stopped:
            note.append(f"{stopped} stopped")
        lost = int((~held).sum()) - stopped
        if lost > 0:
            note.append(f"{lost} not held")
        nb = sum(1 for r in R if (r.get("neighbours") or {}).get("n_moved", 0) > 0)
        if nb:
            note.append(f"{nb} pushed a neighbour")
        redo = sum(1 for r in R if (r.get("place") or {}).get("redo"))
        if redo:
            note.append(f"{redo} put down twice")
        ax.text(xmax * 1.02, y + 0.08, f"{first}/{len(R)}", ha="left", va="bottom", fontsize=11, color=INK, fontweight="bold")
        ax.text(xmax * 1.02, y - 0.02, ", ".join(note), ha="left", va="top", fontsize=8.5, color=INK2)
    ax.set_yticks(range(len(tests)), [t[0] for t in tests][::-1], fontsize=10, color=INK)
    ax.set_ylim(-0.6, len(tests) - 0.25)
    ax.set_xlim(0, xmax)
    ax.set_xlabel("placed piece to square centre (mm)", fontsize=10, color=INK)
    ax.set_title(title, fontsize=12, color=INK, loc="left")
    ax.text(xmax * 1.02, len(tests) - 0.56, "held at the first close", ha="left", va="bottom", fontsize=8.5, color=INK2)
    ax.grid(axis="x", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.tick_params(colors=INK2, length=0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("tests", nargs="+")
    ap.add_argument("--title", default="")
    a = ap.parse_args()
    tests = []
    for t in a.tests:
        label, runs = t.split("=", 1)
        tests.append((label, runs.split(",")))
    top = max(r["place"]["dist_mm"] for _, runs in tests for run in runs for r in rows(run) if r["place"] and r["grasp"]["ok"])
    xmax = max(6.0, top * 1.06)
    fig, axs = plt.subplots(1, 2, figsize=(14, 1.3 + 0.95 * len(tests)), dpi=160)
    for k, t in enumerate(("Nominal arm errors", "Stress: 2x joint, 3x hand-eye error")):
        panel(axs[k], tests, k, t, xmax)
    if a.title:
        fig.suptitle(a.title, x=0.03, ha="left", fontsize=14, color=INK)
    fig.tight_layout(rect=(0, 0, 0.94, 0.93 if a.title else 1), w_pad=9)
    fig.savefig(a.out, facecolor="white")
    print(a.out)


if __name__ == "__main__":
    main()
