"""What really happened at the grasp and the place, per way of controlling the arm (open loop, one hover look, closed loop), for the
nominal and the stress tier of physics runs (sim_pick.py --physics 1).

  python fig_grasp.py NOMINAL_RUN STRESS_RUN OUT.png [--title "..."]

Top: each pick's outcome in the contact world: held at the first close, held after a retry (closed loop only: the grip check found
the jaw empty or the piece still on the board), or not held. Beside each bar: picks the controller wrongly believed held (it would
carry nothing) and picks that pushed a neighbour more than 2 mm. Bottom: where the held pieces ended up: distance from the target
square's centre, one dot per pick, the median as a bar.
"""
import argparse
import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
HELD, RETRY, FAIL = "#00b894", "#e8a33d", "#ec4647"
CONDS = [("open", "open loop"), ("hover", "one hover look"), ("loop", "closed loop")]


def rows(run):
    return [json.loads(l) for l in open(os.path.join(run, "episodes.jsonl")) if l.strip()]


def outcome_panel(ax, R, title):
    conds = [(c, n) for c, n in CONDS if any(r["cond"] == c for r in R)]
    for k, (c, name) in enumerate(conds):
        y = len(conds) - 1 - k
        X = [r for r in R if r["cond"] == c]
        held = np.array([r["grasp"]["ok"] for r in X])
        tries = np.array([r["grasp"].get("tries", 1) for r in X])
        seg = [(int((held & (tries == 1)).sum()), HELD), (int((held & (tries > 1)).sum()), RETRY), (int((~held).sum()), FAIL)]
        x0 = 0
        for n, col in seg:
            if n:
                ax.barh(y, n, left=x0, height=0.56, color=col, edgecolor="white", linewidth=2)
                ax.text(x0 + n / 2, y, str(n), ha="center", va="center", fontsize=10, color="white", fontweight="bold")
            x0 += n
        wrong = sum(1 for r in X if r["grasp"].get("believed", True) and not r["grasp"]["ok"])
        stopped = sum(1 for r in X if r["grasp"].get("stopped") or (r.get("place") or {}).get("stopped"))
        nb = sum(1 for r in X if (r.get("neighbours") or {}).get("n_moved", 0) > 0)
        note = []
        if wrong:
            note.append(f"{wrong} wrongly believed held")
        if nb:
            note.append(f"{nb} pushed a neighbour")
        if stopped:
            note.append(f"{stopped} stopped: no board in view")
        if note:
            ax.text(x0 + 0.3, y, "\n".join(note), ha="left", va="center", fontsize=9, color=INK2, linespacing=1.35)
        ax.text(-0.3, y, name, ha="right", va="center", fontsize=10, color=INK)
    n = max(len([r for r in R if r["cond"] == c]) for c, _ in conds)
    ax.set_xlim(-0.2, n * 1.55)
    ax.set_ylim(-0.6, len(conds) - 0.4)
    ax.set_title(title, fontsize=12, color=INK, loc="left")
    ax.axis("off")


def place_panel(ax, R):
    conds = [(c, n) for c, n in CONDS if any(r["cond"] == c for r in R)]
    rng = np.random.default_rng(0)
    top, fell = 0.0, []
    for k, (c, name) in enumerate(conds):
        y = len(conds) - 1 - k
        P = [r["place"] for r in R if r["cond"] == c and r["place"] and r["grasp"]["ok"] and np.isfinite(r["place"]["dist_mm"])]
        d = np.array([p["dist_mm"] for p in P], float)
        up = np.array([bool(p.get("standing", True)) for p in P])
        if not len(d):
            continue
        top = max(top, d[up].max() if up.any() else 0.0)
        jit = y + rng.uniform(-0.12, 0.12, len(d))
        ax.scatter(d[up], jit[up], s=22, color=INK2, alpha=0.55, edgecolor="none", zorder=2)
        fell.append((d[~up], jit[~up]))                                                           # placed, but it fell over
        m = float(np.median(d))
        ax.plot([m, m], [y - 0.25, y + 0.25], color=INK, lw=2.5, zorder=3)
        ax.text(m, y + 0.3, f"{m:.1f}", ha="center", va="bottom", fontsize=9.5, color=INK)
    ax.set_yticks(range(len(conds)), [n for _, n in conds][::-1], fontsize=10, color=INK)
    ax.set_ylim(-0.6, len(conds) - 0.2)
    xmax = max(6.0, top * 1.08)
    for d, jit in fell:              # a fallen piece lies where it rolled to: off the axis it is drawn at the axis' end
        ax.scatter(np.minimum(d, xmax), jit, s=34, color=FAIL, marker="x", linewidths=1.6, zorder=3, clip_on=False)
    ax.set_xlim(0, xmax)
    ax.set_xlabel("placed piece to square centre (mm)", fontsize=10, color=INK)
    ax.grid(axis="x", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.tick_params(colors=INK2, length=0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("nominal")
    ap.add_argument("stress")
    ap.add_argument("out")
    ap.add_argument("--title", default="")
    a = ap.parse_args()
    fig, axs = plt.subplots(2, 2, figsize=(14, 6.4), dpi=160, gridspec_kw={"height_ratios": [1, 1.15]})
    for j, (run, t) in enumerate(((a.nominal, "Nominal arm errors"), (a.stress, "Stress: 2x joint, 3x hand-eye error"))):
        R = rows(run)
        n = len({r["episode"] for r in R})
        outcome_panel(axs[0, j], R, f"{t}: {n} picks")
        place_panel(axs[1, j], R)
    h = [plt.Rectangle((0, 0), 1, 1, color=c) for c in (HELD, RETRY, FAIL)]
    fig.legend(h, ["held at the first close", "held after a retry", "not held"], loc="upper right", ncol=3, frameon=False, fontsize=9.5)
    if a.title:
        fig.suptitle(a.title, x=0.03, ha="left", fontsize=14, color=INK)
    fig.text(0.03, 0.005, "MuJoCo contact world: jaw, target and neighbours. Held = lifted more than 20 mm and tilted less than 25 deg.",
             fontsize=8.5, color=INK2)
    fig.tight_layout(rect=(0, 0.03, 1, 0.94))
    fig.savefig(a.out, facecolor="white")
    print(a.out)


if __name__ == "__main__":
    main()
