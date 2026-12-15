"""Several runs side by side (e.g. the loop before and after a change), nominal and stress tier: the grasp outcome in the contact world
and where the placed pieces ended up. Same panels as fig_grasp.py, one row per run instead of one per way of controlling the arm.

  python fig_steps.py OUT.png --row "label=NOMINAL_RUN,STRESS_RUN[,cond]" [--row ...] [--title "..."]

cond: which condition of the runs to show (default loop).
"""
import argparse

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import fig_grasp as G  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--row", action="append", required=True)
    ap.add_argument("--title", default="")
    a = ap.parse_args()
    rows = []
    for spec in a.row:
        label, rest = spec.split("=", 1)
        parts = rest.split(",")
        rows.append((label, parts[0], parts[1], parts[2] if len(parts) > 2 else "loop"))
    G.CONDS = [(f"row{k}", r[0]) for k, r in enumerate(rows)]
    fig, axs = plt.subplots(2, 2, figsize=(14, 2.6 + 1.25 * len(rows)), dpi=160, gridspec_kw={"height_ratios": [1, 1.15]})
    for j, t in enumerate(("Nominal arm errors", "Stress: 2x joint, 3x hand-eye error")):
        R = []
        for k, (label, nom, stress, cond) in enumerate(rows):
            for r in G.rows(nom if j == 0 else stress):
                if r["cond"] == cond:
                    R.append(dict(r, cond=f"row{k}"))
        n = max(len([r for r in R if r["cond"] == f"row{k}"]) for k in range(len(rows)))
        G.outcome_panel(axs[0, j], R, f"{t}: {n} picks")
        G.place_panel(axs[1, j], R)
    h = [plt.Rectangle((0, 0), 1, 1, color=c) for c in (G.HELD, G.RETRY, G.FAIL)]
    fig.legend(h, ["held at the first close", "held after a retry", "not held"], loc="upper right", ncol=3, frameon=False, fontsize=9.5)
    if a.title:
        fig.suptitle(a.title, x=0.03, ha="left", fontsize=14, color=G.INK)
    fig.text(0.03, 0.005, "MuJoCo contact world: jaw, target and neighbours. Held = lifted more than 20 mm and tilted less than 25 deg. "
             "Cross = the placed piece fell over.", fontsize=8.5, color=G.INK2)
    fig.tight_layout(rect=(0, 0.03, 1, 0.94))
    fig.savefig(a.out, facecolor="white")
    print(a.out)


if __name__ == "__main__":
    main()
