"""Figures from the sweep tables. python figs.py OUTDIR REAL_ROWS.json [sens_dir...]"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).parent))
import acc_curve

plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 110})
BLUE, ORANGE, GREEN, RED, GREY = "#2b6cb0", "#dd6b20", "#2f855a", "#c53030", "#718096"
KRIP_ELEV = 57.2
CORNER, SIDE = [45, 135, 225, 315], [0, 90, 180, 270]


def heatmap(d, out):
    azs = [0, 45, 90, 135, 180, 225, 270, 315]
    el = sorted(d.elev.unique())
    fig, axs = plt.subplots(1, 2, figsize=(11, 6))
    for ax, col, title in ((axs[0], "lt80", "Pieces less than 80% visible (%)"), (axs[1], "lost", "Pieces whose head or base is under 50% visible (%)")):
        M = np.array([[100 * d[(d.elev == e) & (d.az == a)][col].mean() for a in azs] for e in el])
        im = ax.imshow(M, origin="lower", aspect="auto", cmap="viridis_r", vmin=0, vmax=40)
        ax.set_xticks(range(8)); ax.set_xticklabels([f"{a}" for a in azs]); ax.set_yticks(range(len(el))); ax.set_yticklabels([f"{int(e)}" for e in el])
        for i in range(len(el)):
            for j in range(8):
                ax.text(j, i, f"{M[i, j]:.0f}", ha="center", va="center", fontsize=7, color="white" if M[i, j] < 22 else "black")
        ax.set_xlabel("azimuth (0 = behind White, 180 = arm side)"); ax.set_ylabel("elevation (deg)"); ax.set_title(title, fontsize=11)
        ax.axhline((KRIP_ELEV - el[0]) / 5, color=RED, lw=1, ls="--")
        ax.text(7.45, (KRIP_ELEV - el[0]) / 5 + 0.15, "current camera 57 deg", color=RED, ha="right", fontsize=8)
    fig.suptitle("Occlusion by neighbouring pieces, 300 real positions (lower is better)", fontsize=13)
    fig.tight_layout(); fig.savefig(out); plt.close(fig)


def tradeoff(d, out):
    fig, ax = plt.subplots(figsize=(9, 6))
    for azs, lab, c in ((CORNER, "corner views (45/135/225/315)", BLUE), (SIDE, "side-on views (0/90/180/270)", ORANGE)):
        g = d[d.az.isin(azs)].groupby("elev").lt80.mean() * 100
        ax.plot(g.index, g.values, color=c, lw=2.2, label="simulated: " + lab)
    ax.set_xlabel("camera elevation (deg, seen from the board centre)"); ax.set_ylabel("pieces under 80% visible (%)")
    ax.set_ylim(0, 50)
    ax2 = ax.twinx()
    ax2.spines["right"].set_visible(True)
    E = np.arange(25, 85, 2.5)
    for grp, c, lab in (("hard", GREEN, "measured accuracy, unseen sets (Fenit+ChessQ)"), ("easy", GREY, "measured accuracy, seen styles (ChessReD+videos)")):
        cv = np.array([acc_curve.curve(e, grp)[:3] for e in E])
        ok = ~np.isnan(cv[:, 0])
        ax2.plot(E[ok], cv[ok, 0], color=c, lw=2, ls="--", label=lab)
        ax2.fill_between(E[ok], cv[ok, 1], cv[ok, 2], color=c, alpha=0.15)
    ax2.set_ylim(50, 100); ax2.set_ylabel("pieces read correctly (%)")
    ax.axvline(KRIP_ELEV, color=RED, lw=1.2); ax.text(KRIP_ELEV + 0.8, 46, "current\ncamera", color=RED, fontsize=9)
    h1, l1 = ax.get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="upper center", fontsize=8, bbox_to_anchor=(0.5, -0.14), ncol=2, frameon=False)
    ax.set_title("Occlusion falls with height; measured accuracy peaks near 40-50 deg", fontsize=12)
    fig.tight_layout(); fig.savefig(out); plt.close(fig)


def sim_vs_real(rows, out):
    V = [r for r in rows if r["set"] == "video"]
    vis = np.array([r["vis"] for r in V]); w = np.array([r["wrong"] for r in V]); hd = np.array([r["head"] for r in V])
    rng = np.random.default_rng(0)
    bins = [("<50%", vis < .5), ("50-80%", (vis >= .5) & (vis < .8)), ("80-95%", (vis >= .8) & (vis < .95)), (">=95%", vis >= .95)]
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.4))
    for ax, (b, ttl) in zip(axs, ((bins, "simulated visible fraction of the piece"), ([("head <50%", hd < .5), ("head >=50%", hd >= .5)], "simulated head visibility"))):
        m, lo, hi = [], [], []
        for _, sel in b:
            x = w[sel]; bs = [x[rng.integers(0, len(x), len(x))].mean() for _ in range(300)]
            m.append(100 * x.mean()); lo.append(100 * np.percentile(bs, 2.5)); hi.append(100 * np.percentile(bs, 97.5))
        m, lo, hi = map(np.array, (m, lo, hi))
        ax.bar([n for n, _ in b], m, color=BLUE, yerr=[m - lo, hi - m], capsize=4)
        for i, (n, sel) in enumerate(b):
            ax.text(i, hi[i] + 0.4, f"n={sel.sum()}", ha="center", fontsize=8)
        ax.set_ylabel("real pieces read wrong (%)"); ax.set_xlabel(ttl)
    fig.suptitle("Held-out video frames: the model errs more where the simulator says pieces are hidden", fontsize=11)
    fig.tight_layout(); fig.savefig(out); plt.close(fig)


def sensitivity(main, others, out):
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.4))
    for k, dd in others["king"].items():
        for azs, c, lab in ((CORNER, BLUE, "corner"), (SIDE, ORANGE, "side-on")):
            g = dd[dd.az.isin(azs)].groupby("elev").lt80.mean() * 100
            axs[0].plot(g.index, g.values, color=c, ls={50: ":", 63: "-", 75: "--"}[k], lw=2, label=f"{lab}, king {k} mm")
    axs[0].set_xlabel("elevation (deg)"); axs[0].set_ylabel("pieces under 80% visible (%)"); axs[0].legend(fontsize=7); axs[0].set_title("Piece height (our set is unmeasured)")
    dd = others["dist"]
    for azs, c, lab in ((CORNER, BLUE, "corner"), (SIDE, ORANGE, "side-on")):
        for e, mk in ((40, "o"), (50, "s"), (60, "^")):
            g = dd[(dd.az.isin(azs)) & (dd.elev == e)].groupby("dist_factor").lt80.mean() * 100
            axs[1].plot(g.index, g.values, color=c, marker=mk, label=f"{lab} {e} deg")
    axs[1].set_xlabel("distance as a multiple of the closest fit"); axs[1].set_ylabel("pieces under 80% visible (%)"); axs[1].legend(fontsize=7); axs[1].set_title("Standing farther back")
    fig.tight_layout(); fig.savefig(out); plt.close(fig)


if __name__ == "__main__":
    out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
    main = pd.read_csv("results/pieces/camera/sweep_main.csv")
    heatmap(main, out / "fig_heatmap.png")
    tradeoff(main, out / "fig_tradeoff.png")
    sim_vs_real(json.load(open(sys.argv[2])), out / "fig_sim_vs_real.png")
    if len(sys.argv) > 3:
        sd = Path(sys.argv[3])
        from analyze import summarize
        def load(p):
            rows = []
            for l in open(p / "index.jsonl"):
                g = json.loads(l); g.update(summarize(p / (g["name"] + ".npz"))); rows.append(g)
            return pd.DataFrame(rows)
        sub = main[(main.az.isin([0, 45, 90, 180])) & (main.elev.isin([30, 45, 60, 75, 90]))]
        sensitivity(main, dict(king={50: load(sd / "sw_king50"), 63: sub, 75: load(sd / "sw_king75")}, dist=pd.concat([load(sd / "sw_dist"), main[(main.elev.isin([40, 50, 60])) & (main.az.isin([0, 45, 90, 180]))]])), out / "fig_sensitivity.png")
