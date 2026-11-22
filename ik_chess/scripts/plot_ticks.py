"""usage: plot_ticks.py TICKS.json OUT.png [TITLE]   per-tick non-target / target-non-pad distances of one move (clr_measure rows), coloured by phase."""
import json, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
rows = json.load(open(sys.argv[1])); ph = sorted({r["phase"] for r in rows}); cm = plt.cm.tab10
fig, ax = plt.subplots(2, 1, figsize=(12, 6), sharex=True)
for i, p in enumerate(ph):
    ii = [k for k, r in enumerate(rows) if r["phase"] == p]
    ax[0].scatter(ii, [rows[k]["non_mm"] for k in ii], s=4, color=cm(i % 10), label=p); ax[1].scatter(ii, [rows[k]["tgt_mm"] for k in ii], s=4, color=cm(i % 10))
w = min(rows, key=lambda r: r["non_mm"])
ax[0].axhline(0.6, color="r", ls="--", lw=.8); ax[0].axhline(0, color="k", lw=.6); ax[0].set_ylim(-3, 25); ax[1].set_ylim(-5, 25)
ax[0].set_ylabel("non-target piece to arm (mm)"); ax[1].set_ylabel("moved piece to non-pad arm (mm)"); ax[1].set_xlabel("tick (20 ms)"); ax[0].legend(ncol=5, fontsize=7)
ax[0].set_title((sys.argv[3] if len(sys.argv) > 3 else "") + f"  closest non-target {w['non_mm']} mm: {w['piece']} / {w['part']} / {w['phase']}")
fig.savefig(sys.argv[2], dpi=110)
