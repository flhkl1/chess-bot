# ruff: noqa: SIM115
"""Phase-2 summary table (arms x LAO tests) and per-angle-bin figures from the real_report.py JSON files.
  python src/pieces/real/phase2_summary.py     # reads results/pieces/real/report_<arm>.json -> report_phase2.md, fig_*.png"""

import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

R = "results/pieces/real"
rep = {}
for f in os.listdir(R):
    if f.startswith("report_") and f.endswith(".json") and f != "report_phase2.json":
        d = json.load(open(f"{R}/{f}"))
        rep.update(d)  # {arm name: {group: summary}}
NAMES = {"base": "BASE (all train photos)", "lao_elev": "LAO-elev real only", "r1_lao_elev": "R1 homography (all LAO photos)", "r1eq_lao_elev": "R1-equal homography (bulk photos)", "r3_lao_elev": "R3 ViewCrafter",
         "lao_az": "LAO-az real only", "r1_lao_az": "R1 homography (all LAO photos)", "r1eq_lao_az": "R1-equal homography (bulk photos)", "r3_lao_az": "R3 ViewCrafter",
         "r1_full": "R1-full homography", "r1eq_full": "R1-equal-full homography", "r3_full": "R3-full ViewCrafter"}
BLOCKS = [("LAO-elev: train < 45 deg", ["lao_elev", "r1_lao_elev", "r1eq_lao_elev", "r3_lao_elev"], ["elev >= 45", "elev >= 48"]),
          ("LAO-az: train White half", ["lao_az", "r1_lao_az", "r1eq_lao_az", "r3_lao_az"], ["Black half (az 90-270)"]),
          ("full data", ["base", "r1_full", "r1eq_full", "r3_full"], ["all test", "elev >= 45", "Black half (az 90-270)"])]


def cell(r, k):
    v, (lo, hi) = r[k], r[k + "_ci"]
    return f"{100 * v:.1f} ({100 * lo:.1f}-{100 * hi:.1f})"


lines = ["| arm | held-out test set | n | per-square GT corners | all-64 boards GT corners | all-64 boards detected corners |", "|---|---|---|---|---|---|"]
for title, arms, groups in BLOCKS:
    lines.append(f"| **{title}** | | | | | |")
    for g in groups:
        if "base" not in arms and "base" in rep:
            b = rep["base"][g]
            lines.append(f"| BASE reference (all photos) | {g} | {b['n']} | {cell(b, 'acc_gt')} | {cell(b, 'all64_gt')} | {cell(b, 'all64_det')} |")
        for a in arms:
            if a in rep:
                r = rep[a][g]
                lines.append(f"| {NAMES[a]} | {g} | {r['n']} | {cell(r, 'acc_gt')} | {cell(r, 'all64_gt')} | {cell(r, 'all64_det')} |")
open(f"{R}/report_phase2.md", "w").write("\n".join(lines))
print("\n".join(lines))


def bars(arms, groups, labels, title, fn):
    arms = [a for a in arms if a in rep]
    x = np.arange(len(groups))
    w = 0.8 / max(len(arms), 1)
    fig, ax = plt.subplots(figsize=(1.6 * len(groups) + 3, 4.6))
    cols = ["#888888", "#3b6fb6", "#e0a030", "#8e5ea2", "#c0392b"]
    for i, a in enumerate(arms):
        v = np.array([rep[a][g]["all64_gt"] if rep[a][g]["n"] else np.nan for g in groups]) * 100
        lo = np.array([rep[a][g]["all64_gt_ci"][0] if rep[a][g]["n"] else np.nan for g in groups]) * 100
        hi = np.array([rep[a][g]["all64_gt_ci"][1] if rep[a][g]["n"] else np.nan for g in groups]) * 100
        ax.bar(x + i * w, v, w * 0.92, yerr=[v - lo, hi - v], capsize=2, label=NAMES.get(a, a), color=cols[i % 5])
    ax.set_xticks(x + w * (len(arms) - 1) / 2)
    ax.set_xticklabels([f"{l}\n(n={rep[arms[0]][g]['n']})" for g, l in zip(groups, labels)], fontsize=8)
    ax.set_ylabel("boards with all 64 squares right (%)")
    ax.set_ylim(0, 105)
    ax.set_title(title)
    ax.legend(fontsize=7, loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=3)
    plt.tight_layout()
    plt.savefig(f"{R}/{fn}", dpi=120)
    plt.close()


eg = [f"elev {lo}-{lo + 10}" for lo in (20, 30, 40, 50)]
bars(["base", "lao_elev", "r1_lao_elev", "r1eq_lao_elev", "r3_lao_elev"], eg, ["20-30", "30-40", "40-50", "50-60"], "LAO-elev: boards fully right by camera elevation (deg), test photos", "fig_elev_bins.png")
ag = [f"az {lo}-{lo + 45}" for lo in range(0, 360, 45)]
bars(["base", "lao_az", "r1_lao_az", "r1eq_lao_az", "r3_lao_az"], ag, [f"{lo}-{lo + 45}" for lo in range(0, 360, 45)], "LAO-az: boards fully right by azimuth (deg; 90-270 = held-out Black half)", "fig_az_bins.png")
for pair in (("elev", ["base", "lao_elev", "r1_lao_elev", "r1eq_lao_elev", "r3_lao_elev"], ["elev >= 45", "elev >= 48"], ["elev >= 45", "elev >= 48"], "LAO-elev held-out test sets (boards fully right)", "fig_heldout_elev.png"),
             ("az", ["base", "lao_az", "r1_lao_az", "r1eq_lao_az", "r3_lao_az"], ["Black half (az 90-270)", "White half (az <90 or >=270)"], ["Black half (held out)", "White half (seen)"], "LAO-az held-out test set (boards fully right)", "fig_heldout_az.png"),
             ("full", ["base", "r1_full", "r1eq_full", "r3_full"], ["all test", "elev >= 45", "Black half (az 90-270)"], ["all test", "elev >= 45", "Black half"], "Full-data models (boards fully right)", "fig_full.png")):
    bars(*pair[1:])
print("figures written")
