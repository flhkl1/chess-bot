"""feh deck of the backbone comparison (figures only, no photos, committed). python deck.py  (reads results/pieces/backbones/{table,paired_fenit,latency}.json)"""
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

O = "results/pieces/backbones/feh"
os.makedirs(f"{O}/captions", exist_ok=True)
T = {r["name"]: r for r in json.load(open("results/pieces/backbones/table.json"))}
P = json.load(open("results/pieces/backbones/paired_fenit.json"))
names = ["dinov2_s", "dinov2_b", "dinov2_l", "dinov3_b", "siglip2_b", "eva02_b", "convnextv2_b"]
lab = {"dinov2_s": "DINOv2-S\n(control)", "dinov2_b": "DINOv2-B", "dinov2_l": "DINOv2-L", "dinov3_b": "DINOv3-B", "siglip2_b": "SigLIP2-B", "eva02_b": "EVA02-B", "convnextv2_b": "ConvNeXt-V2-B\n(recipe fails)"}
col = {n: ("#c0392b" if n == "convnextv2_b" else "#1f6fb4" if n == "dinov2_l" else "#7a8fa6") for n in names}
plt.rcParams.update({"font.size": 14, "axes.spines.top": False, "axes.spines.right": False})


def save(fig, name, cap):
    fig.savefig(f"{O}/{name}.png", dpi=110, bbox_inches="tight")
    plt.close(fig)
    open(f"{O}/captions/{name}.png.txt", "w").write(cap)


def bars(ax, vals, title, ylab="boards fully right, %", ci=None):
    x = np.arange(len(names))
    ax.bar(x, vals, color=[col[n] for n in names])
    for i, v in enumerate(vals):
        ax.text(i, v + 1, f"{v:.0f}", ha="center")
    ax.set_xticks(x, [lab[n].replace("\n", " ") for n in names], fontsize=10, rotation=30, ha="right")
    ax.set_title(title)
    ax.set_ylabel(ylab)


f, ax = plt.subplots(1, 3, figsize=(20, 5.5))
bars(ax[0], [T[n]["video"]["exact"] for n in names], "held-out videos (in-domain, 1,906 boards)")
bars(ax[1], [T[n]["fenit"]["all"]["exact"] for n in names], "Fenit (unseen sets, 299 photos)")
bars(ax[2], [T[n]["chessq"]["auto50"]["exact"] for n in names], "ChessQ automatic 50 (unseen sets)")
f.suptitle("00 Overview: one recipe, seven trunks. DINOv2-L is best everywhere; DINOv3, SigLIP2, EVA02 do not beat DINOv2-B", fontsize=15)
save(f, "00_overview", "Seven pretrained trunks fine-tuned with ONE recipe (8 boards x K=24 crops, 3 epochs, layer-wise LR decay 0.85), scored on the held-out videos and on sets never trained on. Bottom line: DINOv2 wins and scales (S < B < L); the newer DINOv3 / SigLIP2 / EVA02 are not better than DINOv2-B; ConvNeXt-V2 fails under this recipe (not a ranking). Exact boards, %. ChessQ n=50 is noisy.")

f, ax = plt.subplots(1, 2, figsize=(16, 5.5))
bars(ax[0], [T[n]["video"]["elev"]["elev 45-65"]["exact"] for n in names], "held-out videos, elevation 45-65 deg (n=471)")
bars(ax[1], [T[n]["fenit"]["45-65"]["exact"] for n in names], "Fenit, elevation 45-65 deg (n=88)")
f.suptitle("01 The robot's camera band (about 57 deg): DINOv2-L leads by the widest margin", fontsize=15)
save(f, "01_robot_band", "Same models, only photos at elevation 45-65 deg, the band of the robot camera (about 57 deg). DINOv2-L vs DINOv2-B: videos 73 vs 70, Fenit 47 vs 31 exact boards. Fenit has only 88 photos in this band: read with the paired CIs on slide 02.")

f, ax = plt.subplots(figsize=(11, 5.5))
ms = ["dinov2_l", "dinov3_b", "dinov2_s", "siglip2_b", "eva02_b"]
for k, (tag, c, off) in enumerate((("all", "#1f6fb4", -0.12), ("elev45-60", "#c0392b", 0.12))):
    for i, m in enumerate(ms):
        v, lo, hi = P[m][tag]["exact_pts"]
        ax.errorbar(v, i + off, xerr=[[v - lo], [hi - v]], fmt="o", color=c, label=("all 299 photos" if tag == "all" else "elevation 45-60 deg (83 photos)") if i == 0 else None, capsize=4)
ax.axvline(0, color="k", lw=1)
ax.set_yticks(range(len(ms)), [lab[m].split("\n")[0] for m in ms])
ax.set_xlabel("boards fully right, points vs DINOv2-B (paired cluster bootstrap 95% CI)")
ax.legend(loc="lower left")
ax.set_title("02 Fenit, paired differences vs DINOv2-B", fontsize=15)
save(f, "02_paired_fenit", f"Paired difference to DINOv2-B on Fenit, 95% CI from a bootstrap over {P['n_clusters']} clusters of near-identical photos (not over {P['n_photos']} photos, which are game sequences). DINOv2-L is +10.4 points (6.7 to 16.8), +16.9 at 45-60 deg (10.0 to 24.3). SigLIP2-B and EVA02-B are worse than DINOv2-B; DINOv3-B and DINOv2-S are not distinguishable.")

L = {r["name"]: r for r in json.load(open("results/pieces/backbones/latency.json"))["rows"]}
f, ax = plt.subplots(figsize=(10, 6))
for n in names[:-1]:
    ax.scatter(L[n]["gpu_ms_per_board"], T[n]["unseen_mean_exact"], s=140, color=col[n])
    ax.annotate(lab[n].split("\n")[0], (L[n]["gpu_ms_per_board"], T[n]["unseen_mean_exact"]), textcoords="offset points", xytext=(8, 5))
ax.set_xscale("log")
ax.set_xlabel("laptop RTX 4060 ms per board (64 squares, fp16)")
ax.set_ylabel("unseen exact boards, % (mean of ChessQ-50 and Fenit)")
ax.set_title("03 Cost: DINOv2-L reads a board in 0.3 s", fontsize=15)
save(f, "03_cost", "Accuracy on unseen sets against laptop GPU time per board. DINOv2-L (305 M parameters) is 311 ms per board, DINOv2-B 98 ms, DINOv2-S 32 ms; the robot plays one move at a time, so 0.3 s is affordable. ConvNeXt-V2-B omitted (recipe failure).")
print("deck ok")
