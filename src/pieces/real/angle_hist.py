"""Histograms of camera elevation / azimuth per split from results/pieces/real/chessred2k_angles.json."""

import json

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

with open("results/pieces/real/chessred2k_angles.json") as f:
    A = json.load(f)
fig, ax = plt.subplots(1, 2, figsize=(11, 3.6))
cols = {"train": "#3b6fb6", "val": "#e0a030", "test": "#c0392b"}
for s in ("train", "val", "test"):
    e = [a["elev"] for a in A if a["split"] == s]
    ax[0].hist(e, bins=range(0, 100, 5), alpha=0.6, label=f"{s} ({len(e)})", color=cols[s])
ax[0].set_xlabel("camera elevation (deg, 90 = overhead)")
ax[0].set_ylabel("photos")
ax[0].legend()
ax[0].set_title("ChessReD2K elevation (corner-based estimate)")
for s in ("train", "test"):
    az = np.radians([a["az"] for a in A if a["split"] == s])
    ax[1].hist(np.degrees(az), bins=range(0, 405, 45), alpha=0.6, label=s, color=cols[s])
ax[1].set_xlabel("azimuth (deg, 0 = behind White, 90 = h-file side)")
ax[1].set_xticks(range(0, 361, 45))
ax[1].legend()
ax[1].set_title("azimuth")
plt.tight_layout()
plt.savefig("results/pieces/real/angle_hist.png", dpi=110)
print("ok")
