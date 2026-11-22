import json, io, contextlib, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from pathlib import Path
with contextlib.redirect_stdout(io.StringIO()):
    from rt_sheet import run_support, P4, board, sheet_kg, X as SX, Y as SY, t as ST, xr as SXR
O = Path(__file__).resolve().parents[4] / "results" / "antitip_redteam"
S = json.load(open(O / "rt_sheet.json"))
names = ["follower blocked TCP (stall)", "follower human 30 N", "leader hand 30 N", "leader yank 90 N"]
Xp = 0.25; cor = [(sx * (Xp / 2 - .02), sy * (Xp / 2 - .02)) for sx in (-1, 1) for sy in (-1, 1)]
with contextlib.redirect_stdout(io.StringIO()):
    k4 = run_support("K4b", Xp, Xp, 0.012, 0.45, (Xp / 2 - 0.045, 0.0), cor, (), SFs=1.0)
    k5 = run_support("K5", SX, SY, ST, sheet_kg, (SXR, -0.10), P4, board, SFs=1.0)
hd = [k4[n]["req_pull_per_pad_N"] for n in names]; cl = [k5[n]["req_pull_per_pad_N"] for n in names]
bb = [S["base_bolts"][n]["T_per_bolt_N"] for n in names]
x = np.arange(4); w = 0.27
fig, ax = plt.subplots(figsize=(9, 4.6))
ax.bar(x - w, cl, w, label="K5 desk clamp (cap 500 N assumed)", color="#4c78a8")
ax.bar(x, hd, w, label="K4b plate insert (cap 600 N assumed)", color="#72b7b2")
ax.bar(x + w, bb, w, label="base-to-plate M5 bolt (PLA slot, capacity unknown)", color="#e45756")
for i in range(4):
    ax.text(x[i] + w, bb[i] + 12, f"{bb[i]:.0f}", ha="center", fontsize=8); ax.text(x[i], hd[i] + 12, f"{hd[i]:.0f}", ha="center", fontsize=8)
ax.set_xticks(x); ax.set_xticklabels([n.replace(" (stall)", "").replace(" 30 N", "\n30 N").replace(" 90 N", "\n90 N") for n in names], fontsize=8)
ax.set_ylabel("tension per fastener, SF = 1 (N)"); ax.set_title("Same overturning moment, shorter lever: base bolts carry about 5x the hold-down load"); ax.legend(fontsize=8)
plt.tight_layout(); plt.savefig(O / "rt_load_per_fastener.png", dpi=110)
print("hold-down SF1:", np.round(hd, 0), "clamp", np.round(cl, 0), "bolt", np.round(bb, 0), "ratio bolt/insert", np.round(np.array(bb) / np.array(hd), 1))
