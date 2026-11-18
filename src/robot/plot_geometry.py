"""Deck + summary numbers from results/board_geometry/{mc_rows,render_rows}.json -> feh/*.png (+captions)."""
import json, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import cv2

R = Path(sys.argv[1] if len(sys.argv) > 1 else "results/board_geometry")
F = R / "feh"; (F / "captions").mkdir(parents=True, exist_ok=True)
rows = json.load(open(R / "mc_rows.json"))
M = ["two_view free z", "two_view z prior 2mm", "overhead_only", "diagonal_only", "overhead_only z+5mm"]
COL = {"two_view free z": "#1f77b4", "two_view z prior 2mm": "#08306b", "overhead_only": "#d95f02", "diagonal_only": "#1b9e77", "overhead_only z+5mm": "#fdb863"}
CALS = list(dict.fromkeys(r["cal"] for r in rows))


def sel(**kw):
    return [r for r in rows if all(r[k] == v for k, v in kw.items())]


def stat(rs, key, q=None):
    v = np.array([r[key] for r in rs])
    return float(np.median(v)) if q is None else float(np.percentile(v, q))


def save(name, cap):
    plt.tight_layout(); plt.savefig(F / f"{name}.png", dpi=110); plt.close()
    (F / "captions" / f"{name}.txt").write_text(cap)


summary = {}
# 1: corner error vs calibration quality (all sizes pooled, 1 px)
fig, ax = plt.subplots(1, 3, figsize=(15, 4.5))
for a, (key, lab) in zip(ax, (("corner", "mean corner error (mm)"), ("sq_err", "|square size error| (mm)"), ("yaw", "|yaw error| (deg)"))):
    w = 0.16
    for j, m in enumerate(M):
        v = [np.median(np.abs([r[key] for r in sel(cal=c, method=m, noise=1.0)])) for c in CALS]
        p90 = [np.percentile(np.abs([r[key] for r in sel(cal=c, method=m, noise=1.0)]), 90) for c in CALS]
        a.bar(np.arange(len(CALS)) + j * w, v, w, color=COL[m], label=m)
        a.errorbar(np.arange(len(CALS)) + j * w, v, yerr=[np.zeros(len(v)), np.array(p90) - np.array(v)], fmt="none", ecolor="k", lw=.7)
    a.set_xticks(np.arange(len(CALS)) + 2 * w); a.set_xticklabels([c.split(" (")[0] for c in CALS]); a.set_ylabel(lab); a.set_xlabel("calibration error injected"); a.set_yscale("log")
ax[0].legend(fontsize=7)
save("02_error_vs_calibration", "Median (bar) and 90th percentile (whisker) error over 4 square sizes x 200 boards, detector noise 1 px per corner, vs the injected calibration error (typical = 0.3 deg and 3 mm per axis extrinsics, 0.5% focal). Two views vs one view; 'z+5mm' = single view with a 5 mm wrong plane height. Log axis.")
for c in CALS:
    for m in M:
        rs = sel(cal=c, method=m, noise=1.0)
        summary[f"{c} | {m}"] = dict(corner_med=stat(rs, "corner"), corner_p90=stat(rs, "corner", 90), xy_med=stat(rs, "xy"), sq_med=float(np.median(np.abs([r['sq_err'] for r in rs]))),
                                     yaw_med=stat(rs, "yaw"), yaw_p90=stat(rs, "yaw", 90), z_med=stat(rs, "z"), pred_sigma=stat(rs, "pred_sigma"))
# 2: vs square size at typical calibration
fig, ax = plt.subplots(1, 2, figsize=(11, 4.3))
SQ = sorted({r["sq"] for r in rows})
for m in M:
    for a, cal in zip(ax, (CALS[0], CALS[2])):
        a.plot(SQ, [stat(sel(cal=cal, method=m, noise=1.0, sq=s), "corner") for s in SQ], "o-", color=COL[m], label=m)
        a.set_title(f"calibration: {cal}"); a.set_xlabel("square size (mm)"); a.set_ylabel("median corner error (mm)")
ax[0].legend(fontsize=7)
save("03_error_vs_square_size", "Median corner error vs board size (30.9 to 57 mm squares) with ideal and typical calibration, 1 px detector noise. The rig scales with the board so both cameras see it; error grows with board size because the cameras are farther away.")
# 3: noise sweep
fig, ax = plt.subplots(figsize=(6.5, 4.3))
for m in M[:3]:
    ax.plot([.5, 1, 2], [stat(sel(cal=CALS[0], method=m, noise=n), "corner") for n in (.5, 1.0, 2.0)], "o-", color=COL[m], label=m)
ax.set_xlabel("corner detector noise (px)"); ax.set_ylabel("median corner error (mm), ideal calibration"); ax.legend()
save("04_error_vs_detector_noise", "Detector-noise sweep with a perfect calibration (4 sizes pooled). The fit's predicted sigma follows this; the sub-mm numbers need sub-pixel corners, which lattice refinement gives (see the render slide).")
# 4: renders
try:
    rr = json.load(open(R / "render_rows.json"))
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.3))
    keys = ["hull/two_view", "lattice/two_view", "lattice/overhead_only", "lattice/diagonal_only"]
    ax[0].boxplot([[r[k]["corner"] for r in rr] for k in keys], tick_labels=[k.replace("/", "\n") for k in keys]); ax[0].set_yscale("log"); ax[0].set_ylabel("mean corner error (mm), MuJoCo renders with pieces")
    for k in keys[:2]:
        ax[1].plot(sorted({r["sq"] for r in rr}), [np.median([r[k]["corner"] for r in rr if r["sq"] == s]) for s in sorted({r["sq"] for r in rr})], "o-", label=k)
    ax[1].legend(); ax[1].set_xlabel("square size (mm)"); ax[1].set_ylabel("median corner error (mm)")
    save("05_renders_detector_in_loop", "Rendered boards with 24 random pieces; corners detected FROM the render: naive hull of the board pixels (pieces hide edge squares and shrink it) vs an emulated lattice refinement (homography through the centroids of the fully visible squares). Ideal extrinsics. The detector matters more than two-vs-one view.")
    summary["render"] = {k: dict(med=float(np.median([r[k]["corner"] for r in rr])), p90=float(np.percentile([r[k]["corner"] for r in rr], 90)),
                                 sq=float(np.median(np.abs([r[k]["sq"] for r in rr]))), yaw=float(np.median(np.abs([r[k]["yaw"] for r in rr])))) for k in keys}
    summary["render"]["n"] = len(rr)
except FileNotFoundError:
    pass
# overlays
n = 6
for i, p in enumerate(sorted((R / "renders").glob("*.jpg"))[:n]):
    (F / f"{10+i:02d}_overlay_{p.stem}.jpg").write_bytes(p.read_bytes())
    (F / "captions" / f"{10+i:02d}_overlay_{p.stem}.txt").write_text(f"MuJoCo render {p.stem}: green = fitted 8x8 grid from the two-view fit (lattice-detected corners), red circles = true corners, yellow crosses = detected corners.")
json.dump(summary, open(R / "summary.json", "w"), indent=1)
print(json.dumps(summary, indent=1)[:3000])
