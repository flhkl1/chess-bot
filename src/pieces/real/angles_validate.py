# ruff: noqa
# Validation uses rendered cameras ONLY to check the estimator geometry (no render is used for training this round).
"""Check the corner-based angle estimator on Blender renders whose exact cameras are known."""
import json, sys
import numpy as np
sys.path[:0] = ["src/board"]
from geometry import h_from_corners  # noqa: E402

def estimate(c_centred, f_fallback):
    H = h_from_corners(c_centred); H = H / np.linalg.norm(H[:, 0])
    h1, h2 = H[:, 0], H[:, 1]
    f2 = []
    den = h1[2] * h2[2]
    if abs(den) > 1e-12: f2.append(-(h1[0] * h2[0] + h1[1] * h2[1]) / den)
    den = h1[2] ** 2 - h2[2] ** 2
    if abs(den) > 1e-12: f2.append(-(h1[0] ** 2 + h1[1] ** 2 - h2[0] ** 2 - h2[1] ** 2) / den)
    f2 = [x for x in f2 if x > 0]
    f_img = np.sqrt(np.median(f2)) if f2 else np.nan
    f = f_img if np.isfinite(f_img) and 0.7 * f_fallback < f_img < 1.4 * f_fallback else f_fallback
    M = np.diag([1 / f, 1 / f, 1]) @ H
    lam = (np.linalg.norm(M[:, 0]) + np.linalg.norm(M[:, 1])) / 2
    r1, r2, t = M[:, 0] / lam, M[:, 1] / lam, M[:, 2] / lam
    if t[2] < 0: r1, r2, t = -r1, -r2, -t
    R = np.c_[r1, r2, np.cross(r1, r2)]
    rel = -R.T @ t - [4, 4, 0]
    return f_img, f, np.degrees(np.arctan2(abs(rel[2]), np.hypot(rel[0], rel[1])))

rows = []
for part in ["part0", "part1"]:
    for line in open(f"data/pieces/synth/{part}/labels.jsonl"):
        l = json.loads(line)
        K, R, t = np.array(l["K"]), np.array(l["R"]), np.array(l["t"])
        X = np.array([[-4, -4, 0], [4, -4, 0], [4, 4, 0], [-4, 4, 0]], float)  # a1,h1,h8,a8 (board units, centred)
        P = (K @ (R @ X.T + t[:, None])).T
        uv = P[:, :2] / P[:, 2:]
        c = uv - [K[0, 2], K[1, 2]]  # principal point (render: image centre)
        # true elevation: camera centre relative to board centre
        C = -R.T @ t
        el_true = np.degrees(np.arctan2(abs(C[2]), np.hypot(C[0], C[1])))
        f_img, f_used, el_est = estimate(c, f_fallback=K[0, 0])  # oracle fallback = true f, to isolate the solve
        rows.append((el_true, l.get("elev_deg"), K[0, 0], f_img, el_est))
        if len(rows) >= 1500: break
A = np.array(rows, float)
el, f_true, f_img, el_est = A[:, 0], A[:, 2], A[:, 3], A[:, 4]
ok = np.isfinite(f_img)
print("n", len(A), "f solvable", ok.mean().round(3))
for lo, hi in [(10, 30), (30, 45), (45, 60), (60, 75), (75, 85), (85, 90.1)]:
    m = (el >= lo) & (el < hi)
    if m.sum() == 0: continue
    fe = np.abs(f_img[m & ok] / f_true[m & ok] - 1) * 100
    print(f"true elev {lo:4.0f}-{hi:<4.0f} n={m.sum():4d}  |f err| median {np.median(fe) if len(fe) else np.nan:6.2f}%  "
          f"|elev err| median {np.median(np.abs(el_est[m]-el[m])):.2f} deg, p95 {np.percentile(np.abs(el_est[m]-el[m]),95):.2f} deg")
print("check renderer elev_deg vs computed:", np.nanmax(np.abs(A[:, 1] - el)).round(2))

# With corner-label noise (sigma as a fraction of image width; 0.15% ~ 5 px and 0.5% ~ 15 px on a 3072 px photo)
rng = np.random.default_rng(0)
for frac in (0.0015, 0.005):
    errs, fails = [], []
    for line_i, line in enumerate(open("data/pieces/synth/part0/labels.jsonl")):
        if line_i >= 1200: break
        l = json.loads(line)
        K, R, t = np.array(l["K"]), np.array(l["R"]), np.array(l["t"])
        X = np.array([[-4, -4, 0], [4, -4, 0], [4, 4, 0], [-4, 4, 0]], float)
        P = (K @ (R @ X.T + t[:, None])).T
        uv = P[:, :2] / P[:, 2:] + rng.normal(0, frac * l["W"], (4, 2))
        C = -R.T @ t
        el = np.degrees(np.arctan2(abs(C[2]), np.hypot(C[0], C[1])))
        f_img, f_used, el_est = estimate(uv - [K[0, 2], K[1, 2]], f_fallback=K[0, 0])
        errs.append((el, el_est, f_used == K[0, 0]))
    E = np.array(errs, float)
    print(f"noise {frac*100:.2f}% of width:")
    for lo, hi in [(10, 30), (30, 45), (45, 60), (60, 75), (75, 90.1)]:
        m = (E[:, 0] >= lo) & (E[:, 0] < hi)
        if m.sum():
            d = np.abs(E[m, 1] - E[m, 0])
            print(f"   true elev {lo:3.0f}-{hi:<4.0f} n={m.sum():4d}  |elev err| median {np.median(d):.2f}, p95 {np.percentile(d, 95):.2f} deg, fallback f used {E[m, 2].mean()*100:.0f}%")
