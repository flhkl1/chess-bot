"""Fit the 42 mm board model from hand-guided tip positions at the centres of a1, h1, h8, a8 (main 2026-12-05).
CSV from `run.py fk` (one row per Enter, in the order a1, h1, h8, a8). Kabsch rigid fit board->robot; writes calib/board_model_long.json."""
import csv, json, sys, copy
import numpy as np
from pathlib import Path
rows = [r for r in csv.reader(open(sys.argv[1])) if r and r[0].strip() and not r[0].startswith("#")]
lab = {r[0].strip(): [float(v) for v in r[1:4]] for r in rows}
TIP = 6.0      # mm: the closed jaw tip hangs ~6 mm below the planner's TCP (touch.py TIP_BELOW_TCP); fk records the TCP
order = [k for k in (sys.argv[2].split(",") if len(sys.argv) > 2 and not sys.argv[2].startswith("--") else ["a1", "h1", "h8", "a8"]) if k in lab]
pts = np.array([[lab[k][0], lab[k][1], lab[k][2] - TIP] for k in order], float)
SQ = 42.0
B = {"a1": (0.5, 0.5), "h1": (7.5, 0.5), "h8": (7.5, 7.5), "a8": (0.5, 7.5)}
Bp = np.array([[B[k][0] * SQ, B[k][1] * SQ, 0.0] for k in order])
cb, cr = Bp.mean(0), pts.mean(0)
H = (Bp - cb).T @ (pts - cr)
U, S, Vt = np.linalg.svd(H)
D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
R = Vt.T @ D @ U.T
t = cr - R @ cb
fit = (R @ Bp.T).T + t
res = np.linalg.norm(fit - pts, axis=1)
print("measured (mm):", np.round(pts, 1).tolist())
print("fit residuals (mm):", np.round(res, 2).tolist(), "spacing a1-h1, h1-h8:", round(float(np.linalg.norm(pts[1]-pts[0])), 1), round(float(np.linalg.norm(pts[2]-pts[1])), 1), "(expect 294.0)")
corner = lambda f, r: (R @ np.array([f * SQ, r * SQ, 0.0]) + t).tolist()
m = json.loads(Path("calib/main42/board_model_long.27mm.json").read_text())
fd, rd, n = R[:, 0], R[:, 1], R[:, 2]
if n[2] < 0: n = -n
m.update({"corners_mm": {"a1": corner(0, 0), "h1": corner(8, 0), "h8": corner(8, 8), "a8": corner(0, 8)}, "corner_sigma_mm": {}, "square_mm": SQ,
  "square_sigma_mm": 0.0, "playing_area_mm": 8 * SQ, "top_surface_z_mm": float(corner(4, 4)[2]), "z_sigma_mm": float(res.max()), "normal": n.tolist(),
  "yaw_deg": float(np.degrees(np.arctan2(fd[1], fd[0]))), "yaw_sigma_deg": 0.0, "center_mm": corner(4, 4), "origin_mm": corner(0, 0),
  "files_dir": fd.tolist(), "ranks_dir": rd.tolist(), "thickness_mm": 25.0, "method": "hand_guided_corner_centres_main42",
  "notes": {"source": f"Andrew hand-guided the closed jaw tip to the centres of {','.join(order)} (run.py fk, 2026-12-05); Kabsch fit, residual max {res.max():.1f} mm"}})
if "--write" in sys.argv:
    p = Path("calib/board_model_long.json"); p.with_suffix(".json.prehand").write_text(p.read_text()); p.write_text(json.dumps(m, indent=1) + "\n"); print("written calib/board_model_long.json")
print("yaw", round(m["yaw_deg"], 2), "centre", [round(v, 1) for v in m["center_mm"]], "top z", round(m["top_surface_z_mm"], 1))
