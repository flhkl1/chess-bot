import json, numpy as np
from pathlib import Path
run = sorted(Path("runs").glob("probe42_*/2026*"))[-1]
P = json.loads((run / "probes.json").read_text()); P = P if isinstance(P, list) else P.get("probes", [])
ev = [json.loads(l) for l in open(run / "events.jsonl") if '"probe"' in l]
m = json.loads(Path("calib/main42/board_model_long.before_z.json").read_text())
off = 0.85
pts = np.array([[e["xy_mm"][0], e["xy_mm"][1], p["z_tcp"] * 1000.0 - off] for e, p in zip(ev, P)])
A = np.c_[np.ones(len(pts)), pts[:, 0], pts[:, 1]]
a, b, c = np.linalg.lstsq(A, pts[:, 2], rcond=None)[0]
res = pts[:, 2] - A @ np.array([a, b, c])
print("touch points (x, y, top z):", np.round(pts, 1).tolist())
print(f"plane: z = {a:.2f} + {b:.5f} x + {c:.5f} y; residuals {np.round(res, 2).tolist()} mm")
z = lambda x, y: float(a + b * x + c * y)
for k, v in m["corners_mm"].items():
    v[2] = z(v[0], v[1])
cx, cy = m["center_mm"][0], m["center_mm"][1]
m["center_mm"][2] = z(cx, cy); m["top_surface_z_mm"] = z(cx, cy)
n = np.array([-b, -c, 1.0]); n /= np.linalg.norm(n); m["normal"] = n.tolist()
if "origin_mm" in m: m["origin_mm"][2] = z(m["origin_mm"][0], m["origin_mm"][1])
m["method"] = m.get("method", "") + "+probe_z"
m.setdefault("notes", {})["probe_z"] = f"top plane from 4 touch-offs 2026-12-05 22:16 (e7 d5 g4 b4): z = {a:.2f} + {b:.5f} x + {c:.5f} y mm"
Path("calib/board_model_long.json").write_text(json.dumps(m, indent=1) + "\n")
print("board top at centre now", round(z(cx, cy), 1), "mm; tilt", round(float(np.degrees(np.arccos(n[2]))), 2), "deg")
