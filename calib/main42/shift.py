"""Shift the board model and the camera extrinsics by (dx, dy) mm in the arm frame (Andrew 2026-12-06: 'off by 5 mm to the right: do 5 mm left')."""
import sys, json, shutil, time, numpy as np
from pathlib import Path
dx, dy = float(sys.argv[1]), float(sys.argv[2])
tag = time.strftime("%H%M%S")
bp, ep = Path("calib/board_model_long.json"), Path("calib/extrinsics_long.json")
shutil.copy(bp, f"calib/main42/board_model_long.preshift_{tag}.json"); shutil.copy(ep, f"calib/main42/extrinsics_long.preshift_{tag}.json")
m = json.loads(bp.read_text()); v = np.array([dx, dy, 0.0])
for k in ("origin_mm", "center_mm"):
    m[k] = (np.array(m[k]) + v).tolist()
m["corners_mm"] = {k: (np.array(c) + v).tolist() for k, c in m["corners_mm"].items()}
m["method"] = str(m.get("method", "")) + f"; shifted ({dx:+.1f}, {dy:+.1f}) mm (Andrew, by eye)"
bp.write_text(json.dumps(m, indent=1) + "\n")
ex = json.loads(ep.read_text())
for c in ex:
    T = np.array(c["T_rc"]); T[:3, 3] += v; c["T_rc"] = T.tolist()
ep.write_text(json.dumps(ex, indent=1) + "\n")
print(f"shifted the board and the cameras by ({dx:+.1f}, {dy:+.1f}) mm; backups *preshift_{tag}.json; e5 centre now",
      np.round(np.array(m["origin_mm"]) + 4.5 * m["square_mm"] * np.array(m["files_dir"]) + 4.5 * m["square_mm"] * np.array(m["ranks_dir"]), 1).tolist())
