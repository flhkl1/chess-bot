"""Write nominal 42 mm board models + configs for dry runs (main, 2026-12-05). Nothing moves; the real calib files are untouched."""
import json, math, copy, sys
from pathlib import Path
W = Path.home() / "Desktop/chess/chess-bot-long-arm"
src = json.loads((W / "calib/board_model_long.json").read_text())
cfg = json.loads((W / "calib/ik_real_long.json").read_text())
out = W / "calib/main42"; out.mkdir(exist_ok=True)
PAN_Y, SQ, TOP = 38.8, 42.0, float(sys.argv[1]) if len(sys.argv) > 1 else 21.8   # top surface z (table 1.8 + ~20 mm board)
for gap in (230, 250, 270):
    yn = PAN_Y + gap; yf = yn + 8 * SQ; xa, xh = 4 * SQ, -4 * SQ
    m = copy.deepcopy(src)
    m.update({"corners_mm": {"a1": [xa, yf, TOP], "h1": [xh, yf, TOP], "h8": [xh, yn, TOP], "a8": [xa, yn, TOP]},
              "corner_sigma_mm": {}, "square_mm": SQ, "square_sigma_mm": 0.0, "playing_area_mm": 8 * SQ,
              "top_surface_z_mm": TOP, "z_sigma_mm": 0.0, "normal": [0.0, 0.0, 1.0], "yaw_deg": 180.0, "yaw_sigma_deg": 0.0,
              "center_mm": [0.0, yn + 4 * SQ, TOP], "origin_mm": [xa, yf, TOP], "files_dir": [-1.0, 0.0, 0.0], "ranks_dir": [0.0, -1.0, 0.0],
              "border_mm": None, "thickness_mm": None, "views_used": [], "reproj_rms_px": {}, "method": "nominal_main42",
              "notes": {"source": f"NOMINAL 42 mm board for dry runs only (main 2026-12-05): near playing edge {gap} mm from the pan axis (y={PAN_Y}), x 0, yaw 180, top z {TOP} mm"}})
    (out / f"board_g{gap}.json").write_text(json.dumps(m, indent=1))
    c = copy.deepcopy(cfg); c["board_model"] = f"calib/main42/board_g{gap}.json"
    if isinstance(c.get("setup"), dict) and "hinge_gap" in c["setup"]:
        c["setup"]["hinge_gap"] = 0.0
    (out / f"cfg_g{gap}.json").write_text(json.dumps(c, indent=1))
    print(gap, "near y", round(yn, 1), "far y", round(yf, 1), "hinge_gap", c.get("setup", {}).get("hinge_gap"))
