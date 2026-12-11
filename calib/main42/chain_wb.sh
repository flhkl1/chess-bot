cd ~/Desktop/chess/chess-bot-long-arm || exit 1
for i in $(seq 1 900); do [ -f calib/main42/live.done ] && break; sleep 1; done
[ -f calib/main42/live.done ] || { echo "live view not closed by the user in 15 min: NOT moving" > calib/main42/wb.log; exit 0; }
command cp calib/board_model_long.json calib/main42/board_model_long.wb2_yaw.json
python3 - <<'PY'
import json, copy
from pathlib import Path
W = Path("calib"); src = json.loads((W/"main42/board_model_long.27mm.json").read_text())
PAN_Y, SQ, GAP, TOP, DX, DY = 38.8, 42.0, 240.0, 26.8, 17.6, 6.2
yn = PAN_Y + GAP + DY; yf = yn + 8*SQ; xa, xh = 4*SQ + DX, -4*SQ + DX
m = copy.deepcopy(src)
m.update({"corners_mm": {"a1": [xa, yf, TOP], "h1": [xh, yf, TOP], "h8": [xh, yn, TOP], "a8": [xa, yn, TOP]}, "corner_sigma_mm": {}, "square_mm": SQ, "square_sigma_mm": 0.0,
  "playing_area_mm": 8*SQ, "top_surface_z_mm": TOP, "z_sigma_mm": 0.0, "normal": [0.0, 0.0, 1.0], "yaw_deg": 180.0, "yaw_sigma_deg": 0.0, "center_mm": [DX, yn + 4*SQ, TOP],
  "origin_mm": [xa, yf, TOP], "files_dir": [-1.0, 0.0, 0.0], "ranks_dir": [0.0, -1.0, 0.0], "thickness_mm": 25.0, "method": "nominal_main42_tape_plus_h8_shift",
  "notes": {"source": "42 mm board: tape (240 mm, centred, 25 mm thick) + the h8 wrist-look shift (+17.6, +6.2) mm, yaw left at 180 (3 local corners cannot fix yaw)"}})
(W/"board_model_long.json").write_text(json.dumps(m, indent=1) + "\n"); print("model reset: tape + h8 shift, yaw 180")
PY
rm -f calib/main42/wb.log; ts=$(date +%H%M%S)
scripts/long_arm/ik.sh wrist-board --squares h8,a8,e7,d5,b4,g4,c2,f2 --execute --slow --write --record runs/wb42_$ts 2>&1 | tee -a calib/main42/wb.log
echo EXIT ${PIPESTATUS[0]} >> calib/main42/wb.log
