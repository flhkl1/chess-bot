cd ~/Desktop/chess/chess-bot-long-arm || exit 1
python3 - <<'PY'
import json, copy
from pathlib import Path
W = Path("calib")
src = json.loads((W / "board_model_long.json").read_text()); cfg = json.loads((W / "ik_real_long.json").read_text())
PAN_Y, SQ, TOP = 38.8, 42.0, float(src["top_surface_z_mm"])
for gap in (170, 180, 190, 200, 210, 220):
    yn = PAN_Y + gap; yf = yn + 8 * SQ; xa, xh = 4 * SQ, -4 * SQ
    m = copy.deepcopy(src)
    m.update({"corners_mm": {"a1": [xa, yf, TOP], "h1": [xh, yf, TOP], "h8": [xh, yn, TOP], "a8": [xa, yn, TOP]}, "corner_sigma_mm": {}, "square_mm": SQ,
              "top_surface_z_mm": TOP, "normal": [0.0, 0.0, 1.0], "yaw_deg": 180.0, "center_mm": [0.0, yn + 4 * SQ, TOP], "origin_mm": [xa, yf, TOP],
              "files_dir": [-1.0, 0.0, 0.0], "ranks_dir": [0.0, -1.0, 0.0], "method": f"nominal_nospring_g{gap}"})
    (W / f"main42/board_ns{gap}.json").write_text(json.dumps(m, indent=1))
    c = copy.deepcopy(cfg); c["board_model"] = f"calib/main42/board_ns{gap}.json"; c["shoulder_lift_min_deg"] = -50.0
    (W / f"main42/cfg_ns{gap}.json").write_text(json.dumps(c, indent=1))
print("configs written: lift floor -50 (measured lean-back -54.45), top z", TOP)
PY
tmux has-session -t main42 2>/dev/null || tmux new-session -d -s main42 -n idle "sleep 86400"
for g in 170 180 190 200 210 220; do
  tmux kill-window -t main42:ns$g 2>/dev/null
  tmux new-window -t main42 -n ns$g "scripts/long_arm/ik.sh match --robot-color black --script-game 0 --no-cameras --config calib/main42/cfg_ns$g.json > calib/main42/dry_ns$g.log 2>&1; echo EXIT \$? >> calib/main42/dry_ns$g.log"
done
sleep 5; tmux ls | head -3
