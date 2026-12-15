cd ~/Desktop/chess/chess-bot-long-arm || exit 1
export PYTHONPATH= VLA_CHESS=$HOME/Desktop/chess/chess-bot/third_party/vla-chess
~/Desktop/chess/chess-bot-ik-real/.venv/bin/python - <<'PY'
import json, sys, shutil
sys.path.insert(0, "src/robot")
import calib_charuco as cc
from pathlib import Path
res = json.loads(Path("calib/main42/nexigo_all.json").read_text())
j = cc.kripner_json(res, "diagonal", model="NexiGo N60 FHD (side camera, ChArUco 48 views, main 2026-12-05)")
old = Path("calib/camera_intrinsics_diagonal.json")
if old.exists() and not Path("calib/camera_intrinsics_diagonal.sonix.json").exists():
    shutil.copy(old, "calib/camera_intrinsics_diagonal.sonix.json")
old.write_text(json.dumps(j, indent=1) + "\n")
print("wrote", old, {k: j[k] for k in ("fx", "fy", "cx", "cy") if k in j}, "fov", j.get("fov_h_deg"), j.get("fov_v_deg"))
PY
python3 - <<'PY'
from pathlib import Path
p = Path("calib/ik_real_long.json"); s = p.read_text()
new = '"cam_diagonal": "/dev/v4l/by-id/usb-webcamvendor_NexiGo_N60_FHD_Webcam_Apr_10_2024-10:29:26-N60V1-video-index0"'
s2 = s.replace('"cam_diagonal": null', new)
p.write_text(s2); print("cam_diagonal set to the NexiGo" if s2 != s else "cam_diagonal unchanged?")
PY
grep -n '"cam_diagonal"' calib/ik_real_long.json | cut -c1-140
flock -n /run/user/1000/ik_long_arm.lock ~/Desktop/chess/chess-bot-ik-real/.venv/bin/python - <<'PY'
import sys, time, numpy as np, cv2
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.cameras import CvCamera, Undistort
from pathlib import Path
cfg = Config.load("calib/ik_real_long.json")
und = Undistort(Path(cfg.intrinsics_dir) / "camera_intrinsics_diagonal.json")
c = CvCamera(cfg.cam_diagonal, cfg.cam_size, undistort=und, view="diagonal"); time.sleep(2.0)
fr = [c.latest().astype(np.float32) for _ in range(6) if time.sleep(0.15) is None]; c.close()
cv2.imwrite("calib/main42/side_und.jpg", cv2.cvtColor(np.mean(fr, 0).round().astype(np.uint8), cv2.COLOR_RGB2BGR)); print("side frame saved")
PY
