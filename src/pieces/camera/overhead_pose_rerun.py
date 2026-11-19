"""Re-run only selected (arm, square, border) rows of overhead_validation.json (e.g. after a keep-out change) and merge them in.
python overhead_pose_rerun.py VALIDATION.json arm:square:border [...]"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from overhead_pose import arm_keepout, default_board_model, overhead_pose, recommended_gap
from overhead_pose_validate import KEY

path = sys.argv[1]
rows = json.load(open(path))
todo = [t.split(":") for t in sys.argv[2:]]
cache = {}
for arm, s, b in todo:
    s, b = float(s), float(b)
    if (arm, s) not in cache:
        cache[(arm, s)] = arm_keepout(arm, default_board_model(s, 10, arm=arm), (0.0, 0.0))
    o = overhead_pose(default_board_model(s, b, arm=arm), arm=arm, keepout_points=cache[(arm, s)])
    new = dict(arm=arm, square_mm=s, border_mm=b, base_dist_mm=recommended_gap(arm, b), **{k: o[k] for k in KEY})
    for i, r in enumerate(rows):
        if r["arm"] == arm and r["square_mm"] == s and r["border_mm"] == b:
            rows[i] = new
    print(arm, s, b, new["eye_mm"], new["checks"]["arm"], flush=True)
json.dump(rows, open(path, "w"))
