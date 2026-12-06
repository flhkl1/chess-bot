"""Run overhead_pose over square size x border x arm preset. python overhead_pose_validate.py OUT.json [procs]"""
import json
import sys
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from overhead_pose import arm_keepout, default_board_model, overhead_pose, recommended_gap

SIZES = [30.9, 35, 40, 45, 50, 57]
BORDERS = [10, 25, 40, 50]
ARMS = ["short", "extended", "long"]
KEY = ("eye_mm", "look_at_mm", "tilt_deg", "heading_deg", "elev_board_centre_deg", "azimuth_offset_deg", "dolly_factor", "metrics", "checks", "tradeoffs", "elevation_map_deg", "px_map", "corners_px", "mount", "fovy_deg")


def run(a):
    arm, s = a
    bm0 = default_board_model(s, 10, arm=arm)
    ko = arm_keepout(arm, bm0, (0.0, 0.0))        # depends on the playing area only, not on the border
    rows = []
    for b in BORDERS:
        bm = default_board_model(s, b, arm=arm)
        o = overhead_pose(bm, arm=arm, keepout_points=ko)
        rows.append(dict(arm=arm, square_mm=s, border_mm=b, base_dist_mm=recommended_gap(arm, b), **{k: o[k] for k in KEY}))
    return rows


if __name__ == "__main__":
    import os
    arms = os.environ.get("ARMS", ",".join(ARMS)).split(",")          # e.g. ARMS=extended,long to redo only some presets (merge into the JSON)
    tasks = [(a, s) for a in arms for s in SIZES]
    with Pool(int(sys.argv[2]) if len(sys.argv) > 2 else 6) as p:
        rows = [r for rs in p.map(run, tasks, chunksize=1) for r in rs]
    if os.environ.get("ARMS") and Path(sys.argv[1]).exists():        # merge: replace the redone arms, keep the others
        old = [r for r in json.load(open(sys.argv[1])) if r["arm"] not in arms]
        rows = old + rows
    json.dump(rows, open(sys.argv[1], "w"))
    bad = [r for r in rows if r["tradeoffs"]]
    print(len(rows), "combinations;", len(bad), "with trade-offs")
