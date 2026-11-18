#!/usr/bin/env python3
"""Overhead-camera pose for a demo-generation config, from src/pieces/camera/overhead_pose.py (issue #20).

  python src/policy/extended/place_overhead.py --overhead-pose-dir src/pieces/camera --arm long --square 57 --border 25 \\
         --out results/pi05_extended/overhead_long_57_b25.json
  then   apply_extended_arm.py <dir> --arm long --cell-mm 57 --border-mm 25 --overhead-json <that json>

The board model is overhead_pose.default_board_model (board centred on the base x, near edge `base-dist` from the pan axis). The
checks (whole board and border in frame with 5% margin, >= 40 px per square) must all be true; trade-offs are printed.
"""
import argparse
import json
import sys


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--overhead-pose-dir", default="src/pieces/camera")
    ap.add_argument("--arm", default="long", choices=["short", "extended", "long", "long150", "long125"])
    ap.add_argument("--square", type=float, default=30.9375)
    ap.add_argument("--border", type=float, default=23.5)
    ap.add_argument("--base-dist", type=float, default=None, help="pan axis to playing area near edge (mm); default per arm")
    ap.add_argument("--no-arm-check", action="store_true", help="skip the arm keep-out volume (needs armgeom + Kripner checkout)")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    sys.path.insert(0, a.overhead_pose_dir)
    from overhead_pose import default_board_model, overhead_pose
    if a.base_dist is None and a.arm in ("long", "long150", "long125", "extended"):
        a.base_dist = 100.0 if a.border <= 40.0 else 113.0   # arm-choice layout.recommended_gap (#53)
    bm = default_board_model(a.square, a.border, arm=a.arm, base_dist_mm=a.base_dist)
    out = overhead_pose(bm, arm=None if a.no_arm_check else a.arm, base_xy=(0.0, 0.0))
    out["generator_args"] = vars(a)
    out["board_model"] = bm
    json.dump(out, open(a.out, "w"), indent=1)
    print(out["mount"]["text"])
    print("checks:", out["checks"])
    for t in out["tradeoffs"]:
        print("TRADE-OFF:", t)
    ok = out["checks"]["whole_board_in_frame"] and out["checks"]["tops_in_frame"] and out["checks"]["px_ok"]
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
