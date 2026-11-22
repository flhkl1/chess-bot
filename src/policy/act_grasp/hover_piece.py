"""Find a piece, hover over it, re-centre with the wrist camera, and stop there holding (torque on): the start pose
of every grasp demo and policy try. For checking the hover on its own.

  python src/policy/act_grasp/hover_piece.py --square d5 --piece queen
  python src/policy/act_grasp/hover_piece.py --square d5 --no-wrist      # YOLO position only

Run from the repo root of this branch after `source setup/env.sh`. The arm moves (IK, the runner's safety checks).
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ikbridge as B  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--square", required=True)
    ap.add_argument("--piece", help="piece type (default: what the cameras say)")
    ap.add_argument("--no-wrist", action="store_true")
    ap.add_argument("--slow", action="store_true")
    a = ap.parse_args(argv)
    s = B.open_session(slow=a.slow)
    try:
        p = B.find_piece(s, a.square, a.piece)
        xy, info = B.hover_over(s, p, wrist=not a.no_wrist)
        d = (xy - __import__("numpy").array(info["xy0"])) * 1000
        print(f"holding over {p['colour']} {p['piece']} on {a.square}; wrist moved the hover {d[0]:+.1f} / {d[1]:+.1f} mm")
    finally:
        s.close()     # torque stays on


if __name__ == "__main__":
    main()
