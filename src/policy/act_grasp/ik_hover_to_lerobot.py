"""IK hover poses -> the CSV check_dataset.py --ik-hover reads (PROTOCOL.md section 2).

The IK runner's joint log (runs/<time>/joints.jsonl, written with --record) stores MODEL joint angles (radians, after
the joint offsets in calib/joint_residual_deg.json and the gripper mapping). The demos store raw LeRobot follower
readings (degrees, gripper 0..100). This converts the runner's holds back with the runner's own Units.to_lerobot, so
it needs a checkout of the IK branch (nov21 or later) and that rig's calib/ik_real.json.

  # 1. on the arm, record a hover over the six training squares (IK branch checkout):
  python ik_chess/real/run.py hover-test --squares b7,g7,d4,e5,b2,g2 --slow --execute --record runs/
  # 2. list the holds in that run's log, then pick the six hover holds in square order:
  python src/policy/act_grasp/ik_hover_to_lerobot.py --ik-repo ../chess-bot-ik-real runs/<time>/joints.jsonl
  python src/policy/act_grasp/ik_hover_to_lerobot.py --ik-repo ../chess-bot-ik-real runs/<time>/joints.jsonl \
      --pick 2,3,4,5,6,7 --squares b7,g7,d4,e5,b2,g2 --out ik_hover.csv
  # 3. python src/policy/act_grasp/check_dataset.py local/act_grasp_v1 --ik-hover ik_hover.csv

A hold = the command unchanged (every joint within 0.05 deg) for at least --min-hold-s; its pose is the mean MEASURED
joints over the hold's second half (the arm has settled).
"""

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

HOLD_TOL_RAD = float(np.deg2rad(0.05))
JOINTS = ["shoulder_pan.pos", "shoulder_lift.pos", "elbow_flex.pos", "wrist_flex.pos", "wrist_roll.pos", "gripper.pos"]


def find_holds(t, cmd, meas, min_hold_s=0.4, tol_rad=HOLD_TOL_RAD):
    """-> [(t_start, t_end, mean measured q over the second half)] for runs of a constant command."""
    t, cmd, meas = np.asarray(t, float), np.asarray(cmd, float), np.asarray(meas, float)
    holds, start = [], 0
    for i in range(1, len(t) + 1):
        if i == len(t) or np.abs(cmd[i] - cmd[start]).max() > tol_rad:
            if t[i - 1] - t[start] >= min_hold_s:
                mid = start + (i - start) // 2
                holds.append((float(t[start]), float(t[i - 1]), meas[mid:i].mean(0)))
            start = i
    return holds


def load_log(path):
    t, cmd, meas = [], [], []
    for line in Path(path).read_text().splitlines():
        r = json.loads(line)
        t.append(r["t"])
        cmd.append(r["cmd"])
        meas.append(r["meas"])
    return t, cmd, meas


def ik_units(ik_repo, config):
    """The runner's Units (model q <-> LeRobot dict), from its own code and config."""
    ik_repo = Path(ik_repo).resolve()
    sys.path.insert(0, str(ik_repo / "ik_chess"))
    from real.config import Config  # noqa: E402  (the IK branch's package)
    from real.driver import Units  # noqa: E402

    return Units.from_config(Config.load(config or ik_repo / "calib" / "ik_real.json"))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", help="the joints.jsonl the IK runner wrote under its --record folder")
    ap.add_argument("--ik-repo", required=True, help="checkout of the IK branch (nov21 or later)")
    ap.add_argument("--config", help="default: <ik-repo>/calib/ik_real.json")
    ap.add_argument("--min-hold-s", type=float, default=0.4)
    ap.add_argument("--pick", help="comma-separated hold numbers (from the listing), in square order")
    ap.add_argument("--squares", help="comma-separated squares matching --pick")
    ap.add_argument("--out", default="ik_hover.csv")
    a = ap.parse_args(argv)

    units = ik_units(a.ik_repo, a.config)
    holds = find_holds(*load_log(a.log), min_hold_s=a.min_hold_s)
    rows = [{k: float(v) for k, v in units.to_lerobot(q).items()} for _, _, q in holds]
    for i, ((t0, t1, _), r) in enumerate(zip(holds, rows, strict=True)):
        print(f"hold {i:2d}  t {t0:6.1f}-{t1:6.1f} s  " + "  ".join(f"{k.split('.')[0][:6]} {r[k]:7.1f}" for k in JOINTS))
    if not a.pick:
        print("\npick the hover holds with --pick (in the order of --squares)")
        return
    picks = [int(x) for x in a.pick.split(",")]
    squares = a.squares.split(",") if a.squares else []
    if len(picks) != len(squares):
        raise SystemExit("--pick and --squares need the same number of entries")
    with open(a.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["square", *JOINTS], lineterminator="\n")
        w.writeheader()
        for sq, i in zip(squares, picks, strict=True):
            w.writerow({"square": sq, **{k: round(rows[i][k], 2) for k in JOINTS}})
    print(f"wrote {a.out}")


if __name__ == "__main__":
    main()
