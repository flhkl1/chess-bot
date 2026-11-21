"""Free-drive touch logger with live feedback (extrinsics touches, REAL_ROBOT 4.3).

The arm goes LIMP (torque off). Rest the closed jaw tip on a ChArUco inner corner; the screen shows, 5 times a second,
the tip position and its distance to the nearest corner under the current sheet->robot estimate. Press Enter to record
(type the corner number, then Enter: the number is required). Each record also stores the joint angles,
so joint offsets can be fitted afterwards. Empty input + 'q' Enter finishes. Torque stays OFF at the end.

  python ik_chess/real/touch_live.py --estimate sheet_to_robot.json --square_mm 28.43 --out calib/touches_live.csv
"""
import argparse
import json
import os
import select
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.boardlayout import default_board_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.driver import LeRobotDriver, Units  # noqa: E402
from real.twin import Twin  # noqa: E402
from calib_charuco import make_board  # noqa: E402  (src/robot is on sys.path via real.paths)


def say(text):
    try:
        subprocess.Popen(["spd-say", text], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except FileNotFoundError:
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--estimate", required=True, help="json with T_robot_sheet (4x4, mm)")
    ap.add_argument("--square_mm", type=float, required=True)
    ap.add_argument("--out", default="calib/touches_live.csv")
    a = ap.parse_args()

    cfg = Config.load(a.config)
    T = np.array(json.loads(Path(a.estimate).read_text())["T_robot_sheet"])
    C = np.asarray(make_board(a.square_mm).getChessboardCorners(), float)
    Cr = C @ T[:3, :3].T + T[:3, 3]                       # corners in the robot frame (current estimate)

    print("The arm goes LIMP so you can move it by hand. Support it.")
    if input("Type 'FREE DRIVE' to continue: ").strip() != "FREE DRIVE":
        sys.exit("not confirmed")
    units = Units.from_config(cfg)
    drv = LeRobotDriver(cfg, units)
    drv.connect()
    drv.torque_off()
    twin = Twin(cfg, default_board_model())
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    new = not out.exists()
    f = open(out, "a")
    if new:
        f.write("label,x,y,z,q0,q1,q2,q3,q4,q5,lr_pan,lr_lift,lr_elbow,lr_wflex,lr_wroll,lr_grip,t\n")
    say("Free drive. Touch a corner, type its number, and press Enter.")
    print("Touch a corner, hold still, type its number and press Enter. q Enter = finish.\n")
    n = 0
    try:
        while True:
            obs = drv._present()
            q = units.from_lerobot(obs)
            p = twin.tcp_of(q[:5]) * 1000.0
            d = np.linalg.norm(Cr - p, axis=1)
            k = int(np.argmin(d))
            dz = p[2] - Cr[k, 2]
            try:                                           # for a live camera overlay (optional reader)
                Path(str(out) + ".tip.json").write_text(json.dumps({"tip_mm": p.tolist(), "t": time.time()}))
            except OSError:
                pass
            sys.stdout.write(f"\r  tip x {p[0]:7.1f} y {p[1]:7.1f} z {p[2]:6.1f} mm | nearest corner {k:2d}: {d[k]:5.1f} mm"
                             f" (height above it {dz:+5.1f})   recorded {n}   ")
            sys.stdout.flush()
            r, _, _ = select.select([sys.stdin], [], [], 0.2)
            if not r:
                continue
            line = sys.stdin.readline().strip()
            if line.lower() == "q":
                break
            if not line.isdigit() or not 0 <= int(line) < len(C):
                print(f"\n  not recorded: type the corner number (0-{len(C) - 1}), then Enter")
                say("Type the corner number, then Enter.")
                continue
            label = int(line)
            lr = [obs[f"{m}.pos"] for m in ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]]
            f.write(",".join(str(v) for v in [label, *np.round(p, 2), *np.round(q, 5), *np.round(lr, 3), round(time.time(), 2)]) + "\n")
            f.flush()
            n += 1
            print(f"\n  recorded corner {label} ({d[label]:.1f} mm from the estimate)")
            say(f"Corner {label}. {d[label]:.0f} millimeters.")
    finally:
        f.close()
        drv.close()
        print(f"\n{n} touches in {out}. Torque is still OFF: support the arm, then lower it to rest.")
        say("Done. Torque is still off. Support the arm.")


if __name__ == "__main__":
    main()
