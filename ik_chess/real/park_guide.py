"""Free-drive guide into the planner's parking pose HOME_Q (where every real run starts and ends).

The arm goes LIMP (torque off). Move it by hand; the terminal shows each joint's error to HOME_Q in degrees, a render of
the arm now vs the target is written to --preview (for a browser live view), and spd-say names the joint with the
largest error every few seconds. 'q' Enter finishes; torque stays OFF (the parking pose rests on the shoulder stop).

  python ik_chess/real/park_guide.py [--preview PATH]
"""
import argparse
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
from ik_chess.arm import HOME_Q  # noqa: E402

JOINTS = ["shoulder pan", "shoulder lift", "elbow", "wrist flex", "wrist roll"]
TOL_DEG = 3.0


def say(text):
    try:
        subprocess.Popen(["spd-say", text], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except FileNotFoundError:
        pass


class Preview:
    """Render the twin's arm at two poses side by side (MuJoCo, offscreen)."""

    def __init__(self, twin, path):
        import mujoco
        self.mj, self.tw, self.path = mujoco, twin, Path(path)
        self.r = mujoco.Renderer(twin.w.m, 360, 400)
        self.cam = mujoco.MjvCamera()
        self.cam.lookat[:] = [0.0, 0.05, 0.16]
        self.cam.distance, self.cam.azimuth, self.cam.elevation = 0.75, 200.0, -15.0
        self.d = mujoco.MjData(twin.w.m)
        self.qa = twin.kin.qa[:5]

    def frame(self, q5, label, col):
        import cv2
        self.d.qpos[:] = self.tw.w.d.qpos
        for a, v in zip(self.qa, q5):
            self.d.qpos[a] = v
        self.mj.mj_forward(self.tw.w.m, self.d)
        self.r.update_scene(self.d, self.cam)
        img = cv2.cvtColor(self.r.render(), cv2.COLOR_RGB2BGR)
        cv2.putText(img, label, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5)
        cv2.putText(img, label, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 2)
        return img

    def write(self, q_now, errs):
        import cv2
        img = np.hstack([self.frame(q_now, "NOW", (0, 200, 255)), self.frame(HOME_Q[:5], "TARGET (parking)", (0, 220, 0))])
        y = 340
        for n, e in zip(JOINTS, errs):
            ok = abs(e) <= TOL_DEG
            cv2.putText(img, f"{n}: {e:+.0f}", (12 if y > 0 else 12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 160, 0) if ok else (0, 0, 220), 1)
            y -= 18
        tmp = str(self.path) + ".tmp.jpg"
        cv2.imwrite(tmp, img)
        os.replace(tmp, self.path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--preview", default=None, help="jpg path for a live render of now vs target")
    a = ap.parse_args()
    cfg = Config.load(a.config)
    twin = Twin(cfg, default_board_model())
    prev = Preview(twin, a.preview) if a.preview else None
    print("The arm goes LIMP so you can move it by hand. Support it.")
    if input("Type 'FREE DRIVE' to continue: ").strip() != "FREE DRIVE":
        sys.exit("not confirmed")
    units = Units.from_config(cfg)
    drv = LeRobotDriver(cfg, units)
    drv.connect()
    drv.torque_off()
    say("Free drive. Fold the arm into the parking pose.")
    print("Move each joint until its error is within +-3 deg. 'q' Enter = finish (torque stays off).\n")
    last_say, last_prev = 0.0, 0.0
    try:
        while True:
            q = drv.read_q()
            err = np.degrees(q[:5] - HOME_Q[:5])
            line = "  ".join(f"{n} {e:+6.1f}" for n, e in zip(JOINTS, err))
            done = bool(np.all(np.abs(err) <= TOL_DEG))
            sys.stdout.write("\r  " + line + ("   PARKED" if done else "          "))
            sys.stdout.flush()
            now = time.time()
            if prev and now - last_prev > 0.3:
                prev.write(q[:5], err)
                last_prev = now
            if now - last_say > 4.0:
                if done:
                    say("Parked. Type q and press Enter.")
                else:
                    k = int(np.argmax(np.abs(err)))
                    say(f"{JOINTS[k]}, {abs(err[k]):.0f} degrees off.")
                last_say = now
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if r and sys.stdin.readline().strip().lower() == "q":
                break
    finally:
        drv.close()
        print("\nTorque is still OFF. The parking pose rests on the shoulder stop; if it is not stable, support the arm.")


if __name__ == "__main__":
    main()
