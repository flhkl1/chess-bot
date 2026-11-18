"""Line your real setup up with the one the checkpoint was trained in.

Shows the live camera (undistorted with your intrinsics) with the simulator's view of the same camera on
top: Kripner's arm at READY, his board where it should be, the king on --king. Move the camera mount,
the board and the king until the green edges sit on the real ones.

  python src/robot/check_setup.py overhead --port /dev/ttyACM0 --overhead 0 --wrist 2 --king e2
  python src/robot/check_setup.py wrist    --port /dev/ttyACM0 --overhead 0 --wrist 2
  python src/robot/check_setup.py overhead --sim --board-offset 10,0,2 --save /tmp/demo.png   # what a board
                                                                         # 10 mm right, turned 2 deg looks like
Keys: 1 live, 2 sim, 3 blend, e edges on/off, s save a PNG, q quit.
The arm moves (slowly) to READY first, so both views show it in the same pose: clear the table.
"""

import argparse
import os
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), os.environ.get("VLA_CHESS", str(HERE.parents[1] / "third_party" / "vla-chess"))]

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from robots import SimRobot, board_pose_file  # noqa: E402


def overlay(live, ref, mode, edges, alpha=0.5):
    out = {1: live, 2: ref, 3: (alpha * live + (1 - alpha) * ref).astype(np.uint8)}[mode].copy()
    if edges:
        e = cv2.Canny(cv2.cvtColor(ref, cv2.COLOR_RGB2GRAY), 60, 160) > 0
        e = cv2.dilate(e.astype(np.uint8), np.ones((2, 2), np.uint8)) > 0
        out[e] = (0, 255, 0)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("camera", choices=["overhead", "wrist"])
    ap.add_argument("--king", default="e2", help="the square you put the king on (it is drawn there)")
    ap.add_argument("--sim", action="store_true", help="no robot: the 'live' view is the sim with a moved board")
    ap.add_argument("--board-offset", default="0,0,0", help="--sim only: dx mm, dy mm, yaw deg of the board")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--id", default="follower")
    ap.add_argument("--overhead", default="0")
    ap.add_argument("--wrist", default="2")
    ap.add_argument("--no-move", action="store_true", help="real: do not move the arm to READY first")
    ap.add_argument("--save", default=None, help="write one overlay PNG and exit (no window)")
    a = ap.parse_args()

    robot = None
    if a.sim:
        dx, dy, yaw = (float(v) for v in a.board_offset.split(","))
        pose = board_pose_file(Path(tempfile.mkdtemp()) / "board.json", dx, dy, yaw)
        live_robot = SimRobot(cam_w=1280, cam_h=720, king=a.king, board_pose=pose)

        def grab():
            return live_robot.observe()[0][a.camera]
    else:
        from robots import RealRobot

        robot = RealRobot(a.port, a.id, a.overhead, a.wrist)
        robot.connect()
        if not a.no_move:
            input("The arm will move slowly to READY. Clear the table around it, then press Enter.")
            robot.go_ready()

        def grab():
            return robot.observe()[0][a.camera]

    first = grab()
    h, w = first.shape[:2]
    ref = SimRobot(cam_w=w, cam_h=h, king=a.king).observe()[0][a.camera]
    state = {"mode": 3, "edges": True, "quit": False, "n": 0}
    if a.save:
        cv2.imwrite(a.save, cv2.cvtColor(overlay(first, ref, 3, True), cv2.COLOR_RGB2BGR))
        print("wrote", a.save)
        return

    import matplotlib

    matplotlib.use("TkAgg")
    import matplotlib.pyplot as plt

    def on_key(ev):
        if ev.key in ("1", "2", "3"):
            state["mode"] = int(ev.key)
        elif ev.key == "e":
            state["edges"] = not state["edges"]
        elif ev.key == "s":
            state["n"] += 1
            p = f"check_{a.camera}_{state['n']}.png"
            cv2.imwrite(p, cv2.cvtColor(overlay(grab(), ref, state["mode"], state["edges"]), cv2.COLOR_RGB2BGR))
            print("saved", p)
        elif ev.key in ("q", "escape"):
            state["quit"] = True

    fig, ax = plt.subplots(figsize=(13, 7.5))
    fig.canvas.mpl_connect("key_press_event", on_key)
    im = ax.imshow(overlay(first, ref, 3, True))
    ax.set_axis_off()
    try:
        while not state["quit"] and plt.fignum_exists(fig.number):
            im.set_data(overlay(grab(), ref, state["mode"], state["edges"]))
            ax.set_title(f"{a.camera}: green = where the sim has the edges   [1] live [2] sim [3] blend "
                         f"[e] edges [s] save [q] quit")
            plt.pause(0.05)
    finally:
        if robot is not None:
            robot.close()


if __name__ == "__main__":
    main()
