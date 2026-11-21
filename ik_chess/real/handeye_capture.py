"""Hands-free wrist-camera hand-eye capture (headless OpenCV: no window, the preview goes to a JPEG for a browser).

The ChArUco sheet lies FIXED on the board (taped down: it must not move at all). The arm goes limp; you MOVE THE ARM
so the wrist camera sees the sheet and keep it still for about a second: the view is saved by itself when
  * at least MIN_CORNERS ChArUco corners are detected,
  * the joints have not moved more than 0.3 deg for HOLD_S seconds,
  * the camera pose (PnP on the sheet) is NEW: > 25 mm or > 8 deg from every saved view,
  * AND the ARM moved: some joint differs by > MIN_JOINT_DEG from every saved view. (2026-11-21, first try: the
    sheet was carried around in front of a still arm; 25 views, identical joints, useless for hand-eye.)
The preview shows the corners, the count and what is still missing (heights, tilts, wrist rolls). Before the arm goes
limp both fixed cameras photograph the sheet (fixed/overhead.jpg, fixed/diagonal.jpg) for the fixed-camera <-> robot
fit. 'q' + Enter finishes; the arm stays LIMP at the end: put it back on its rest by hand.

  python ik_chess/real/handeye_capture.py [--out calib/wrist_handeye_samples] [--n 25]
"""
import argparse
import json
import select
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real import paths  # noqa: E402,F401
from real.config import Config  # noqa: E402

MIN_CORNERS = 12
HOLD_S = 0.8
MIN_JOINT_DEG = 4.0
SQUARE_MM = 28.43        # our printed sheet: 199 mm over 7 squares (not the nominal 30)
PREVIEW = Path.home() / "Desktop/chess/chess-bot/calib/photos/preview_wrist.jpg"   # live.html?cam=wrist (port 8765)


def say(text):
    import subprocess
    try:
        subprocess.Popen(["spd-say", "-r", "20", text], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError:
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--out", default="calib/wrist_handeye_samples")
    ap.add_argument("--n", type=int, default=25)
    ap.add_argument("--square_mm", type=float, default=SQUARE_MM)
    ap.add_argument("--preview", default=str(PREVIEW))
    a = ap.parse_args()
    cfg = Config.load(a.config)
    out = Path(a.out)
    if out.exists() and any(out.iterdir()):                 # keep an earlier capture, never mix two
        old = out.with_name(out.name + time.strftime("_old_%H%M%S"))
        out.rename(old)
        print(f"earlier capture moved to {old}")
    out.mkdir(parents=True, exist_ok=True)
    from calib_charuco import detect, make_board
    board = make_board(a.square_mm)

    print("The ChArUco sheet must lie flat and FIXED (taped down) for the whole capture. MOVE THE ARM, never the sheet.")
    print("The arm goes LIMP (torque off). Hold it before you confirm.")
    if input("Type 'FREE DRIVE' to continue: ").strip() != "FREE DRIVE":
        sys.exit("not confirmed; nothing changed")
    from real.find_pieces import grab
    print("photographing the sheet with both fixed cameras ...")
    grab(cfg, out / "fixed")

    from real.driver import LeRobotDriver, Units
    from real.cameras import CvCamera, Undistort
    drv = LeRobotDriver(cfg, Units.from_config(cfg))
    drv.connect()
    drv.torque_off()
    und = Undistort(Path(cfg.intrinsics_dir) / "camera_intrinsics_wrist.json")
    cam = CvCamera(cfg.cam_wrist, cfg.cam_size, undistort=und)
    K, D0 = und.newK, np.zeros(5)
    say("free drive")
    print(f"LIMP. Move the ARM (not the sheet) so the wrist camera sees the sheet, keep still ~1 s; views save themselves.\n"
          f"Preview: http://127.0.0.1:8765/live.html?cam=wrist   |   'q' + Enter = finish ({a.n} views max)\n"
          "Vary: height (low ~10 cm to high ~25 cm above the sheet), tilt (straight down to ~45 deg), wrist ROLL\n"
          "(turn the gripper +-45 deg), base rotation left/right, and position (all four sides of the sheet).")
    samples, poses = [], []
    hist = []                                   # (t, q5)
    last_prev = 0.0
    try:
        while len(samples) < a.n:
            if select.select([sys.stdin], [], [], 0)[0] and sys.stdin.readline().strip().lower() == "q":
                break
            try:
                q = drv.read_q()
            except Exception:          # noqa: BLE001  (a garbled packet: skip this tick)
                time.sleep(0.05)
                continue
            now = time.time()
            hist = [(t, x) for t, x in hist if now - t < HOLD_S + 0.3] + [(now, q[:5].copy())]
            span = np.degrees(np.ptp(np.array([x for t, x in hist if now - t <= HOLD_S]), axis=0)).max()
            still = now - hist[0][0] >= HOLD_S and span < 0.3
            img = cam.latest()
            bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            c, ids = detect(bgr, board)
            n = 0 if ids is None else len(ids)
            pose_txt, new, sheet_moved = "", False, False
            if n >= 6:
                obj, im = board.matchImagePoints(c, ids)
                ok, rv, tv = cv2.solvePnP(obj, im, K, D0)
                if ok:
                    R = cv2.Rodrigues(rv)[0]
                    cam_pos = (-R.T @ tv).ravel()                       # camera centre in sheet coordinates (mm)
                    tilt = np.degrees(np.arccos(abs(R[2, 2])))           # optical axis vs sheet normal
                    pose_txt = f"height {abs(cam_pos[2]):.0f} mm  tilt {tilt:.0f} deg"
                    new = all(np.linalg.norm(cam_pos - p) > 25 or
                              np.degrees(np.arccos(np.clip((np.trace(R @ Rp.T) - 1) / 2, -1, 1))) > 8
                              for p, Rp in poses)
                    arm_moved = all(np.degrees(np.abs(q[:5] - np.asarray(sm["q5"]))).max() > MIN_JOINT_DEG for sm in samples)
                    sheet_moved = new and not arm_moved
                    new = new and arm_moved
                    if n >= MIN_CORNERS and still and new:
                        name = f"view_{len(samples):02d}.png"
                        cv2.imwrite(str(out / name), bgr)
                        samples.append({"image": name, "q5": q[:5].tolist(), "corners": n,
                                        "cam_in_sheet_mm": cam_pos.round(1).tolist(), "tilt_deg": round(float(tilt), 1)})
                        poses.append((cam_pos, R))
                        (out / "samples.json").write_text(json.dumps(
                            {"samples": samples, "K": K.tolist(), "square_mm": a.square_mm,
                             "note": "frames are undistorted with newK; dist = 0"}, indent=1))
                        print(f"  saved {name}: {n} corners, {pose_txt}")
                        say(str(len(samples)))
            if now - last_prev > 0.25:
                vis = bgr.copy()
                if n:
                    cv2.aruco.drawDetectedCornersCharuco(vis, c, ids, (0, 255, 0))
                hs = [abs(s["cam_in_sheet_mm"][2]) for s in samples]
                ts = [s["tilt_deg"] for s in samples]
                state = ("SHEET MOVED? keep the sheet fixed, move the ARM" if n >= 6 and sheet_moved else
                         "SAVED - move the arm to a new pose" if not new and n >= MIN_CORNERS and still else
                         "hold still..." if n >= MIN_CORNERS and new else
                         f"need >= {MIN_CORNERS} corners" if n < MIN_CORNERS else "moving")
                lines = [f"saved {len(samples)}/{a.n}   corners {n}   {state}", pose_txt,
                         f"heights so far {min(hs):.0f}-{max(hs):.0f} mm, tilts {min(ts):.0f}-{max(ts):.0f} deg" if hs else ""]
                for i, s in enumerate(lines):
                    cv2.putText(vis, s, (20, 45 + 40 * i), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5)
                    cv2.putText(vis, s, (20, 45 + 40 * i), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
                tmp = str(Path(a.preview).with_suffix(".tmp.jpg"))
                cv2.imwrite(tmp, cv2.resize(vis, (960, 540)))
                Path(tmp).replace(a.preview)
                last_prev = now
            time.sleep(0.05)
    finally:
        cam.close()
        drv.close()                     # torque stays OFF
        print(f"{len(samples)} views in {out}. The arm is LIMP: put it back on its rest by hand.")
        say("done")


if __name__ == "__main__":
    main()
