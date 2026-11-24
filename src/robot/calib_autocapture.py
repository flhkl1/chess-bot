"""Hands-free ChArUco capture + calibration: move the board around, frames save themselves.

A frame is kept when the board is seen with enough corners, the image is sharp, the board has held still
for a moment, and its position/size/tilt differ from every frame kept so far. A 3x3 coverage grid shows
which parts of the image still need a view. At --n frames it calibrates (calib_charuco.calibrate) and
writes the intrinsics in Kripner's format (calib_charuco.kripner_json).

  python src/robot/calib_autocapture.py --camera overhead \
      --source /dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0 --square_mm 30
  python src/robot/calib_autocapture.py --camera wrist \
      --source /dev/v4l/by-id/usb-Global_Shutter_Camera_Global_Shutter_Camera_01.00.00-video-index0 --square_mm 30

Photos go to calib/photos/<camera>/, intrinsics to calib/camera_intrinsics_<camera>.json (written by this
script; --out to change). Recalibrate from saved photos only: calib_charuco.py calibrate.
"""

import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
import calib_charuco as cc

ROOT = Path(__file__).resolve().parents[2]
ROWS, COLS = ["top", "mid", "bottom"], ["left", "centre", "right"]


def features(corners, size):
    """Where the board is, how big, and how it's tilted: (cx, cy, scale, angle, aspect), all ~0-1."""
    p = corners.reshape(-1, 2)
    w, h = size
    hull = cv2.convexHull(p.astype(np.float32))
    (rx, ry), (rw, rh), ang = cv2.minAreaRect(hull)
    scale = np.sqrt(cv2.contourArea(hull) / (w * h))
    aspect = min(rw, rh) / max(rw, rh, 1e-6)
    return np.array([rx / w, ry / h, scale, (ang % 90) / 90, aspect])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", required=True, help="name: overhead, wrist, side")
    ap.add_argument("--source", required=True, help="/dev/videoN, a /dev/v4l/by-id path, or an index")
    ap.add_argument("--square_mm", type=float, required=True, help="measured square size of YOUR print")
    ap.add_argument("--n", type=int, default=25, help="frames to keep")
    ap.add_argument("--min_corners", type=int, default=12, help="of 24 inner corners")
    ap.add_argument("--novelty", type=float, default=0.08, help="min feature distance to kept frames")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--model", default=None, help="camera model string for the JSON")
    ap.add_argument("--out", default=None)
    ap.add_argument("--no_window", action="store_true")
    ap.add_argument("--max_per_cell", type=int, default=0, help="keep at most this many views per 3x3 cell (0 = no cap)")
    a = ap.parse_args()

    photos = ROOT / "calib" / "photos" / a.camera
    photos.mkdir(parents=True, exist_ok=True)
    out = Path(a.out) if a.out else ROOT / "calib" / f"camera_intrinsics_{a.camera}.json"
    src = int(a.source) if a.source.isdigit() else os.path.realpath(a.source)
    cap = cv2.VideoCapture(src, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
    if not cap.isOpened():
        raise SystemExit(f"cannot open {a.source} (another program using it?)")
    board = cc.make_board(a.square_mm)
    window = not a.no_window and bool(os.environ.get("DISPLAY"))
    kept, feats, cover = [], [], np.zeros((3, 3), int)
    last_f, still_since, last_preview = None, 0.0, 0.0
    preview = photos.parent / f"preview_{a.camera}.jpg"
    print(f"[{a.camera}] move the board slowly; hold still ~0.5 s per pose. Keeping {a.n} views.", flush=True)
    while len(kept) < a.n:
        ok, frame = cap.read()
        if not ok:
            raise SystemExit("no frames")
        size = frame.shape[1::-1]
        c, ids = cc.detect(frame, board)
        n = 0 if ids is None else len(ids)
        msg = f"corners {n:2d}/24"
        if n >= a.min_corners:
            f = features(c, size)
            if last_f is None or np.abs(f[:3] - last_f[:3]).max() > 0.01:  # moved: restart the hold timer
                still_since = time.time()
            last_f = f
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            sharp = cv2.Laplacian(gray, cv2.CV_64F).var()
            dist = min((np.abs(f - g).sum() for g in feats), default=9.0)
            held = time.time() - still_since > 0.5
            msg += f"  new-ness {min(dist, 9):.2f}  sharp {sharp:.0f}"
            cell_full = a.max_per_cell and cover[min(int(f[1] * 3), 2), min(int(f[0] * 3), 2)] >= a.max_per_cell
            if cell_full:
                msg += "  (this area is full: move elsewhere)"
            if held and dist > a.novelty and sharp > 40 and not cell_full:
                kept.append(frame.copy())
                feats.append(f)
                cover[min(int(f[1] * 3), 2), min(int(f[0] * 3), 2)] += 1
                cv2.imwrite(str(photos / f"{len(kept):03d}.jpg"), frame)
                empty = [f"{ROWS[r]}-{COLS[col]}" for r in range(3) for col in range(3) if cover[r, col] == 0]
                print(
                    f"  kept {len(kept):2d}/{a.n}  (scale {f[2]:.2f}, tilt-aspect {f[4]:.2f})"
                    f"  still empty: {', '.join(empty) or 'none'}",
                    flush=True,
                )
        else:
            last_f = None
        now = time.time()
        if window or now - last_preview > 0.5:
            last_preview = now
            shown = frame.copy()
            if n:
                cv2.aruco.drawDetectedCornersCharuco(shown, c, ids, (0, 255, 0))
            for r in range(3):
                for col in range(3):
                    x0, y0 = col * size[0] // 3, r * size[1] // 3
                    color = (0, 200, 0) if cover[r, col] else (0, 0, 255)
                    cv2.rectangle(
                        shown, (x0 + 4, y0 + 4), (x0 + size[0] // 3 - 4, y0 + size[1] // 3 - 4), color, 1
                    )
            cv2.putText(
                shown,
                f"{a.camera}  kept {len(kept)}/{a.n}  {msg}",
                (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.0,
                (0, 255, 255),
                2,
            )
            small = cv2.resize(shown, (960, 540))
            cv2.imwrite(str(preview), small)
            if window:
                try:
                    cv2.imshow(f"calib {a.camera}", small)
                    if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                        break
                except cv2.error:  # headless OpenCV build: the preview file still updates
                    window = False
                    print(f"  (no OpenCV window support; live preview image: {preview})", flush=True)
    cap.release()
    if window:
        cv2.destroyAllWindows()

    paths = sorted(str(p) for p in photos.glob("*.jpg"))
    res = cc.calibrate(paths, board)
    model = a.model or a.camera
    j = cc.kripner_json(res, a.camera, model=model)
    j["square_mm"] = a.square_mm
    j["photos"] = str(photos.relative_to(ROOT))
    out.write_text(json.dumps(j, indent=2))
    print(
        f"\nRMS reprojection {res['rms_px']:.3f} px from {res['n_images']} views"
        f"  fx {j['fx']:.1f} fy {j['fy']:.1f} cx {j['cx']:.1f} cy {j['cy']:.1f}"
        f"  dist {np.round(j['dist_coeffs'], 4).tolist()}  FOV {j['fov_h_deg']:.1f} x {j['fov_v_deg']:.1f} deg"
        f"\nwrote {out}",
        flush=True,
    )


if __name__ == "__main__":
    main()
