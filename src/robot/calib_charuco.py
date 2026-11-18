"""Camera intrinsics + lens distortion from ChArUco photos.

Print the board:  python calib_charuco.py make_pdf --out calib/charuco_7x5_30mm_letter.pdf
                  (print at 100% / "actual size", check the 100 mm ruler, measure one square)
Take 15-25 photos with each camera: board tilted at different angles, covering the corners of the frame.
Calibrate:        python calib_charuco.py calibrate "photos/overhead/*.jpg" --square_mm 30 --out overhead.json
Undistort before board detection and the table calibration if RMS distortion is noticeable (wide USB cams).
"""

import argparse
import glob
import json
from pathlib import Path

import cv2
import numpy as np

DICT = cv2.aruco.DICT_5X5_100
SQX, SQY = 7, 5  # squares
MARKER_FRAC = 0.75  # marker size / square size


def make_board(square_mm=30.0):
    d = cv2.aruco.getPredefinedDictionary(DICT)
    return cv2.aruco.CharucoBoard((SQX, SQY), square_mm, square_mm * MARKER_FRAC, d)


def detect(img, board):
    gray = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    det = cv2.aruco.CharucoDetector(board)
    ch_corners, ch_ids, _, _ = det.detectBoard(gray)
    return ch_corners, ch_ids


def calibrate(images, board, min_corners=8):
    objs, imgs, size, used = [], [], None, []
    for path_or_img in images:
        img = cv2.imread(path_or_img) if isinstance(path_or_img, str) else path_or_img
        size = img.shape[1::-1]
        c, ids = detect(img, board)
        if ids is None or len(ids) < min_corners:
            continue
        o, i = board.matchImagePoints(c, ids)
        objs.append(o)
        imgs.append(i)
        used.append(path_or_img if isinstance(path_or_img, str) else len(used))
    if len(objs) < 5:
        raise RuntimeError(f"only {len(objs)} usable images; need >= 5 (aim for 15+)")
    rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(objs, imgs, size, None, None)
    return {
        "rms_px": float(rms),
        "K": K.tolist(),
        "dist": dist.ravel().tolist(),
        "image_size": list(size),
        "n_images": len(objs),
    }


def undistort(img, calib):
    K = np.array(calib["K"])
    d = np.array(calib["dist"])
    return cv2.undistort(img, K, d)


def kripner_json(res, camera, model="InnoMaker U20CAM-1080P (B0CNCSFQC1)"):
    """The intrinsics in Kripner's format (camera/camera_intrinsics_<camera>.json), which his Undistorter and
    our robot code read. Also keeps our K/dist keys."""
    K = np.array(res["K"])
    w, h = res["image_size"]
    return {
        "model": model, "camera": camera, "image_size": [int(w), int(h)], "views_used": res["n_images"],
        "rms_reproj_px": res["rms_px"], "fx": K[0, 0], "fy": K[1, 1], "cx": K[0, 2], "cy": K[1, 2],
        "dist_coeffs": list(res["dist"]),
        "fov_h_deg": float(np.degrees(2 * np.arctan(w / (2 * K[0, 0])))),
        "fov_v_deg": float(np.degrees(2 * np.arctan(h / (2 * K[1, 1])))),
        "K": res["K"], "dist": res["dist"],
    }


def capture(source, out_dir, width=1280, height=720, square_mm=30.0):
    """Live preview; SPACE saves a photo (only if the board is seen), Q quits. Aim for 15-25 photos: board
    near and far, tilted every way, and in every corner of the frame."""
    import matplotlib

    matplotlib.use("TkAgg")
    import matplotlib.pyplot as plt

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    src = int(source) if str(source).isdigit() else source
    cap = cv2.VideoCapture(src)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    board = make_board(square_mm)
    state = {"save": False, "quit": False, "n": len(list(out_dir.glob("*.jpg")))}

    def on_key(ev):
        state["save"] |= ev.key == " "
        state["quit"] |= ev.key in ("q", "escape")

    fig, ax = plt.subplots(figsize=(12, 7))
    fig.canvas.mpl_connect("key_press_event", on_key)
    im = None
    while not state["quit"] and plt.fignum_exists(fig.number):
        ok, frame = cap.read()
        if not ok:
            raise SystemExit(f"no frames from camera {source}: check the index (ls /dev/video*)")
        c, ids = detect(frame, board)
        n = 0 if ids is None else len(ids)
        shown = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        if n:
            cv2.aruco.drawDetectedCornersCharuco(shown, c, ids, (0, 255, 0))
        if state["save"]:
            state["save"] = False
            if n >= 8:
                state["n"] += 1
                cv2.imwrite(str(out_dir / f"{state['n']:03d}.jpg"), frame)
        title = (f"{frame.shape[1]}x{frame.shape[0]}  corners seen: {n}/24  saved: {state['n']}   "
                 f"[SPACE] save  [Q] quit")
        if im is None:
            im = ax.imshow(shown)
            ax.set_axis_off()
        else:
            im.set_data(shown)
        ax.set_title(title)
        plt.pause(0.03)
    cap.release()
    plt.close(fig)
    print(f"{state['n']} photos in {out_dir}")


PAPER_MM = {"letter": (279.4, 215.9), "a4": (297.0, 210.0)}  # landscape


def make_pdf(out, square_mm=30.0, paper="letter", px_per_mm=20):
    """The board at exact physical size on one landscape page, with a 100 mm ruler to check the scale."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    pw, ph = PAPER_MM[paper]
    bw, bh = SQX * square_mm, SQY * square_mm
    img = make_board(square_mm).generateImage((int(bw * px_per_mm), int(bh * px_per_mm)), marginSize=0)
    fig = plt.figure(figsize=(pw / 25.4, ph / 25.4))
    x0, y0 = (pw - bw) / 2, (ph - bh) / 2 + 8  # board origin (mm from bottom-left), raised for the ruler

    def axes_mm(x, y, w, h):
        ax = fig.add_axes([x / pw, y / ph, w / pw, h / ph])
        ax.set_axis_off()
        return ax

    axes_mm(x0, y0, bw, bh).imshow(img, cmap="gray", vmin=0, vmax=255, interpolation="nearest", aspect="auto")
    page = axes_mm(0, 0, pw, ph)  # mm coordinates over the whole page, for the ruler and text
    page.set_xlim(0, pw)
    page.set_ylim(0, ph)
    rx, ry = x0, y0 - 12
    page.plot([rx, rx + 100], [ry, ry], color="k", lw=0.6)
    for mm in range(101):
        tick = 4 if mm % 10 == 0 else 2.5 if mm % 5 == 0 else 1.5
        page.plot([rx + mm, rx + mm], [ry, ry + tick], color="k", lw=0.4)
        if mm % 10 == 0:
            page.text(rx + mm, ry - 1.5, str(mm), ha="center", va="top", fontsize=6)
    page.text(rx + 104, ry, "100 mm ruler", va="center", fontsize=7)
    page.text(pw / 2, ph - 10, f"ChArUco {SQX}x{SQY}, DICT_5X5_100, {square_mm:g} mm squares, "
              f"markers {square_mm * MARKER_FRAC:g} mm", ha="center", fontsize=9, weight="bold")
    page.text(pw / 2, ph - 16, "Print at 100% (\"actual size\", no fit-to-page). Check the ruler reads 100 mm, "
              "measure one square, and pass that to --square_mm.", ha="center", fontsize=7.5)
    page.text(pw / 2, ph - 21, "Tape it flat to something rigid (cardboard, a clipboard): a warped board "
              "gives a wrong calibration.", ha="center", fontsize=7.5)
    fig.savefig(out)
    plt.close(fig)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    m = sub.add_parser("make_board")
    m.add_argument("--out", default="charuco.png")
    p = sub.add_parser("make_pdf")
    p.add_argument("--out", default="charuco_7x5_30mm_letter.pdf")
    p.add_argument("--square_mm", type=float, default=30.0)
    p.add_argument("--paper", choices=sorted(PAPER_MM), default="letter")
    c = sub.add_parser("calibrate")
    c.add_argument("glob")
    c.add_argument("--square_mm", type=float, required=True)
    c.add_argument("--out", default="camera.json")
    c.add_argument("--camera", choices=["overhead", "wrist"], default=None,
                   help="write Kripner's intrinsics format for this camera (what the robot code reads)")
    k = sub.add_parser("capture")
    k.add_argument("--source", default="0", help="camera index or /dev/videoN")
    k.add_argument("--out", required=True, help="folder for the photos, e.g. calib/photos/overhead")
    k.add_argument("--square_mm", type=float, default=30.0)
    a = ap.parse_args()
    if a.cmd == "make_board":
        b = make_board()
        img = b.generateImage((SQX * 300, SQY * 300), marginSize=60)
        cv2.imwrite(a.out, img)
        print("wrote", a.out, "- print at 100% scale and measure one square")
    elif a.cmd == "make_pdf":
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        make_pdf(a.out, a.square_mm, a.paper)
        print("wrote", a.out, "- print at 100% (actual size), check the 100 mm ruler")
    elif a.cmd == "capture":
        capture(a.source, a.out, square_mm=a.square_mm)
    else:
        res = calibrate(sorted(glob.glob(a.glob)), make_board(a.square_mm))
        out = kripner_json(res, a.camera) if a.camera else res
        Path(a.out).parent.mkdir(parents=True, exist_ok=True)
        Path(a.out).write_text(json.dumps(out, indent=1))
        print(f"RMS reprojection {res['rms_px']:.3f}px from {res['n_images']} images -> {a.out}")
        if res["rms_px"] > 1.0:
            print("  RMS above 1 px: retake blurry photos, keep the board flat, check --square_mm")
