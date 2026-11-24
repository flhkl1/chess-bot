"""Measure the chessboard from the two fixed cameras -> calib/board_model.json (ik-real worktree).

1. Grab C920 + side camera (8 frames averaged), undistort with each camera's intrinsics.
2. Find the 8x8 grid in each view (chess-bot main: src/board/detect.py) -> outer corners in undistorted pixels.
3. Label the corners a1,h1,h8,a8 from robot-frame geometry for robot_color=black (rank 8 nearest the arm; h-file on the
   arm's left = -x): back-project the C920 corners onto a plane near the board height, then match the side view's
   corners to them by projection.
4. Two-view fit (board_geometry.fit_board): square size, top-surface height, centre, yaw.
5. Overlay of the fitted 9x9 lattice on both raw images for a visual check.
usage: python measure_board.py OUTDIR [--save]"""
import json, os, sys
from pathlib import Path
import cv2, numpy as np

IK = Path.home() / "Desktop/chess/chess-bot-ik-real"
sys.path.insert(0, str(IK / "src/robot"))
sys.path.insert(0, str(Path.home() / "Desktop/chess/chess-bot/src/board"))
from board_geometry import Camera, fit_board  # noqa: E402
import detect as bd  # noqa: E402

out = Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
save = "--save" in sys.argv
DEV = {"overhead": "/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0",
       "diagonal": "/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB2.0_CAM1_USB2.0_CAM1-video-index0"}
cams = {c["name"]: Camera.from_dict(c) for c in json.load(open(IK / "calib/extrinsics_overhead.json"))}


def grab(dev, n=8):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    for _ in range(15): cap.read()
    fr = [cap.read()[1].astype(np.float32) for _ in range(n)]
    cap.release()
    return np.mean(fr, 0).round().astype(np.uint8)


raw, und, ucams, det = {}, {}, {}, {}
for name in ("overhead", "diagonal"):
    c = cams[name]
    img = cv2.imread(str(out / f"{name}.jpg")) if (out / f"{name}.jpg").exists() and "--reuse" in sys.argv else grab(DEV[name])
    cv2.imwrite(str(out / f"{name}.jpg"), img)
    raw[name] = img
    und[name] = cv2.undistort(img, c.K, c.dist)
    ucams[name] = Camera(name, c.K, np.zeros(5), c.T_rc, c.sigma_px)
    r = bd.detect(und[name])
    det[name] = r
    print(f"{name}: board found {r.get('ok')} score {r.get('score')} method {r.get('method')}")


def ray_plane(cam, uv, z):
    d = cam.rays(uv); o = cam.center
    s = (z - o[2]) / d[:, 2]
    return o + d * s[:, None]


Z0 = -15.0       # rough board-top height (the ChArUco on its cutting board on top of the board was at z ~ 0)
if not det["overhead"].get("ok"):
    sys.exit("the C920 did not find the board; nothing fitted")
P = ray_plane(ucams["overhead"], np.asarray(det["overhead"]["corners"], float), Z0)
# label by geometry: a1 = far (+y) & +x, h1 = far & -x, h8 = near (-y) & -x, a8 = near & +x
cen = P.mean(0)
lab = {}
for p in P:
    far, right = p[1] > cen[1], p[0] > cen[0]
    lab[{(True, True): "a1", (True, False): "h1", (False, False): "h8", (False, True): "a8"}[(far, right)]] = p
if len(lab) != 4:
    sys.exit(f"could not label the corners from geometry: {np.round(P, 0).tolist()}")
order = ["a1", "h1", "h8", "a8"]
Pr = np.array([lab[k] for k in order])
uv_over = np.array([ucams["overhead"].project(Pr[i:i + 1], distort=False)[0] for i in range(4)])
views = [(ucams["overhead"], uv_over)]
if det["diagonal"].get("ok"):
    cs = np.asarray(det["diagonal"]["corners"], float)
    pred = ucams["diagonal"].project(Pr, distort=False)
    D = np.linalg.norm(pred[:, None] - cs[None], axis=2)
    idx = D.argmin(1)
    if len(set(idx)) == 4:
        views.append((ucams["diagonal"], cs[idx]))
        print("side view corner match distances (px):", np.round(D[range(4), idx], 1).tolist())
    else:
        print("side view corners could not be matched one-to-one; using the C920 alone")
m = fit_board(views, z_prior_mm=Z0, fit_tilt=len(views) == 2)
print(f"{m.method}: square {m.square_mm:.2f} +- {m.square_sigma_mm:.2f} mm, top surface z {m.top_surface_z_mm:.1f} mm,"
      f" yaw {m.yaw_deg:.2f} deg, centre {np.round(m.center_mm, 1).tolist()}, reprojection {m.reproj_rms_px}")
C = {k: np.asarray(v) for k, v in m.corners_mm.items()}
print("corners (robot mm):", {k: np.round(v, 1).tolist() for k, v in C.items()})
print("rank 8 nearer the arm than rank 1:", np.linalg.norm(C['h8'][:2] - [0, 38.8]) < np.linalg.norm(C['h1'][:2] - [0, 38.8]))
# overlay: fitted lattice in both raw images
a1, f_, r_ = C["a1"], (C["h1"] - C["a1"]) / 8, (C["a8"] - C["a1"]) / 8
L = np.array([a1 + i * f_ + j * r_ for j in range(9) for i in range(9)])
for name, img in raw.items():
    vis = img.copy()
    px = cams[name].project(L)
    for p in px:
        cv2.circle(vis, tuple(int(v) for v in p), 3, (0, 0, 255), -1)
    for k, v in C.items():
        q = cams[name].project(v[None])[0]
        cv2.putText(vis, k, (int(q[0]) + 6, int(q[1]) - 6), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5)
        cv2.putText(vis, k, (int(q[0]) + 6, int(q[1]) - 6), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
    cv2.imwrite(str(out / f"{name}_overlay.jpg"), vis)
if save:
    m.save(str(IK / "calib/board_model.json"))
    print("saved", IK / "calib/board_model.json")
