"""Snapshot the fixed cameras, detect the flat ChArUco, solve each camera's pose in the SHEET frame, and check the two
views agree (triangulate the shared corners with both poses: their distance to the true sheet points = the stereo check).
usage: python charuco_pose.py OUTDIR [square_mm]
Sheet frame: origin at ChArUco inner corner 0, x along the board's columns, y along rows, z = sheet normal (OpenCV board frame)."""
import sys, os, json
import cv2, numpy as np
sys.path.insert(0, os.path.expanduser("~/Desktop/chess/chess-bot/src/robot"))
import calib_charuco as cc

CAL = os.path.expanduser("~/Desktop/chess/chess-bot/calib")
CAMS = {
    "overhead": ("/dev/v4l/by-id/usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0", f"{CAL}/camera_intrinsics_overhead.json"),
    "side": ("/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB2.0_CAM1_USB2.0_CAM1-video-index0", f"{CAL}/camera_intrinsics_side.json"),
}
out = sys.argv[1]; os.makedirs(out, exist_ok=True)
sq = float(sys.argv[2]) if len(sys.argv) > 2 else 28.43
board = cc.make_board(sq)


def grab(dev, n=8):
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    for _ in range(15): cap.read()
    fr = []
    for _ in range(n):
        ok, f = cap.read(); fr.append(f.astype(np.float32))
    cap.release()
    return np.mean(fr, 0).round().astype(np.uint8)          # average a few frames: less sensor noise


res = {}
for name, (dev, ip) in CAMS.items():
    j = json.load(open(ip))
    K = np.array([[j["fx"], 0, j["cx"]], [0, j["fy"], j["cy"]], [0, 0, 1.0]]); d = np.array(j["dist_coeffs"])
    img = grab(dev)
    cv2.imwrite(f"{out}/{name}.jpg", img)
    c, ids = cc.detect(img, board)
    n = 0 if ids is None else len(ids)
    if n < 12:                                   # small / oblique view: detect on a 3x upscale, tuned parameters
        sc = 3
        big = cv2.resize(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), None, fx=sc, fy=sc, interpolation=cv2.INTER_CUBIC)
        pr = cv2.aruco.DetectorParameters(); pr.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        pr.adaptiveThreshWinSizeMax = 53; pr.minMarkerPerimeterRate = 0.005
        cpar = cv2.aruco.CharucoParameters(); cpar.minMarkers = 1
        c2, ids2, _, _ = cv2.aruco.CharucoDetector(board, cpar, pr).detectBoard(big)
        if ids2 is not None and len(ids2) > n:
            c, ids, n = (c2 + 0.5) / sc - 0.5, ids2, len(ids2)
            print(f"{name}: used the 3x upscaled detection")
    if n < 6:
        print(f"{name}: only {n} corners: sheet not visible enough"); res[name] = None; continue
    o, i = board.matchImagePoints(c, ids)
    ok, rv, tv = cv2.solvePnP(o, i, K, d, flags=cv2.SOLVEPNP_IPPE)
    rv, tv = cv2.solvePnPRefineLM(o, i, K, d, rv, tv)
    pr, _ = cv2.projectPoints(o, rv, tv, K, d)
    rms = float(np.sqrt(((pr - i) ** 2).sum(-1).mean()))
    R, _ = cv2.Rodrigues(rv)
    cam_in_sheet = (-R.T @ tv).ravel()
    elev = float(np.degrees(np.arcsin(abs(cam_in_sheet[2]) / np.linalg.norm(cam_in_sheet - o.reshape(-1, 3).mean(0)))))
    res[name] = dict(K=K, d=d, R=R, t=tv.ravel(), ids=ids.ravel(), px=i.reshape(-1, 2), obj=o.reshape(-1, 3), rms=rms)
    vis = img.copy(); cv2.aruco.drawDetectedCornersCharuco(vis, c, ids, (0, 255, 0))
    cv2.drawFrameAxes(vis, K, d, rv, tv, 3 * sq)
    cv2.imwrite(f"{out}/{name}_axes.jpg", vis)
    print(f"{name}: {n}/24 corners, reprojection {rms:.2f} px, camera at {np.round(cam_in_sheet,1).tolist()} mm in the sheet frame,"
          f" {np.linalg.norm(cam_in_sheet):.0f} mm away, ~{elev:.0f} deg above the sheet")

a, b = res.get("overhead"), res.get("side")
if a and b:
    common = sorted(set(a["ids"]) & set(b["ids"]))
    ia = [list(a["ids"]).index(k) for k in common]; ib = [list(b["ids"]).index(k) for k in common]
    P = []
    for r in (a, b):
        P.append(r["K"] @ np.hstack([r["R"], r["t"][:, None]]))
    ua = cv2.undistortPoints(a["px"][ia][:, None], a["K"], a["d"], P=a["K"]).reshape(-1, 2)
    ub = cv2.undistortPoints(b["px"][ib][:, None], b["K"], b["d"], P=b["K"]).reshape(-1, 2)
    X = cv2.triangulatePoints(P[0], P[1], ua.T, ub.T); X = (X[:3] / X[3]).T
    err = np.linalg.norm(X - a["obj"][ia], axis=1)
    print(f"stereo check on {len(common)} shared corners: triangulated vs true sheet points, median {np.median(err):.2f} mm, max {err.max():.2f} mm")
    Rab = b["R"] @ a["R"].T
    base = np.linalg.norm((-a["R"].T @ a["t"]) - (-b["R"].T @ b["t"]))
    print(f"camera baseline {base:.0f} mm, angle between views {np.degrees(np.arccos((np.trace(Rab) - 1) / 2)):.0f} deg")
    json.dump({k: dict(R=v["R"].tolist(), t_mm=v["t"].tolist(), rms_px=v["rms"], n=len(v["ids"])) for k, v in res.items() if v},
              open(f"{out}/poses_sheet.json", "w"), indent=1)
