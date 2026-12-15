"""The lattice our finder builds in saved wrist frames, drawn with its indices; PnP of the lattice alone.  lat_dbg.py CLOSED_LOOP_DIR OUT.jpg IMG..."""
import json
import sys

sys.path.insert(0, sys.argv[1])
import cv2  # noqa: E402
import numpy as np  # noqa: E402
from perceive import Perception  # noqa: E402

K = np.array(json.load(open("calib/camera_intrinsics_wrist.json"))["K"], float)
d = json.load(open("calib/camera_intrinsics_wrist.json"))
print("intrinsics file keys:", sorted(d), "| K", np.round(K, 1).tolist(), "| dist", np.round(np.ravel(d.get("dist", [])), 3).tolist()[:8])
sys.path.insert(0, "ik_chess")
from real import paths  # noqa: E402,F401
from real.cameras import Undistort  # noqa: E402
newK = np.asarray(Undistort("calib/camera_intrinsics_wrist.json").newK, float)
print("newK (the undistorted frames):", np.round(newK, 1).tolist())
sq = json.load(open("calib/board_model_long.json"))["square_mm"] / 1000
per = Perception("weights/board-corners-v1/board_corners_v1.pt", "weights/piecepose-v1/pose_v1_mix.pt", newK, sq, dev="cpu", yolo_base="yolo11s-pose.yaml")
tiles = []
for f in sys.argv[3:]:
    img = cv2.imread(f)
    half, det, lat = per.corners(img)
    v = img.copy()
    for q in np.asarray(det, float)[:, :2] * 2:
        cv2.circle(v, (int(q[0]), int(q[1])), 9, (0, 0, 255), 2, cv2.LINE_AA)
    line = f"{f.split('/')[-1]}: {len(det)} corners"
    if lat.get("ok"):
        ij, pts = np.asarray(lat["ij"], float), np.asarray(lat["pts"], float) * 2
        for (i, j), q in zip(ij, pts):
            cv2.circle(v, (int(q[0]), int(q[1])), 5, (0, 255, 0), -1, cv2.LINE_AA)
            cv2.putText(v, f"{int(i)},{int(j)}", (int(q[0]) + 7, int(q[1]) - 7), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA)
        obj = np.c_[ij * sq, np.zeros(len(ij))]
        line += f", lattice {len(ij)} (H fit rms {lat.get('rms', float('nan')):.2f} px half-size), i {int(ij[:, 0].min())}..{int(ij[:, 0].max())}, j {int(ij[:, 1].min())}..{int(ij[:, 1].max())}"
        for name, KK in (("newK", newK), ("K", K)):
            _, rvs, tvs, errs = cv2.solvePnPGeneric(obj, pts, KK, None, flags=cv2.SOLVEPNP_IPPE)
            R = cv2.Rodrigues(rvs[0])[0]
            pr = cv2.projectPoints(obj, rvs[0], tvs[0], KK, None)[0].reshape(-1, 2)
            e = np.linalg.norm(pr - pts, axis=1)
            line += f" | PnP {name}: rms {float(np.ravel(errs)[0]):.2f} px, worst {e.max():.1f} px, height {abs((-R.T @ tvs[0].ravel())[2]) * 1000:.0f} mm"
        Hh, _ = cv2.findHomography(ij, pts, 0)
        e = np.linalg.norm(cv2.perspectiveTransform(ij.reshape(-1, 1, 2), Hh).reshape(-1, 2) - pts, axis=1)
        line += f" | plain homography: rms {np.sqrt((e ** 2).mean()):.2f} px, worst {e.max():.1f} px"
    else:
        line += f", no lattice ({lat.get('why', 'too few')})"
    print(line)
    cv2.putText(v, f.split("/")[-1][12:20], (14, 44), cv2.FONT_HERSHEY_SIMPLEX, 1.3, (255, 0, 255), 3)
    tiles.append(cv2.resize(v, (960, 540)))
cv2.imwrite(sys.argv[2], np.vstack(tiles), [cv2.IMWRITE_JPEG_QUALITY, 80])
