"""Can the wrist camera measure HEIGHT over the board? The lattice alone (42 mm squares, no board model, no FK) gives the camera's pose
over the board plane, hence the TCP's height. Checked on (1) the main agent's probe frames (taken with the jaw tip ON the board) and
(2) hover looks, against FK over the touch-calibrated board; with the file's intrinsics and with intrinsics re-fitted on the looks.
ztest.py CLOSED_LOOP_DIR CHECK_JSON(looks read by `check --looks`, for T_cam_tcp and the FK poses) PROBE_DIR"""
import glob
import json
import os
import sys

sys.path.insert(0, sys.argv[1])
sys.path.insert(0, "ik_chess")
import cv2  # noqa: E402
import numpy as np  # noqa: E402
from perceive import Perception  # noqa: E402
from real import paths  # noqa: E402,F401
from real.cameras import Undistort  # noqa: E402

SQ = 0.042
newK = np.asarray(Undistort("calib/camera_intrinsics_wrist.json").newK, float)
per = Perception("weights/board-corners-v1/board_corners_v1.pt", "weights/piecepose-v1/pose_v1_mix.pt", newK, SQ, dev="cpu", yolo_base="yolo11s-pose.yaml")
chk = json.load(open(sys.argv[2]))
T_cam_tcp = np.array(chk["T_cam_tcp"], float)
looks_dir = None


def lattice(path):
    img = cv2.imread(path)
    _, det, lat = per.corners(img)
    if not lat.get("ok") or len(lat["ij"]) < 6:
        return None
    return np.asarray(lat["ij"], float), np.asarray(lat["pts"], float) * 2


def heights(ij, pts, K):
    """-> (rms px, camera height mm, TCP height mm, tilt deg) from the lattice alone."""
    obj = np.c_[ij * SQ, np.zeros(len(ij))]
    _, rvs, tvs, errs = cv2.solvePnPGeneric(obj, pts, K, None, flags=cv2.SOLVEPNP_IPPE)
    R, t = cv2.Rodrigues(rvs[0])[0], tvs[0].ravel()
    C = -R.T @ t
    P = R.T @ (T_cam_tcp[:3, 3] - t)
    s = np.sign(C[2])
    return float(np.ravel(errs)[0]), float(s * C[2]) * 1000, float(s * P[2]) * 1000, float(np.degrees(np.arccos(abs(R[2, 2]))))


# ---- the hover looks: FK against vision
rows = [r for r in chk["rows"] if r.get("source")]
src_dir = sys.argv[4]
L = []
for r in rows:
    lt = lattice(os.path.join(src_dir, r["source"]))
    if lt is None:
        continue
    Tfk = np.array(r["T_B_cam_fk"], float)
    L.append({"name": r["square"], "ij": lt[0], "pts": lt[1], "tcp_fk": float((Tfk @ T_cam_tcp)[2, 3]) * 1000, "cam_fk": float(Tfk[2, 3]) * 1000,
              "xy": np.array(r["tcp_fk_mm"][:2])})
extra = []
for d in sys.argv[5:]:
    for f in sorted(glob.glob(os.path.join(d, "wrist_board_*_raw.png"))):
        lt = lattice(f)
        if lt is not None and len(lt[0]) >= 12:
            extra.append(lt)
# ---- intrinsics re-fitted on the lattice views themselves (the frames are undistorted: fx, fy, cx, cy only)
views = [(v["ij"], v["pts"]) for v in L if len(v["ij"]) >= 12] + extra
obj = [np.c_[ij * SQ, np.zeros(len(ij))].astype(np.float32) for ij, _ in views]
imgp = [p.astype(np.float32) for _, p in views]
fl = cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K1 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3
rms0 = np.sqrt(np.mean([heights(ij, p, newK)[0] ** 2 for ij, p in views]))
rms1, K1, _, _, _ = cv2.calibrateCamera(obj, imgp, (1280, 720), newK.copy(), np.zeros(5), flags=fl)
rms2, K2, _, _, _ = cv2.calibrateCamera(obj, imgp, (1280, 720), newK.copy(), np.zeros(5), flags=fl | cv2.CALIB_FIX_PRINCIPAL_POINT)
print(f"intrinsics from {len(views)} lattice views ({sum(len(o) for o in obj)} corners): file newK fx {newK[0, 0]:.1f} fy {newK[1, 1]:.1f} cx {newK[0, 2]:.1f} cy {newK[1, 2]:.1f} "
      f"(per-view PnP rms {rms0:.2f} px)")
print(f"   re-fitted, all four: fx {K1[0, 0]:.1f} fy {K1[1, 1]:.1f} cx {K1[0, 2]:.1f} cy {K1[1, 2]:.1f} (rms {rms1:.2f} px); centre fixed: fx {K2[0, 0]:.1f} fy {K2[1, 1]:.1f} (rms {rms2:.2f} px)")
for label, K in (("file intrinsics", newK), ("re-fitted (centre fixed)", K2), ("re-fitted (all four)", K1)):
    print(f"--- {label}")
    D = []
    for v in L:
        e, hc, ht, tilt = heights(v["ij"], v["pts"], K)
        D.append((v["xy"][0], v["xy"][1], ht - v["tcp_fk"]))
        print(f"  hover {v['name']}: {len(v['ij'])} corners, {e:.2f} px; camera {hc:.1f} mm (FK {v['cam_fk']:.1f}); TCP over the board: vision {ht:.1f}, FK {v['tcp_fk']:.1f}, "
              f"vision - FK {ht - v['tcp_fk']:+.1f} mm")
    D = np.array(D)
    A = np.c_[np.ones(len(D)), D[:, 0], D[:, 1]]
    c, *_ = np.linalg.lstsq(A, D[:, 2], rcond=None)
    loo = []
    for k in range(len(D)):
        m = np.arange(len(D)) != k
        ck, *_ = np.linalg.lstsq(A[m], D[m, 2], rcond=None)
        loo.append(D[k, 2] - A[k] @ ck)
    print(f"  vision - FK over the board: mean {D[:, 2].mean():+.1f} mm, spread (sd) {D[:, 2].std():.1f}; a plane in x, y: {c[0]:+.1f} {c[1] * 100:+.2f}/100 mm x {c[2] * 100:+.2f}/100 mm y, "
          f"residual sd {np.std(D[:, 2] - A @ c):.1f} mm, leave-one-out {np.sqrt(np.mean(np.square(loo))):.1f} mm rms")
    P = []
    for f in sorted(glob.glob(os.path.join(sys.argv[3], "probe_*_wrist.jpg"))):
        lt = lattice(f)
        if lt is None:
            print(f"  probe {os.path.basename(f)}: no lattice")
            continue
        e, hc, ht, tilt = heights(lt[0], lt[1], K)
        P.append(ht)
        print(f"  probe (jaw tip ON the board) {os.path.basename(f)[6:-10]}: {len(lt[0])} corners, {e:.2f} px; camera {hc:.1f} mm; TCP over the board by vision {ht:.1f} mm")
    if P:
        print(f"  the four contacts: TCP height by vision {np.mean(P):.1f} mm mean, {np.ptp(P):.1f} mm between the lowest and the highest")
