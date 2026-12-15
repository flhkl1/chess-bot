"""How far off (mm on the board) is a reader that feeds RAW (distorted) overhead pixels to the K = newK, dist = 0 model?"""
import json, numpy as np, cv2
from pathlib import Path
ij = json.load(open("calib/camera_intrinsics_overhead.json"))
K = np.array([[ij["fx"], 0, ij["cx"]], [0, ij["fy"], ij["cy"]], [0, 0, 1.0]]); dist = np.array(ij["dist_coeffs"], float)
size = tuple(ij["image_size"])
newK, _ = cv2.getOptimalNewCameraMatrix(K, dist, size, 0)
cam = next(c for c in json.load(open("calib/extrinsics_long.json")) if c["name"] == "overhead")
print("raw K f/c:", np.round([K[0,0], K[1,1], K[0,2], K[1,2]], 1).tolist(), " newK:", np.round([newK[0,0], newK[1,1], newK[0,2], newK[1,2]], 1).tolist(),
      " file K:", np.round([cam["K"][0][0], cam["K"][1][1], cam["K"][0][2], cam["K"][1][2]], 1).tolist(), " dist:", np.round(dist, 4).tolist())
Trc = np.array(cam["T_rc"]); Tcr = np.linalg.inv(Trc); R, t = Tcr[:3, :3], Tcr[:3, 3]
bm = json.loads(Path("calib/board_model_long.json").read_text())
o, fd, rd, n = (np.array(bm[k], float) for k in ("origin_mm", "files_dir", "ranks_dir", "normal")); sq = float(bm["square_mm"])
errs = []
for f in np.arange(0.5, 8, 1.0):
    for r in np.arange(0.5, 8, 1.0):
        X = o + f * sq * fd + r * sq * rd                       # square centre on the top surface (robot mm)
        Xc = R @ X + t
        raw = cv2.projectPoints(Xc.reshape(1, 3), np.zeros(3), np.zeros(3), K, dist)[0].reshape(2)   # where it really is in a RAW frame
        ray = np.linalg.inv(np.array(cam["K"])) @ np.array([raw[0], raw[1], 1.0])                 # the reader's model: newK, no distortion
        d = R.T @ ray; C = -R.T @ t
        s = (n @ (o - C)) / (n @ d); Y = C + s * d
        errs.append(np.linalg.norm(Y - X))
errs = np.array(errs)
print(f"board-plane error of raw pixels through the undistorted model: median {np.median(errs):.1f} mm, max {errs.max():.1f} mm over 64 square centres")
