"""Tie the sheet (and so both cameras) to the robot frame from the jaw-tip touches.
usage: python fit_touches.py touches.csv poses_sheet.json square_mm [--write OUTDIR]
Rigid fit (Kabsch) sheet->robot on the touched corners, leave-one-out residuals, and a scale check (a print scale
error or a joint-offset error both show up as touched distances that differ from the sheet's)."""
import sys, os, json, csv, itertools
import numpy as np, cv2
sys.path.insert(0, os.path.expanduser("~/Desktop/chess/chess-bot/src/robot"))
import calib_charuco as cc
from board_geometry import rigid_fit, Camera

touch_csv, poses_json, sq = sys.argv[1], sys.argv[2], float(sys.argv[3])
write = sys.argv[sys.argv.index("--write") + 1] if "--write" in sys.argv else None
board = cc.make_board(sq)
corners = np.asarray(board.getChessboardCorners(), float)          # id -> (x, y, 0) in the sheet frame, mm
rows = [r for r in csv.reader(open(touch_csv)) if r]
ids = [int(r[0]) for r in rows]
B = np.array([[float(v) for v in r[1:4]] for r in rows])          # robot-frame tip positions, mm
A = corners[ids]

T = rigid_fit(A, B)
res = np.linalg.norm((A @ T[:3, :3].T + T[:3, 3]) - B, axis=1)
print("touch residuals (mm):", {i: round(float(r), 2) for i, r in zip(ids, res)}, f" rms {np.sqrt((res**2).mean()):.2f}")
loo = []
for k in range(len(ids)):
    m = [j for j in range(len(ids)) if j != k]
    Tk = rigid_fit(A[m], B[m])
    loo.append(np.linalg.norm(A[k] @ Tk[:3, :3].T + Tk[:3, 3] - B[k]))
print("leave-one-out (mm):", {i: round(float(r), 2) for i, r in zip(ids, loo)})
ratios = []
for i, j in itertools.combinations(range(len(ids)), 2):
    ratios.append(np.linalg.norm(B[i] - B[j]) / np.linalg.norm(A[i] - A[j]))
print(f"touched / sheet distance ratio: median {np.median(ratios):.4f} (min {min(ratios):.4f}, max {max(ratios):.4f})")
n = T[:3, :3] @ [0, 0, 1.0]
print(f"sheet normal in robot frame {np.round(n, 3)} (tilt from vertical {np.degrees(np.arccos(abs(n[2]))):.1f} deg),"
      f" sheet origin at {np.round(T[:3, 3], 1)} mm")

poses = json.load(open(poses_json))
CAL = os.path.expanduser("~/Desktop/chess/chess-bot/calib")
cams = []
for name, fname, ikname in [("overhead", "camera_intrinsics_overhead.json", "overhead"), ("side", "camera_intrinsics_side.json", "diagonal")]:
    if name not in poses:
        continue
    j = json.load(open(f"{CAL}/{fname}"))
    K = [[j["fx"], 0, j["cx"]], [0, j["fy"], j["cy"]], [0, 0, 1.0]]
    T_cs = np.eye(4); T_cs[:3, :3] = poses[name]["R"]; T_cs[:3, 3] = poses[name]["t_mm"]
    T_rc = T @ np.linalg.inv(T_cs)
    cam = Camera(ikname, K, j["dist_coeffs"], T_rc, sigma_px=1.0)
    c = cam.center
    print(f"{name}: camera centre in robot frame {np.round(c, 0)} mm (height {c[2]:.0f} mm)")
    # where do the touched points land in this camera vs the detected corners?
    cams.append(cam)
if write:
    os.makedirs(write, exist_ok=True)
    json.dump([c.to_dict() for c in cams], open(f"{write}/extrinsics_overhead.json", "w"), indent=1)
    json.dump({"T_robot_sheet": T.tolist(), "square_mm": sq, "touch_ids": ids, "touch_residual_mm": res.tolist(),
               "loo_mm": [float(v) for v in loo]}, open(f"{write}/sheet_to_robot.json", "w"), indent=1)
    print("wrote", f"{write}/extrinsics_overhead.json", "and sheet_to_robot.json")
