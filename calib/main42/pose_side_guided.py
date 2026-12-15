"""Side (diagonal) camera pose from the 42 mm board without the chessboard finder (main 2026-12-05): rough playing-area corners ->
homography -> cornerSubPix at the 49 predicted inner corners (2 passes, X-corner check) -> solvePnP (newK, undistorted frames)
-> T_rc through the board model. Writes calib/extrinsics_long.json (overhead entry) with --write."""
import sys, json, time
import numpy as np, cv2
from pathlib import Path
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.cameras import CvCamera, Undistort
from real.white_balance import load
cfg = Config.load("calib/ik_real_long.json")
und = Undistort(Path(cfg.intrinsics_dir) / "camera_intrinsics_diagonal.json"); K = und.newK
cam = CvCamera(cfg.cam_diagonal, cfg.cam_size, undistort=und, view="diagonal")
time.sleep(2.0)
fr = [cam.latest().astype(np.float32) for _ in range(8) if time.sleep(0.15) is None]
cam.close()
img = cv2.cvtColor(np.mean(fr, 0).round().astype(np.uint8), cv2.COLOR_RGB2BGR)
g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
SQ = 42.0
rough = {(0, 0): (515, 528), (8, 0): (930, 475), (8, 8): (770, 207), (0, 8): (438, 187)}   # 2026-12-06 01:3x: the side camera was tilted ~25-30 px   # a1, h1, h8, a8 playing-area corners (px)
src = np.array([[f, r] for (f, r) in rough], np.float32); dst = np.array(list(rough.values()), np.float32)
H = cv2.getPerspectiveTransform(src, dst)
inner = [(f, r) for f in range(1, 8) for r in range(1, 8)]
def proj(H, pts):
    return cv2.perspectiveTransform(np.array(pts, np.float32).reshape(-1, 1, 2), H).reshape(-1, 2)
def xcheck(Hc, f, r):
    # the four quadrants around an inner corner alternate: (f-.3, r-.3) and (f+.3, r+.3) share a colour, the other diagonal the opposite
    q = proj(Hc, [(f - .3, r - .3), (f + .3, r + .3), (f + .3, r - .3), (f - .3, r + .3)])
    v = [float(g[int(round(y)), int(round(x))]) if 0 <= x < g.shape[1] and 0 <= y < g.shape[0] else np.nan for x, y in q]
    return (v[0] + v[1]) / 2 - (v[2] + v[3]) / 2
crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.01)
for it, win in enumerate((11, 7)):
    pred = proj(H, inner)
    ref = cv2.cornerSubPix(g, pred.reshape(-1, 1, 2).copy(), (win, win), (-1, -1), crit).reshape(-1, 2)
    keep = [i for i, (f, r) in enumerate(inner) if np.linalg.norm(ref[i] - pred[i]) < (25 if it == 0 else 6) and r != 4]
    Hn, mask = cv2.findHomography(np.array([inner[i] for i in keep], np.float32), ref[keep], cv2.RANSAC, 2.0)
    if Hn is not None: H = Hn
    print(f"pass {it}: {len(keep)} corners kept, median move {np.median(np.linalg.norm(ref - pred, axis=1)):.1f} px")
pred = proj(H, inner)
sgn = [xcheck(H, f, r) for (f, r) in inner]
good = [i for i, (f, r) in enumerate(inner) if r != 4 and np.linalg.norm(ref[i] - pred[i]) < 3.0 and abs(sgn[i]) > 15]
print(f"X-corners accepted: {len(good)} of {len(inner)} (seam row r=4 excluded); a1-dark check sign {np.sign(np.nanmedian([sgn[i] * (1 if (inner[i][0] + inner[i][1]) % 2 == 0 else -1) for i in good])):+.0f}")
obj = np.array([[inner[i][0] * SQ, inner[i][1] * SQ, 0.0] for i in good], np.float64); ipt = ref[good].astype(np.float64)
ok, rv, tv = cv2.solvePnP(obj, ipt, K, np.zeros(5), flags=cv2.SOLVEPNP_ITERATIVE)
rep = cv2.projectPoints(obj, rv, tv, K, np.zeros(5))[0].reshape(-1, 2)
err = np.linalg.norm(rep - ipt, axis=1)
print(f"PnP: reprojection rms {np.sqrt((err**2).mean()):.2f} px, max {err.max():.2f} px over {len(good)} corners")
bm = json.loads(Path(cfg.board_model).read_text())
Rrb = np.c_[np.array(bm["files_dir"]), np.array(bm["ranks_dir"]), np.array(bm["normal"])]
trb = np.array(bm["origin_mm"])
Rcb = cv2.Rodrigues(rv)[0]
Trb = np.eye(4); Trb[:3, :3] = Rrb; Trb[:3, 3] = trb
Tcb = np.eye(4); Tcb[:3, :3] = Rcb; Tcb[:3, 3] = tv.ravel()
Trc = Trb @ np.linalg.inv(Tcb)
print("camera centre in the robot frame (mm):", np.round(Trc[:3, 3], 1).tolist())
vis = img.copy()
for p in pred: cv2.circle(vis, tuple(int(v) for v in p), 4, (0, 0, 255), 1)
for i in good: cv2.circle(vis, tuple(int(v) for v in ref[i]), 3, (0, 255, 0), -1)
cv2.imwrite("calib/main42/pose_side_guided.jpg", vis)
if "--write" in sys.argv:
    p = Path("calib/extrinsics_long.json"); d = json.loads(p.read_text())
    p.with_suffix(".json.preside2").write_text(p.read_text())
    d = [e for e in d if e.get("name") != "diagonal"] + [{"name": "diagonal", "K": K.tolist(), "dist": [0.0] * 5, "T_rc": Trc.tolist(),
         "note": f"42 mm board, model-guided corners (main 2026-12-05), {len(good)} corners, rms {np.sqrt((err**2).mean()):.2f} px"}]
    p.write_text(json.dumps(d, indent=1) + "\n"); print("written calib/extrinsics_long.json (old one: .json.pre42)")
