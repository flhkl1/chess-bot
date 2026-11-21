"""Triangulate all 81 board lattice points from the two fixed cameras (saved frames in OUTDIR from measure_board.py)
and look at the shape: plane fit, per-half planes (hinge between ranks 4 and 5), square size, and the two-view
reprojection error per point (big everywhere = camera extrinsics disagree; big on one half = bent board).
usage: python lattice3d.py OUTDIR"""
import json, sys
from pathlib import Path
import cv2, numpy as np

IK = Path.home() / "Desktop/chess/chess-bot-ik-real"
sys.path.insert(0, str(IK / "src/robot"))
sys.path.insert(0, str(Path.home() / "Desktop/chess/chess-bot/src/board"))
from board_geometry import Camera  # noqa: E402
import detect as bd  # noqa: E402
from geometry import OUTER, apply_h  # noqa: E402

out = Path(sys.argv[1])
cams = {c["name"]: Camera.from_dict(c) for c in json.load(open(IK / "calib/extrinsics_overhead.json"))}
LAB = ["a1", "h1", "h8", "a8"]
FR = {"a1": (0, 0), "h1": (8, 0), "h8": (8, 8), "a8": (0, 8)}   # (file index, rank index) of each outer corner
grid = np.array([(f, r) for r in range(9) for f in range(9)], float)
img_pts, P = {}, {}
Z0 = -20.0
for name in ("overhead", "diagonal"):
    c = cams[name]
    und = cv2.undistort(cv2.imread(str(out / f"{name}.jpg")), c.K, c.dist)
    H = bd.detect(und)["H"]
    oc = apply_h(H, OUTER)                                   # outer corners, OUTER order
    d = c.rays(oc); s = (Z0 - c.center[2]) / d[:, 2]; Xr = c.center + d * s[:, None]   # rough robot-frame positions
    cen = Xr.mean(0)
    lab_of = []
    for x in Xr:
        far, right = x[1] > cen[1], x[0] > cen[0]
        lab_of.append({(True, True): "a1", (True, False): "h1", (False, False): "h8", (False, True): "a8"}[(far, right)])
    if len(set(lab_of)) != 4:
        sys.exit(f"{name}: corner labelling failed {lab_of}")
    src = np.array([FR[l] for l in lab_of], np.float32); dst = OUTER.astype(np.float32)
    A = cv2.getPerspectiveTransform(src, dst)                # (file, rank) -> H's board coordinates
    img_pts[name] = apply_h(H @ A, grid)
    T_cr = np.linalg.inv(c.T_rc)
    P[name] = c.K @ T_cr[:3, :]
X = cv2.triangulatePoints(P["overhead"], P["diagonal"], img_pts["overhead"].T, img_pts["diagonal"].T)
X = (X[:3] / X[3]).T
for name in P:
    pr = cv2.projectPoints(X.reshape(-1, 1, 3), *[cv2.Rodrigues(np.linalg.inv(cams[name].T_rc)[:3, :3])[0],
                           np.linalg.inv(cams[name].T_rc)[:3, 3]], cams[name].K, np.zeros(5))[0].reshape(-1, 2)
    e = np.linalg.norm(pr - img_pts[name], axis=1)
    print(f"{name}: two-view reprojection per point median {np.median(e):.2f} px, max {e.max():.2f} px")


def plane(Y):
    c = Y.mean(0); _, s, vt = np.linalg.svd(Y - c); n = vt[2] * np.sign(vt[2][2])
    return c, n, (Y - c) @ n


c, n, dist = plane(X)
print(f"one plane: normal {np.round(n, 3)} (tilt {np.degrees(np.arccos(n[2])):.1f} deg), height at centre {c[2]:.1f} mm,"
      f" out-of-plane rms {np.sqrt((dist**2).mean()):.2f} mm, max {np.abs(dist).max():.2f}")
r = grid[:, 1]
for nm, sel in (("ranks 1-4 half", r <= 4), ("ranks 5-8 half", r >= 4)):
    c2, n2, d2 = plane(X[sel])
    print(f"{nm}: normal {np.round(n2, 3)}, tilt {np.degrees(np.arccos(n2[2])):.1f} deg, centre z {c2[2]:.1f}, rms {np.sqrt((d2**2).mean()):.2f} mm")
c_lo, n_lo, _ = plane(X[r <= 4]); c_hi, n_hi, _ = plane(X[r >= 4])
print(f"angle between the halves: {np.degrees(np.arccos(np.clip(n_lo @ n_hi, -1, 1))):.1f} deg")
G = X.reshape(9, 9, 3)
sf = np.linalg.norm(G[:, 1:] - G[:, :-1], axis=2); sr = np.linalg.norm(G[1:] - G[:-1], axis=2)
print(f"square size along files {sf.mean():.2f} +- {sf.std():.2f} mm, along ranks {sr.mean():.2f} +- {sr.std():.2f} mm")
print("corner heights z (mm): a1 %.1f h1 %.1f h8 %.1f a8 %.1f   centre %.1f" % (G[0, 0, 2], G[0, 8, 2], G[8, 8, 2], G[8, 0, 2], G[4, 4, 2]))
np.save(out / "lattice_robot_mm.npy", X)
