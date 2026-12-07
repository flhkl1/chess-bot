"""Two-camera pawn position with Yuan's PiecePose v1 (weights/piecepose-v1): the model's base and top keypoints in the overhead AND
the side view (white-balanced: grey world over the board), triangulated. Nothing moves. usage: yuan_tri.py SQUARE OUTDIR"""
import sys, json, time, numpy as np, cv2
from pathlib import Path
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.cameras import CvCamera, Undistort
from real.piecepose import PiecePose, BoardFrame
from board_geometry import Camera, load_board_model
sq = sys.argv[1]; out = Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
cfg = Config.load("calib/ik_real_long.json"); bm = load_board_model(cfg.board_model); F = BoardFrame.from_model(bm)
corners = np.array([bm.corners_mm[n] for n in ("a1", "h1", "h8", "a8")], float)
ex = {c["name"]: c for c in json.load(open("calib/extrinsics_long.json"))}
pp = PiecePose(device="cpu", imgsz=800)
f_, r_ = "abcdefgh".index(sq[0]), int(sq[1]) - 1
ctr = F.robot(F.centre(sq))[0]                                       # the square's centre on the board top, robot mm
def grey_world(img, poly):
    m = np.zeros(img.shape[:2], np.uint8); cv2.fillConvexPoly(m, np.round(poly).astype(np.int32), 255)
    mean = np.array([img[..., c][m > 0].mean() for c in range(3)]); g = mean.mean() / mean
    return np.clip(img.astype(np.float32) * g[None, None, :], 0, 255).astype(np.uint8), np.round(g, 2)
views = {}
for name, src in (("overhead", cfg.cam_overhead), ("diagonal", cfg.cam_diagonal)):
    cam_m = Camera.from_dict(ex[name])
    c = CvCamera(src, cfg.cam_size, undistort=Undistort(Path("calib") / f"camera_intrinsics_{name}.json"), view=name); time.sleep(1.5)
    fr = []
    for _ in range(6):
        fr.append(c.latest().astype(np.float32)); time.sleep(0.07)
    c.close()
    bgr = cv2.cvtColor(np.mean(fr, 0).round().astype(np.uint8), cv2.COLOR_RGB2BGR)
    cpx = cam_m.project(corners)
    wb, gains = grey_world(bgr, cpx)
    cv2.imwrite(str(out / f"{name}_wb.jpg"), wb)
    for tag, im in (("raw", bgr), ("wb", wb)):
        kp, cls, cf = pp.detect(im, cpx, cam_m.f)
        P = cam_m.project(np.array([ctr]))[0]
        best = None
        for i in range(len(cf)):
            d = np.linalg.norm(kp[i, 0] - P)
            if best is None or d < best[0]:
                best = (d, i)
        if best is None:
            print(f"{name} {tag}: no detection"); continue
        d, i = best
        print(f"{name} {tag} (gains {gains.tolist() if tag == 'wb' else '-'}): {len(cf)} pieces; nearest to {sq}: class {int(cls[i])} conf {cf[i]:.2f}, "
              f"base px {np.round(kp[i, 0], 1).tolist()} ({d:.0f} px from the square centre), top px {np.round(kp[i, 1], 1).tolist()}")
        views[(name, tag)] = (cam_m, kp[i, 0], kp[i, 1], float(cf[i]))
        vis = im.copy()
        for j in range(len(cf)):
            cv2.circle(vis, tuple(int(v) for v in kp[j, 0]), 4, (0, 255, 0), -1); cv2.circle(vis, tuple(int(v) for v in kp[j, 1]), 4, (0, 0, 255), -1)
        cv2.drawMarker(vis, tuple(int(v) for v in P), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 12, 2)
        b = kp[i, 0].astype(int); cv2.imwrite(str(out / f"{name}_{tag}_crop.jpg"), vis[max(0, b[1] - 120):b[1] + 60, max(0, b[0] - 90):b[0] + 90])
def tri(ca, ua, cb, ub):
    """Closest point of the two pixel rays (robot mm) and the gap between the rays."""
    oa, da = ca.center, ca.rays(np.asarray(ua, float).reshape(1, 2))[0]; ob, db = cb.center, cb.rays(np.asarray(ub, float).reshape(1, 2))[0]
    da, db = da / np.linalg.norm(da), db / np.linalg.norm(db)
    w = oa - ob; a, b, c, d, e = da @ da, da @ db, db @ db, da @ w, db @ w
    s = (b * e - c * d) / (a * c - b * b); t = (a * e - b * d) / (a * c - b * b)
    pa, pb = oa + s * da, ob + t * db
    return 0.5 * (pa + pb), float(np.linalg.norm(pa - pb))
for tag in ("raw", "wb"):
    if ("overhead", tag) in views and ("diagonal", tag) in views:
        ca, ba, ta, _ = views[("overhead", tag)]; cb, bb, tb, _ = views[("diagonal", tag)]
        B, gB = tri(ca, ba, cb, bb); T, gT = tri(ca, ta, cb, tb)
        hb = (B - F.o) @ F.n; ht = (T - F.o) @ F.n
        xy = F.robot(F.centre(sq))[0]
        def bc(X):
            v = X - F.o; return v @ F.x, v @ F.y
        bx, by = bc(B); tx, ty = bc(T); cx, cy = F.centre(sq)
        print(f"TRIANGULATED ({tag}): base robot ({B[0]:.1f}, {B[1]:.1f}) at {hb:+.1f} mm (ray gap {gB:.1f} mm); top at {ht:.1f} mm (ray gap {gT:.1f} mm); "
              f"base vs {sq} centre: files {bx - cx:+.1f}, ranks {by - cy:+.1f} mm; top over base: files {tx - bx:+.1f}, ranks {ty - by:+.1f} mm")
