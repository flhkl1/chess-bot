"""Where is the pawn? (main 2026-12-05) The configured overhead reader (PiecePose) and an independent two-camera measurement:
the pawn's silhouette in the overhead and side views (difference against calib/main42/empty_*.png), the top of its head in
each view, triangulated with calib/extrinsics_long.json (undistorted frames, K = newK)."""
import sys, json, time
import numpy as np, cv2
from pathlib import Path
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.config import Config
from real.cameras import CvCamera, Undistort

cfg = Config.load("calib/ik_real_long.json")
cams = {c["name"]: c for c in json.load(open("calib/extrinsics_long.json"))}
bm = json.loads(Path(cfg.board_model).read_text())
o, fd, rd, n = (np.array(bm[k], float) for k in ("origin_mm", "files_dir", "ranks_dir", "normal"))
SQ = float(bm["square_mm"]); d0 = float(n @ o)
out = Path(sys.argv[1] if len(sys.argv) > 1 else "calib/main42/tri"); out.mkdir(parents=True, exist_ok=True)
SQN = sys.argv[2] if len(sys.argv) > 2 else "e5"
F, Rk = "abcdefgh".index(SQN[0]), int(SQN[1]) - 1


def P_of(name):
    c = cams[name]; K = np.array(c["K"], float); Tcr = np.linalg.inv(np.array(c["T_rc"], float))
    return K @ Tcr[:3, :4]


def proj(P, X):
    x = P @ np.r_[np.asarray(X, float), 1.0]; return x[:2] / x[2]


def mean_frame(cam, k=10):
    fr = []
    for _ in range(k):
        fr.append(cam.latest().astype(np.float32)); time.sleep(0.07)
    return cv2.cvtColor(np.mean(fr, 0).round().astype(np.uint8), cv2.COLOR_RGB2BGR)


def open_cam(view, src):
    c = CvCamera(src, cfg.cam_size, undistort=Undistort(Path("calib") / f"camera_intrinsics_{view}.json"), view=view)
    time.sleep(1.5); return c


def js(v):
    return np.round(np.asarray(v, float), 2).tolist() if isinstance(v, (np.ndarray, np.generic, list, tuple)) else str(v)


frames, reads = {}, None
cam = open_cam("overhead", cfg.cam_overhead)
try:
    frames["overhead"] = mean_frame(cam)
    try:
        from real.board_reader import make_reader
        reads = make_reader(cfg, cam, out / "reads").read()
    except Exception as e:
        print("reader failed:", repr(e)[:300])
finally:
    cam.close()
cam = open_cam("diagonal", cfg.cam_diagonal)
try:
    frames["diagonal"] = mean_frame(cam)
finally:
    cam.close()
if reads is not None:
    for sq, r in sorted(reads.items()):
        print("reader:", sq, json.dumps(r, default=js)[:400])

Xc = o + (F + 0.5) * SQ * fd + (Rk + 0.5) * SQ * rd              # the square's centre on the top surface
for name, img in frames.items():
    cv2.imwrite(str(out / f"frame_{name}.png"), img)
Xprior = Xc
if reads is not None and SQN in reads and reads[SQN].get("xy_mm") is not None:
    xy = np.asarray(reads[SQN]["xy_mm"], float); Xprior = np.array([xy[0], xy[1], 0.0]); Xprior[2] = (d0 - n[:2] @ xy) / n[2]
RCYL, HCYL = 16.0, 60.0
res = {}
for name, img in frames.items():
    P = P_of(name)
    empty = cv2.imread(f"{__import__('os').environ.get('REF', 'calib/main42/empty')}_{name}.png")
    pts = [proj(P, o + f * SQ * fd + r * SQ * rd + h * n) for f in (-0.3, 8.3) for r in (-0.3, 8.3) for h in (0.0, 120.0)]
    hull = cv2.convexHull(np.round(np.array(pts)).astype(np.int32))
    mask = np.zeros(img.shape[:2], np.uint8); cv2.fillConvexPoly(mask, hull, 255); m = mask > 0
    u1 = np.cross(n, fd); u1 /= np.linalg.norm(u1); u2 = np.cross(n, u1)
    cyl = [proj(P, Xprior + RCYL * (np.cos(a) * u1 + np.sin(a) * u2) + h * n) for a in np.linspace(0, 2 * np.pi, 24, endpoint=False) for h in (0.0, HCYL)]
    cm = np.zeros(img.shape[:2], np.uint8); cv2.fillConvexPoly(cm, cv2.convexHull(np.round(np.array(cyl)).astype(np.int32)), 255)
    cur, emp = img.astype(np.float32), empty.astype(np.float32)
    for ch in range(3):                                          # webcam auto exposure: match the region's median per channel
        cur[..., ch] *= np.median(emp[..., ch][m]) / max(1.0, np.median(cur[..., ch][m]))
    diff = cv2.GaussianBlur(np.abs(cur - emp).max(axis=2), (5, 5), 0)
    bw = ((diff > 28) & m & (cm > 0) & (cv2.GaussianBlur(np.abs(cur / (cur.sum(2, keepdims=True) + 1) - emp / (emp.sum(2, keepdims=True) + 1)).max(axis=2), (5, 5), 0) > 0.025 if name == 'overhead' else True)).astype(np.uint8) * 255
    bw = cv2.morphologyEx(cv2.morphologyEx(bw, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)), cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    nl, lab, st, ce = cv2.connectedComponentsWithStats(bw)
    if nl < 2:
        print(name, ": nothing changed against the empty board"); continue
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    ys, xs = np.nonzero(lab == k); p = np.c_[xs, ys].astype(float)
    up = proj(P, Xc + 60 * n) - proj(P, Xc); up /= np.linalg.norm(up)
    s = (p - p.mean(0)) @ up
    top = p[s >= s.max() - 1.5].mean(0)
    res[name] = dict(P=P, top=top, area=int(st[k, cv2.CC_STAT_AREA]), others=int(nl - 2), lab=lab == k)
    print(f"{name}: silhouette {res[name]['area']} px (+{res[name]['others']} other blobs), head top at px {np.round(top, 1).tolist()}")
if len(res) == 2:
    a, b = res["overhead"], res["diagonal"]
    Xh = cv2.triangulatePoints(a["P"], b["P"], a["top"].reshape(2, 1), b["top"].reshape(2, 1)); X = (Xh[:3] / Xh[3]).ravel()
    e = [float(np.linalg.norm(proj(r["P"], X) - r["top"])) for r in (a, b)]
    v = X - o; bx, by = v @ fd, v @ rd
    if reads is not None and SQN in reads:
        rb = np.asarray(reads[SQN]["board_mm"], float)
        print(f"  reader base: board ({rb[0]:.1f}, {rb[1]:.1f}) mm; triangulated head over board ({bx:.1f}, {by:.1f}) mm: difference {np.hypot(bx - rb[0], by - rb[1]):.1f} mm")
    print(f"TRIANGULATED head top: robot ({X[0]:.1f}, {X[1]:.1f}, {X[2]:.1f}) mm, reprojection {e[0]:.1f} / {e[1]:.1f} px")
    print(f"  board: file {bx / SQ:.3f} sq, rank {by / SQ:.3f} sq -> {SQN} centre offset {bx - (F + .5) * SQ:+.1f} mm along files (a->h), "
          f"{by - (Rk + .5) * SQ:+.1f} mm along ranks (1->8); head top {n @ X - d0:.1f} mm above the board surface")
    for name, r in res.items():
        vis = frames[name].copy()
        cs, _ = cv2.findContours(r["lab"].astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cv2.drawContours(vis, cs, -1, (0, 255, 255), 1)
        cv2.circle(vis, tuple(int(t) for t in r["top"]), 4, (0, 0, 255), -1)
        cv2.drawMarker(vis, tuple(int(t) for t in proj(r["P"], X)), (0, 255, 0), cv2.MARKER_CROSS, 14, 1)
        cv2.drawMarker(vis, tuple(int(t) for t in proj(r["P"], Xc)), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 12, 1)
        cv2.imwrite(str(out / f"crop_{name}.jpg"), vis[max(0, int(r["top"][1]) - 90):int(r["top"][1]) + 110, max(0, int(r["top"][0]) - 100):int(r["top"][0]) + 100])
        cv2.imwrite(str(out / f"tri_{name}.jpg"), vis)
