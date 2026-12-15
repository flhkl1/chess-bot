"""Two-camera piece position from Yuan's PiecePose v1 (GitHub release piecepose-v1, weights/piecepose-v1/pose_v1_mix.pt): the model's
base and top keypoints in the overhead AND the side view, each frame grey-world white-balanced over the board first (the rig's light is
orange), then the two base rays and the two top rays triangulated. Nothing moves. main 2026-12-06.
  offline check:  python calib/main42/yuan2.py SQUARE OVERHEAD_BGR.png SIDE_BGR.png"""
import sys, json, numpy as np, cv2
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.piecepose import PiecePose, BoardFrame
from board_geometry import Camera, load_board_model

LETTERS = "PNBRQKpnbrqk"
_PP = None


def model():
    global _PP
    if _PP is None:
        _PP = PiecePose(device="cpu", imgsz=800)
    return _PP


def grey_world(bgr, poly):
    m = np.zeros(bgr.shape[:2], np.uint8)
    cv2.fillConvexPoly(m, np.round(poly).astype(np.int32), 255)
    mean = np.array([bgr[..., c][m > 0].mean() for c in range(3)])
    g = mean.mean() / mean
    return np.clip(bgr.astype(np.float32) * g, 0, 255).astype(np.uint8), g


def closest(ca, ua, cb, ub):
    """Midpoint of the shortest segment between the two pixel rays (robot mm) and that segment's length."""
    oa, da = ca.center, ca.rays(np.asarray(ua, float).reshape(1, 2))[0]
    ob, db = cb.center, cb.rays(np.asarray(ub, float).reshape(1, 2))[0]
    da, db = da / np.linalg.norm(da), db / np.linalg.norm(db)
    w = oa - ob
    a, b, c, d, e = da @ da, da @ db, db @ db, da @ w, db @ w
    den = a * c - b * b
    s, t = (b * e - c * d) / den, (a * e - b * d) / den
    pa, pb = oa + s * da, ob + t * db
    return 0.5 * (pa + pb), float(np.linalg.norm(pa - pb))


def two_view(frames, board_model_path, prior_mm, want=None, out=print, save=None):
    """frames {"overhead": bgr, "diagonal": bgr}, undistorted as the rig gives them; prior_mm (x, y) robot mm where the piece should
    stand; want: the expected letter ('p' = black pawn) or None. -> dict (robot mm) or None, with the reason printed."""
    bm = load_board_model(board_model_path)
    F = BoardFrame.from_model(bm)
    corners = np.array([bm.corners_mm[n] for n in ("a1", "h1", "h8", "a8")], float)
    ex = {c["name"]: c for c in json.load(open("calib/extrinsics_long.json"))}
    pr = np.array([prior_mm[0], prior_mm[1], 0.0], float)
    pr[2] = F.o[2] - (F.n[0] * (pr[0] - F.o[0]) + F.n[1] * (pr[1] - F.o[1])) / F.n[2]      # the prior on the board top
    views = {}
    for name in ("overhead", "diagonal"):
        cam = Camera.from_dict(ex[name])
        cpx = cam.project(corners)
        wb, g = grey_world(frames[name], cpx)
        kp, cls, cf = model().detect(wb, cpx, cam.f)
        P = cam.project(pr[None])[0]
        r_px = float(np.linalg.norm(cam.project((pr + 25.0 * F.x)[None])[0] - P))         # 25 mm on the board, in this view's pixels
        cand = [i for i in range(len(cf)) if np.linalg.norm(kp[i, 0] - P) <= r_px]
        if not cand:
            out(f"  {name}: no piece within 25 mm of the prior ({len(cf)} seen)")
            return None
        pref = [i for i in cand if want is None or LETTERS[int(cls[i])] == want]
        i = min(pref or cand, key=lambda j: np.linalg.norm(kp[j, 0] - P))
        views[name] = (cam, kp[i, 0], kp[i, 1], float(cf[i]), LETTERS[int(cls[i])])
        out(f"  {name}: Yuan's model sees '{LETTERS[int(cls[i])]}' conf {cf[i]:.2f} (white balance x{np.round(g, 2).tolist()}), "
            f"base px {np.round(kp[i, 0], 1).tolist()}, top px {np.round(kp[i, 1], 1).tolist()}")
        if save:
            vis = wb.copy()
            for j in range(len(cf)):
                cv2.circle(vis, tuple(int(v) for v in kp[j, 0]), 4, (0, 255, 0), -1)
                cv2.circle(vis, tuple(int(v) for v in kp[j, 1]), 4, (0, 0, 255), -1)
            cv2.drawMarker(vis, tuple(int(v) for v in P), (255, 0, 255), cv2.MARKER_TILTED_CROSS, 12, 2)
            b = kp[i, 0].astype(int)
            cv2.imwrite(f"{save}_{name}.jpg", vis[max(0, b[1] - 120):b[1] + 60, max(0, b[0] - 90):b[0] + 90])
    (ca, ba, ta, _, la), (cb, bb, tb, _, lb) = views["overhead"], views["diagonal"]
    B, gB = closest(ca, ba, cb, bb)
    Tp, gT = closest(ca, ta, cb, tb)
    hB, hT = float((B - F.o) @ F.n), float((Tp - F.o) @ F.n)
    bx, by = float((B - F.o) @ F.x), float((B - F.o) @ F.y)
    tx, ty = float((Tp - F.o) @ F.x), float((Tp - F.o) @ F.y)
    sq = F.square(np.array([bx, by]))
    res = dict(base=B, top=Tp, gap_base=gB, gap_top=gT, h_base=hB, h_top=hT, square=sq, letters=(la, lb),
               lean_mm=float(np.hypot(tx - bx, ty - by)), conf=(views["overhead"][3], views["diagonal"][3]))
    off = ""
    if sq is not None:
        cx, cy = F.centre(sq)
        res["offset_mm"] = (bx - cx, by - cy)
        off = f"; {bx - cx:+.1f} mm along the files, {by - cy:+.1f} mm along the ranks from {sq}'s centre"
    out(f"  triangulated base ({B[0]:.1f}, {B[1]:.1f}) mm at {hB:+.1f} mm over the board (rays miss by {gB:.1f} mm); "
        f"top {hT:.1f} mm up (rays miss by {gT:.1f} mm), leaning {res['lean_mm']:.1f} mm{off}")
    return res


if __name__ == "__main__":
    sq, fo, fs = sys.argv[1:4]
    from real.config import Config
    cfg = Config.load("calib/ik_real_long.json")
    bm = load_board_model(cfg.board_model)
    F = BoardFrame.from_model(bm)
    c = F.robot(F.centre(sq))[0]
    r = two_view({"overhead": cv2.imread(fo), "diagonal": cv2.imread(fs)}, cfg.board_model, (c[0], c[1]), want="p",
                 save="calib/main42/y2_check")
    print("OK" if r else "NONE")
