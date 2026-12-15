"""Scene reader: one frame -> every piece the arm may have to deal with, in board millimetres.

  python scene.py --weights W.pt --out DIR --square-mm 57 IMAGE [IMAGE ...] [--corners JSON]

read_scene(model, img, corners, square_mm) returns one dict per piece:
  cls 0..11, letter ('P'..'K' light side, 'p'..'k' dark side), conf,
  pose      'standing' or 'lying',
  square    0..63 (a1 = 0, b1 = 1, ...) or None next to the board; name 'e4' or 'off',
  xy_mm     where the piece is, in the board frame: origin at the outer corner of a1, x along the files, y along the ranks.
            Standing: the base centre. Lying: the middle of its axis (where a grasp would go).
  offset_mm standing pieces on the board: base centre minus square centre,
  axis_deg  lying pieces: direction from the base to the top in the board frame (0 = toward the h-file, 90 = toward rank 8),
  length_mm lying pieces: base-to-top distance,
  base_px, top_px, miss (squares), height (squares): the geometry the pose decision used.

How standing / lying is decided. The board camera is solved from the four corners (ycommon.camera). For a standing piece the top point
lies on the vertical line through the base, so the ray through the top keypoint passes that line closely (miss ~ 0) at a height above
the board. A lying piece's top lies beside the base: the ray misses the line by about the piece's length, or meets it below the board.
One case is ambiguous from a single view: a piece lying straight away from the camera looks like a taller standing piece.
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import canon as C  # noqa: E402

Y = C.Y
LETTERS = "PNBRQKpnbrqk"
MISS = 0.3  # squares: a top ray passing farther than this from the base's vertical line means the piece lies
LOW = 0.3  # squares: ... or meeting it lower than this
Z_BASE, Z_TOP = 0.25, 0.15
RATIO = tuple(float(v) for v in os.environ.get("SCENE_RATIO", "0.6,1.5").split(","))  # with known heights: a "standing" read outside this share of its type's height is unsure
# With known heights (development half of scene_test, 2026-12-04): "residual" (best of the two hypotheses) and "ratio" (flip a standing read
# whose height does not fit to lying) both fixed lying pieces but broke more standing ones (standing pose right 99.8% -> 94.4% / 97.6%),
# because the top point is not precise in height and, near 45 deg, a piece standing h tall and one lying h long straight away from the camera
# project to the same two points. "flag" keeps the geometry's answer and marks the misfits unsure (a wrist look): the default.
RULE = os.environ.get("SCENE_RULE", "flag")  # squares above the board of a lying piece's base centre and top (about its radii)


def rays(cam, px):
    """Camera centre and ray directions (n,3) in board coordinates (squares, Z up from the board) for image points px (n,2)."""
    K, R, t, up = cam
    s = np.array([1.0, 1.0, up])
    c = (-R.T @ t) * s
    d = (R.T @ (np.linalg.inv(K) @ np.c_[np.asarray(px, float).reshape(-1, 2), np.ones(len(px))].T)).T * s
    return c, d


def on_plane(c, d, z):
    return (c[None, :2] + ((z - c[2]) / d[:, 2])[:, None] * d[:, :2]) if len(d) else np.zeros((0, 2))


def pose(cam, base_px, top_px, z0=0.0):
    """Per detection, for pieces resting on the plane Z = z0: (standing bool, miss squares, height squares, base xy standing, base xy lying, top xy lying)."""
    c, db = rays(cam, base_px)
    _, dt = rays(cam, top_px)
    b0 = on_plane(c, db, z0)
    dxy = dt[:, :2]
    n2 = np.maximum((dxy ** 2).sum(1), 1e-12)
    w = b0 - c[None, :2]
    s = (w * dxy).sum(1) / n2
    miss = np.abs(dxy[:, 0] * w[:, 1] - dxy[:, 1] * w[:, 0]) / np.sqrt(n2)
    h = c[2] + s * dt[:, 2] - z0
    standing = (miss <= MISS) & (h >= LOW)
    return standing, miss, h, b0, on_plane(c, db, z0 + Z_BASE), on_plane(c, dt, z0 + Z_TOP)


def pose_known(cam, base_px, top_px, h, z0=0.0):
    """Physical test with the set's known piece heights h (n,) in squares: standing, the top point sits h straight above the
    base; lying, h beside it near the board. The hypothesis that predicts the top point better wins. Returns the same
    tuple as pose(); miss = how far (squares) the better hypothesis puts the top point from where the model saw it."""
    c, db = rays(cam, base_px)
    _, dt = rays(cam, top_px)
    b0, bl, tl = on_plane(c, db, z0), on_plane(c, db, z0 + Z_BASE), on_plane(c, dt, z0 + Z_TOP)
    st, res, tips = [], [], []
    for i in range(len(h)):
        ps, zs = Y.project(cam, np.array([[b0[i, 0], b0[i, 1], z0 + h[i]]]))
        rs = np.linalg.norm(ps[0] - top_px[i]) * zs[0] / cam[0][0, 0]
        v = tl[i] - bl[i]
        u = v / max(np.linalg.norm(v), 1e-9)
        tip = bl[i] + u * np.sqrt(max(h[i] ** 2 - (Z_BASE - Z_TOP) ** 2, 1e-4))
        pl, zl = Y.project(cam, np.array([[tip[0], tip[1], z0 + Z_TOP]]))
        rl = np.linalg.norm(pl[0] - top_px[i]) * zl[0] / cam[0][0, 0]
        st.append(rs <= rl)
        res.append(min(rs, rl))
        tips.append(tip)
    return np.array(st), np.array(res), np.asarray(h, float), b0, bl, np.array(tips).reshape(-1, 2)


def detect(model, img, corners, f=None, imgsz=800, conf=0.25, device=None, margin=0.5):
    H, W = img.shape[:2]
    cam = Y.camera(np.asarray(corners, float), W, H, f)
    x0, y0, x1, y1 = C.canon_box(cam, W, H, margin)
    r = model.predict(img[y0:y1, x0:x1], imgsz=imgsz, conf=conf, iou=0.6, verbose=False, max_det=150, device=device)[0]
    if r.keypoints is None or len(r.boxes) == 0:
        return cam, np.zeros((0, 2, 2)), np.zeros(0, int), np.zeros(0)
    return cam, r.keypoints.xy.cpu().numpy() + [x0, y0], r.boxes.cls.cpu().numpy().astype(int), r.boxes.conf.cpu().numpy()


def read_scene(model, img, corners, square_mm=57.0, f=None, imgsz=800, conf=0.25, device=None, margin=0.5, table_mm=0.0, heights=None):
    """table_mm: how far the table lies below the board's playing surface (a thin mat: ~0; a wooden board: its thickness).
    Pieces found outside the 64 squares are placed on that lower plane.
    heights: {'P': h, ...} in squares, the set's piece heights: a standing read whose height does not fit its type is marked unsure (RULE)."""
    cam, kp, cls, cf = detect(model, img, corners, f, imgsz, conf, device, margin)
    if len(cf) == 0:
        return []
    st, miss, h, b0, bl, tl = pose(cam, kp[:, 0], kp[:, 1])
    unsure = np.zeros(len(cf), bool)
    if heights:
        hh = np.array([heights[LETTERS[c].upper()] for c in cls], float)
        if RULE == "residual":
            st, miss, h, b0, bl, tl = pose_known(cam, kp[:, 0], kp[:, 1], hh)
        elif RULE == "ratio":       # geometry first; a "standing" read whose height does not fit its type lies (pointing away from the camera)
            r = h / hh
            st = st & (r >= RATIO[0]) & (r <= RATIO[1])
        else:                       # "flag": keep the geometry's answer, mark a standing read whose height does not fit its type as unsure
            r = h / hh
            unsure = st & ((r < RATIO[0]) | (r > RATIO[1]))
    if table_mm:
        pos = np.where(st[:, None], b0, bl)
        out_ = ~((pos >= 0) & (pos < 8)).all(1)
        if out_.any():
            r = pose(cam, kp[out_, 0], kp[out_, 1], -table_mm / square_mm)
            for arr, new in zip((st, miss, h, b0, bl, tl), r):
                arr[out_] = new
            if heights and RULE != "residual":
                q = h[out_] / hh[out_]
                bad = (q < RATIO[0]) | (q > RATIO[1])
                if RULE == "ratio":
                    st[out_] &= ~bad
                else:
                    unsure[out_] = st[out_] & bad
    out, taken, kept = [], set(), []
    for i in np.argsort(-cf):
        p = b0[i] if st[i] else (bl[i] + tl[i]) / 2
        if any(np.hypot(*(p - q)) < 0.3 for q in kept):  # same piece found twice
            continue
        X, Yb = b0[i] if st[i] else bl[i]
        inside = 0 <= X < 8 and 0 <= Yb < 8
        sq = int(Yb) * 8 + int(X) if inside else None
        if st[i] and sq is not None:
            if sq in taken:
                continue
            taken.add(sq)
        kept.append(p)
        d = {"cls": int(cls[i]), "letter": LETTERS[cls[i]], "conf": float(cf[i]), "pose": "standing" if st[i] else "lying",
             "square": sq, "name": "abcdefgh"[sq % 8] + str(sq // 8 + 1) if sq is not None else "off",
             "xy_mm": (p * square_mm).round(1).tolist(), "base_px": kp[i, 0].round(1).tolist(), "top_px": kp[i, 1].round(1).tolist(),
             "miss": round(float(miss[i]), 3), "height": round(float(h[i]), 3), "board": p.round(4).tolist(), "unsure": bool(unsure[i])}
        if st[i] and sq is not None:
            d["offset_mm"] = ((b0[i] - [int(X) + 0.5, int(Yb) + 0.5]) * square_mm).round(1).tolist()
        if not st[i]:
            v = tl[i] - bl[i]
            d["axis_deg"] = round(float(np.degrees(np.arctan2(v[1], v[0]))), 1)
            d["length_mm"] = round(float(np.hypot(*v) * square_mm), 1)
            d["ends"] = [bl[i].round(4).tolist(), tl[i].round(4).tolist()]  # base and top, board squares
        out.append(d)
    return out


def placement(pieces):
    """FEN piece placement of the standing pieces on the board (lying and off-board pieces are left out)."""
    g = [[""] * 8 for _ in range(8)]
    for p in pieces:
        if p["pose"] == "standing" and p["square"] is not None:
            g[p["square"] // 8][p["square"] % 8] = p["letter"]
    rows = []
    for r in range(7, -1, -1):
        s, e = "", 0
        for c in g[r]:
            if c:
                s += (str(e) if e else "") + c
                e = 0
            else:
                e += 1
        rows.append(s + (str(e) if e else ""))
    return "/".join(rows)


LIGHT, DARK, LYING = (255, 230, 80), (40, 140, 255), (60, 60, 235)


def _put(v, text, org, col, s=0.5, t=1):
    cv2.putText(v, text, org, cv2.FONT_HERSHEY_SIMPLEX, s, (0, 0, 0), t + 2, cv2.LINE_AA)
    cv2.putText(v, text, org, cv2.FONT_HERSHEY_SIMPLEX, s, col, t, cv2.LINE_AA)


def _view(corners):
    """2x2 signed permutation turning board coordinates into map coordinates (x right, y down) that face like the photo."""
    Hib = C.img_to_board(corners)
    Hbi = np.linalg.inv(Hib)
    c = C.to_board(Hbi, np.array([[4.0, 4.0]]))[0]
    q = C.to_board(Hib, np.array([c, c + [5, 0], c + [0, 5]]))
    dR, dD = q[1] - q[0], q[2] - q[0]
    dR, dD = dR / np.linalg.norm(dR), dD / np.linalg.norm(dD)
    best, bm = -9, np.eye(2)
    for P in (np.eye(2), np.array([[0, 1], [1, 0]])):
        for sx in (1, -1):
            for sy in (1, -1):
                Mk = np.diag([sx, sy]) @ P
                v = (Mk @ dR)[0] + (Mk @ dD)[1]
                if v > best:
                    best, bm = v, Mk
    return bm


def draw(img, corners, pieces, f=None, side=560, around=2.5):
    """Left: the frame (board crop) with each piece's axis; right: the same pieces top-down, to scale, `around` squares past the board."""
    H, W = img.shape[:2]
    cam = Y.camera(np.asarray(corners, float), W, H, f)
    x0, y0, x1, y1 = C.canon_box(cam, W, H, 0.5)
    k = side / max(x1 - x0, y1 - y0)
    a = cv2.resize(img[y0:y1, x0:x1], None, fx=k, fy=k, interpolation=cv2.INTER_AREA if k < 1 else cv2.INTER_CUBIC)
    A = np.zeros((side, side, 3), np.uint8)
    A[: a.shape[0], : a.shape[1]] = a
    to = lambda p: tuple(int(round(u)) for u in ((np.asarray(p, float) - [x0, y0]) * k))  # noqa: E731
    Hbi = np.linalg.inv(C.img_to_board(corners))
    for i in range(9):
        for e0, e1 in (((i, 0), (i, 8)), ((0, i), (8, i))):
            q = C.to_board(Hbi, np.array([e0, e1], float))
            cv2.line(A, to(q[0]), to(q[1]), (150, 230, 150), 1, cv2.LINE_AA)
    B = np.full((side, side, 3), 245, np.uint8)
    n = 8 + 2 * around
    u = side / n
    M = _view(corners)
    tb = lambda X, Yb: tuple(int(round(side / 2 + u * q)) for q in M @ (np.array([X, Yb], float) - 4))  # noqa: E731  (turned like the photo)
    for r in range(8):
        for c in range(8):
            poly = np.array([tb(c, r), tb(c + 1, r), tb(c + 1, r + 1), tb(c, r + 1)], np.int32)
            cv2.fillConvexPoly(B, poly, (205, 205, 205) if (r + c) % 2 == 0 else (235, 235, 235), cv2.LINE_AA)
    cv2.polylines(B, [np.array([tb(0, 0), tb(8, 0), tb(8, 8), tb(0, 8)], np.int32)], True, (120, 120, 120), 1, cv2.LINE_AA)
    for p in pieces:
        col = LYING if p["pose"] == "lying" else (LIGHT if p["cls"] < 6 else DARK)
        b, t = to(p["base_px"]), to(p["top_px"])
        cv2.line(A, b, t, col, 2, cv2.LINE_AA)
        cv2.circle(A, b, 4, col, -1, cv2.LINE_AA)
        _put(A, p["letter"], (t[0] + 4, t[1] - 4), col)
        X, Yb = p["board"]
        if p["pose"] == "lying":
            e0, e1 = tb(*p["ends"][0]), tb(*p["ends"][1])
            cv2.line(B, e0, e1, col, max(3, int(u * 0.35)), cv2.LINE_AA)
            cv2.circle(B, e0, max(3, int(u * 0.2)), col, -1, cv2.LINE_AA)
            _put(B, p["letter"], (e1[0] + 3, e1[1] - 3), (40, 40, 40))
        else:
            fill = (250, 250, 250) if p["cls"] < 6 else (40, 40, 40)
            cv2.circle(B, tb(X, Yb), int(u * 0.33), fill, -1, cv2.LINE_AA)
            cv2.circle(B, tb(X, Yb), int(u * 0.33), (90, 90, 90) if p["square"] is not None else LYING, 1, cv2.LINE_AA)
            c = tb(X, Yb)
            _put(B, p["letter"].upper(), (c[0] - 5, c[1] + 5), (40, 40, 40) if p["cls"] < 6 else (240, 240, 240), 0.45, 1)
    return np.hstack([A, np.full((side, 8, 3), 255, np.uint8), B])


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("images", nargs="*")
    ap.add_argument("--weights", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--corners", default=None, help="JSON {image basename: [[x,y] a1, h1, h8, a8 outer corners]}; without it the board is found by src/board/lattice.py, which does not decide where a1 is")
    ap.add_argument("--session", default=None, help="a recording folder: reads SESSION/overhead/*.jpg")
    ap.add_argument("--n", type=int, default=8, help="frames taken evenly from the session")
    ap.add_argument("--square-mm", type=float, default=57.0)
    ap.add_argument("--table-mm", type=float, default=0.0)
    ap.add_argument("--focal", type=float, default=None, help="focal length in px of the camera (overhead C920 at 1280x720: 940); default: estimated from the corners")
    ap.add_argument("--device", default=None)
    ap.add_argument("--side", type=int, default=560, help="size of each half of the picture")
    a = ap.parse_args()
    from ultralytics import YOLO

    model = YOLO(a.weights)
    corners = json.load(open(a.corners)) if a.corners else {}
    files = list(a.images)
    if a.session:
        import glob

        fs = sorted(glob.glob(os.path.join(a.session, "overhead", "*.jpg")))
        files += [fs[i] for i in np.linspace(0, len(fs) - 1, min(len(fs), a.n)).astype(int)]
    if not a.corners:
        sys.path.insert(0, os.path.join(C.REPO, "src", "board"))
        import lattice as L
    os.makedirs(a.out, exist_ok=True)
    for path in files:
        img = cv2.imread(path)
        if img is None:
            continue
        cs = corners.get(os.path.basename(path)) if a.corners else None
        if cs is None and not a.corners:
            d = L.find(img)
            cs = d["corners"] if d["ok"] else None
        if cs is None:
            print(f"{path}: no board", flush=True)
            continue
        ps = read_scene(model, img, cs, a.square_mm, f=a.focal, device=a.device, table_mm=a.table_mm)
        stem = os.path.splitext(os.path.basename(path))[0]
        json.dump({"placement": placement(ps), "pieces": ps}, open(f"{a.out}/{stem}.json", "w"), indent=1)
        cv2.imwrite(f"{a.out}/{stem}.jpg", draw(img, cs, ps, f=a.focal, side=a.side), [cv2.IMWRITE_JPEG_QUALITY, 90])
        n = {k: sum(p["pose"] == k for p in ps) for k in ("standing", "lying")}
        print(f"{stem}: {n['standing']} standing ({sum(p['square'] is None for p in ps if p['pose'] == 'standing')} off the board), {n['lying']} lying", flush=True)
