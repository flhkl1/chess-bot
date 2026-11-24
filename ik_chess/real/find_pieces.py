"""Find and identify the pieces on the board from the two calibrated fixed cameras (no learned model).

Both cameras are compared with an empty-board reference (same locked exposure); a voxel column over every square is kept
where BOTH silhouettes cover it (visual hull), so a piece's square, its offset from the square centre and its height
come out in 3D. The type is the measured piece profile (calib/piece_profiles.json) closest in height and radius
profile; the colour is the brightness of the piece's silhouette in the overhead camera.

  python ik_chess/real/find_pieces.py                # grab both cameras now, print the pieces, write runs/find_<time>/
  python ik_chess/real/find_pieces.py --frames DIR   # use saved overhead.jpg / diagonal.jpg instead
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.boardlayout import layout_from_board_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.measure_pieces import masks  # noqa: E402
from board_geometry import Camera, load_board_model  # noqa: E402

VIEWS = ("overhead", "diagonal")
from real.white_balance import EXPOSURE  # noqa: E402,F401  (locked values the empty reference was taken with)


def open_camera(dev, tries=3):
    """A V4L2 camera by its /dev/v4l/by-id path or by the /dev/videoN it points to (some only open one way); None if
    neither works (usually: another program holds it)."""
    real = Path(str(dev)).resolve() if str(dev).startswith("/dev/") else None
    cands = ([int(real.name[5:])] if real is not None and real.name[5:].isdigit() else []) + [dev]
    for _ in range(tries):
        for d in cands:
            cap = cv2.VideoCapture(d, cv2.CAP_V4L2)
            if cap.isOpened():
                return cap
            cap.release()
        time.sleep(0.5)
    return None


def grab(cfg, out: Path):
    """Average 8 frames per fixed camera with exposure + white balance set explicitly (the C920 forgets its value),
    colour-corrected with calib/camera_color.json (white_balance.py)."""
    from real import white_balance as WB
    from real.camlock import cameras_for_run
    with cameras_for_run():
        _grab(cfg, out, WB)


def _grab(cfg, out, WB):
    out.mkdir(parents=True, exist_ok=True)
    wb = WB.load(cfg)
    for v, dev in (("overhead", cfg.cam_overhead), ("diagonal", cfg.cam_diagonal)):
        cap = open_camera(dev)
        if cap is None:
            raise SystemExit(f"cannot open the {v} camera ({dev}): another program holds it (the live view, LeLab or "
                             "another run?). Stop it and try again; nothing moved.")
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.cam_size[0]); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.cam_size[1])
        for _ in range(3):
            cap.read()
        WB.apply_controls(cap, v, wb)
        for _ in range(20):
            cap.read()
        fr = [f.astype(np.float32) for ok, f in (cap.read() for _ in range(8)) if ok]
        if not fr:
            cap.release()
            raise SystemExit(f"the {v} camera ({dev}) opened but gives no frames (busy?); nothing moved.")
        cap.release()
        cv2.imwrite(str(out / f"{v}.jpg"), WB.correct(np.mean(fr, 0).round().astype(np.uint8), v, wb))


def classify(height, radii, prof):
    """Nearest measured piece type: height (2 mm ~ 1 unit) + rms radius difference over the common slices (1.5 mm ~ 1)."""
    scores = {}
    for t, p in prof.items():
        r_ref = np.array(p["r"], float)
        n = min(len(r_ref), len(radii))
        r = np.array([x if x is not None else np.nan for x in radii[:n]], float)
        ok = np.isfinite(r)
        rms = float(np.sqrt(np.mean((r[ok] - r_ref[:n][ok]) ** 2))) if ok.any() else 3.0
        scores[t] = abs(height - p["h"] * 1000) / 2.0 + rms / 1.5
    best = sorted(scores, key=scores.get)
    return best[0], scores[best[1]] - scores[best[0]], scores


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--empty", default=None, help="empty-board reference frames (default calib/empty_ref)")
    ap.add_argument("--frames", default=None, help="saved frames to analyse instead of grabbing")
    ap.add_argument("--min_height", type=float, default=15.0, help="mm; shorter blobs (cables, shadows) are ignored")
    ap.add_argument("--out", default=None)
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--save_empty", action="store_true",
                    help="photograph the EMPTY board as the new reference (do this at the start of a session: lighting drifts)")
    a = ap.parse_args()

    cfg = Config.load(a.config)
    root = Path(cfg.board_model).parent
    if a.save_empty:
        d = Path(a.empty or root / "empty_ref")
        grab(cfg, d)
        (d / "README.txt").write_text(f"empty-board reference {time.strftime('%Y-%m-%d %H:%M')}, exposure {EXPOSURE}\n")
        print("saved the empty-board reference to", d)
        return
    bm = load_board_model(cfg.board_model)
    L = layout_from_board_model(bm, cfg.robot_color, cfg.setup, cfg.arm)
    cams = {c["name"]: Camera.from_dict(c) for c in json.load(open(cfg.extrinsics_overhead))}
    prof = json.load(open(root / "piece_profiles.json"))["measured"]
    out = Path(a.out or Path("runs") / f"find_{time.strftime('%Y%m%d_%H%M%S')}")
    if a.frames:
        frames_dir = Path(a.frames)
    else:
        grab(cfg, out)
        frames_dir = out
    empty_dir = Path(a.empty or root / "empty_ref")
    top, S = L.board_top * 1000.0, L.square * 1000.0
    names = [f + r for r in "12345678" for f in "abcdefgh"]

    M, imgs = {}, {}
    for v in VIEWS:
        e = cv2.imread(str(empty_dir / f"{v}.jpg")); f = cv2.imread(str(frames_dir / f"{v}.jpg"))
        imgs[v] = f
        valid = np.zeros(e.shape[:2], np.uint8)         # the board itself (pieces are a small part: the fit is trimmed)
        for n in names:
            c = L.square_xy(n) * 1000.0
            q = np.array([[c[0] + dx * 0.45 * S, c[1] + dy * 0.45 * S, top] for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
            cv2.fillPoly(valid, [np.round(cams[v].project(q)).astype(np.int32)], 1)
        M[v], thr = masks(e, f, valid.astype(bool))

    g = np.arange(-0.6 * S, 0.6 * S + 0.1, 1.0)
    zs = np.arange(0.5, 90.0, 1.0)
    GX, GY = np.meshgrid(g, g, indexing="ij")
    core = np.hypot(GX, GY) <= 0.3 * S

    def hull(c):
        P = np.stack([np.broadcast_to(c[0] + GX[..., None], (len(g), len(g), len(zs))),
                      np.broadcast_to(c[1] + GY[..., None], (len(g), len(g), len(zs))),
                      np.broadcast_to(top + zs[None, None, :], (len(g), len(g), len(zs)))], -1).reshape(-1, 3)
        keep = np.ones(len(P), bool)
        for v in VIEWS:
            uv = np.round(cams[v].project(P)).astype(int)
            h, w = M[v].shape
            ok = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
            hit = np.zeros(len(P), bool)
            hit[ok] = M[v][uv[ok, 1], uv[ok, 0]]
            keep &= hit
        return keep.reshape(len(g), len(g), len(zs))

    found = []
    for n in names:
        c0 = L.square_xy(n) * 1000.0
        V = hull(c0)
        low = V[:, :, 6:20].any(2)                                  # above the board shadow
        if low.sum() < 15:
            continue
        c = c0 + np.array([GX[low].mean(), GY[low].mean()])        # the piece's own centre, refined until it settles:
        for _ in range(6):                                          # a piece a square away only half-fits one window
            V = hull(c)
            low = V[:, :, 6:20].any(2)
            if low.sum() < 15:
                break
            step = np.array([GX[low].mean(), GY[low].mean()])
            c = c + step
            if np.linalg.norm(step) < 0.5:
                break
        V = hull(c)
        solid = V[core].sum(0) >= max(3, 0.08 * core.sum())
        hz = 0
        for k in range(len(zs)):
            if solid[k]:
                hz = k + 1
            elif k > 2 and not solid[min(k + 1, len(zs) - 1)]:
                break
        height = float(zs[hz - 1] + 0.5) if hz else 0.0
        if height < a.min_height:
            continue
        found.append(dict(square=n, centre_mm=c, height_mm=height, V=V))
        if a.debug:
            print(f"  hull candidate {n}: centre {np.round(c, 1)}, hull height {height:.1f}")
    # one piece can light up neighbouring squares' columns: keep the tallest per cluster of nearby centres
    pieces = []
    for p in sorted(found, key=lambda p: -p["height_mm"]):          # refined centres of one piece coincide
        if all(np.linalg.norm(p["centre_mm"] - q["centre_mm"]) > 0.5 * S for q in pieces):
            pieces.append(p)
    def axis_fit(c, height):
        """Refine a piece's (x, y): pieces are upright solids of revolution, so in each camera the silhouette's centre
        line is the projection of the vertical axis. Minimise, over (x, y), the distance (mm at the piece) between the
        projected axis and the silhouette midline, over heights 6 mm .. 80 % of the piece, in both views. (The 2-view
        hull itself is smeared away from each camera, ~36 mm for a 30 mm piece, so its centroid is biased.)"""
        zs_fit = np.arange(6.0, max(8.0, 0.8 * height), 2.0)

        def offsets(xy):
            out = []
            for v in VIEWS:
                cam, m = cams[v], M[v]
                h, w = m.shape
                for z in zs_fit:
                    X0 = np.array([xy[0], xy[1], top + z])
                    p0, p1 = cam.project(np.array([X0, X0 + [0, 0, 5.0]]))
                    ax = (p1 - p0) / max(np.linalg.norm(p1 - p0), 1e-9)
                    perp = np.array([-ax[1], ax[0]])
                    ts = np.arange(-80, 81)
                    pts = np.round(p0 + ts[:, None] * perp).astype(int)
                    inb = (pts[:, 0] >= 0) & (pts[:, 0] < w) & (pts[:, 1] >= 0) & (pts[:, 1] < h)
                    on = np.zeros(len(ts), bool); on[inb] = m[pts[inb, 1], pts[inb, 0]]
                    if not on.any():
                        out.append(80.0)
                        continue
                    idx = np.flatnonzero(on)                              # the run nearest the projected axis
                    k = idx[np.argmin(np.abs(ts[idx]))]
                    lo = k
                    while lo > 0 and on[lo - 1]:
                        lo -= 1
                    hi = k
                    while hi < len(ts) - 1 and on[hi + 1]:
                        hi += 1
                    mid_px = 0.5 * (ts[lo] + ts[hi])
                    out.append(mid_px * np.linalg.norm(X0 - cam.center) / cam.f)     # px -> mm at the piece
            return np.array(out)

        xy = np.array(c, float)
        for step in (6.0, 3.0, 1.5, 0.75, 0.4):                     # coordinate pattern search
            best = float(np.sum(offsets(xy) ** 2))
            improved = True
            while improved:
                improved = False
                for d in ((step, 0), (-step, 0), (0, step), (0, -step)):
                    cand = xy + d
                    val = float(np.sum(offsets(cand) ** 2))
                    if val < best:
                        xy, best, improved = cand, val, True
        return xy, float(np.sqrt(best / max(1, len(offsets(xy)))))

    def axis_height_and_radii(xy):
        """Top of the piece: highest z on the vertical axis inside BOTH silhouettes (continuous from the base); radius
        per 5 mm slice: the narrower view's silhouette half-width at that height."""
        heights, widths = [], []
        top_z = 0.0
        for z in np.arange(1.0, 90.0, 1.0):
            X0 = np.array([xy[0], xy[1], top + z])
            inside, wz = True, np.inf
            for v in VIEWS:
                cam, m = cams[v], M[v]
                p0, p1 = cam.project(np.array([X0, X0 + [0, 0, 5.0]]))
                ax = (p1 - p0) / max(np.linalg.norm(p1 - p0), 1e-9); perp = np.array([-ax[1], ax[0]])
                ts = np.arange(-80, 81)
                pts = np.round(p0 + ts[:, None] * perp).astype(int)
                h, w = m.shape
                inb = (pts[:, 0] >= 0) & (pts[:, 0] < w) & (pts[:, 1] >= 0) & (pts[:, 1] < h)
                on = np.zeros(len(ts), bool); on[inb] = m[pts[inb, 1], pts[inb, 0]]
                px = np.round(p0).astype(int)                  # inside = any mask pixel within 2 px of the axis point
                win = m[max(0, px[1] - 2):px[1] + 3, max(0, px[0] - 2):px[0] + 3]
                if not win.any():
                    inside = False
                    break
                lo = hi = 80
                while lo > 0 and on[lo - 1]:
                    lo -= 1
                while hi < len(ts) - 1 and on[hi + 1]:
                    hi += 1
                wz = min(wz, (hi - lo + 1) * np.linalg.norm(X0 - cam.center) / cam.f)
            if not inside:
                if z > 4:
                    break
                continue
            top_z = z
            widths.append((z, wz))
        radii = []
        for k in range(int(np.ceil(top_z / 5.0))):
            ws = [w_ for z_, w_ in widths if 5 * k <= z_ < 5 * k + 5]
            radii.append(float(np.median(ws)) / 2 if ws else None)
        return top_z + 0.5, radii

    results = []
    for p in pieces:
        # seeds: the hull point and the centres of the 3x3 squares around it (the hull point can sit 20 mm off)
        f0, r0 = "abcdefgh".index(p["square"][0]), int(p["square"][1])
        seeds = [np.array(p["centre_mm"], float)] + [L.square_xy("abcdefgh"[f] + str(r)) * 1000.0
                                                     for f in range(max(0, f0 - 1), min(8, f0 + 2))
                                                     for r in range(max(1, r0 - 1), min(8, r0 + 1) + 1)]
        fits = [axis_fit(sd, p["height_mm"]) for sd in seeds]
        p["centre_mm"], p["axis_rms_mm"] = min(fits, key=lambda f: f[1])
        p["height_mm"], p["radii"] = axis_height_and_radii(p["centre_mm"])
        if a.debug:
            print(f"  candidate from {p['square']}: axis xy {np.round(p['centre_mm'], 1)}, axis-fit rms {p['axis_rms_mm']:.1f} mm, height {p['height_mm']:.1f}")
    merged = []                                                    # hull smears can yield two candidates per piece
    for p in sorted(pieces, key=lambda p: p["axis_rms_mm"]):
        if p["height_mm"] >= a.min_height and all(np.linalg.norm(p["centre_mm"] - q["centre_mm"]) > 0.5 * S for q in merged):
            merged.append(p)
    pieces = merged
    for p in pieces:
        c, V = p["centre_mm"], hull(p["centre_mm"])
        sq = L.square_of_xy(c / 1000.0) or p["square"]
        radii = p["radii"]
        typ, margin, scores = classify(p["height_mm"], radii, prof)
        # colour: overhead pixels of the hull above 5 mm (no board shadow)
        pts = np.stack([c[0] + GX[..., None] + 0 * zs, c[1] + GY[..., None] + 0 * zs, top + zs + 0 * GX[..., None]], -1)[V]
        pts = pts[pts[:, 2] > top + 5]
        uv = np.round(cams["overhead"].project(pts)).astype(int) if len(pts) else np.zeros((0, 2), int)
        gray = cv2.cvtColor(imgs["overhead"], cv2.COLOR_BGR2GRAY)
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < gray.shape[1]) & (uv[:, 1] >= 0) & (uv[:, 1] < gray.shape[0])
        lum = float(np.median(gray[uv[ok, 1], uv[ok, 0]])) if ok.any() else float("nan")
        colour = "white" if lum > 110 else "black"
        off = c - L.square_xy(sq) * 1000.0
        results.append(dict(square=sq, piece=typ, colour=colour, height_mm=round(p["height_mm"], 1),
                            offset_mm=[round(float(off[0]), 1), round(float(off[1]), 1)],
                            centre_mm=[round(float(c[0]), 1), round(float(c[1]), 1)], brightness=round(lum, 0),
                            axis_fit_rms_mm=round(p["axis_rms_mm"], 2), radii_mm=[None if r is None else round(r, 1) for r in radii],
                            margin=round(float(margin), 2), scores={k: round(v, 2) for k, v in scores.items()}))
    out.mkdir(parents=True, exist_ok=True)
    (out / "pieces.json").write_text(json.dumps(results, indent=1))
    for r in results:
        print(f"{r['colour']} {r['piece']} on {r['square']}: {r['height_mm']} mm tall, {abs(r['offset_mm'][0]):.1f} / "
              f"{abs(r['offset_mm'][1]):.1f} mm off the square centre (x / y), type margin {r['margin']} "
              f"(next: {sorted(r['scores'], key=r['scores'].get)[1]})")
    if not results:
        print("no piece found")
    for v in VIEWS:                                       # overlay for checking
        vis = imgs[v].copy()
        vis[M[v]] = (0.5 * vis[M[v]] + [0, 0, 127]).astype(np.uint8)
        for r in results:
            c = r["centre_mm"]
            b, t = cams[v].project(np.array([[c[0], c[1], top], [c[0], c[1], top + r["height_mm"]]]))
            cv2.line(vis, tuple(int(x) for x in b), tuple(int(x) for x in t), (0, 255, 0), 2)
            cv2.putText(vis, f"{r['colour'][0]}{r['piece']} {r['square']}", (int(t[0]) + 6, int(t[1])),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imwrite(str(out / f"found_{v}.jpg"), vis)
    print("wrote", out / "pieces.json")


if __name__ == "__main__":
    main()
