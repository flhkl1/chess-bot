"""Measure the piece set from the two calibrated fixed cameras (no assumption that pieces scale with the board).

Inputs: an EMPTY-board frame and a frame with pieces on known squares (default: the start position), from both the
overhead and the diagonal camera, cameras and board unmoved in between. Per camera the difference to the empty frame
gives each piece's silhouette (its bounding box comes with it).
- Height: visual hull. A voxel column over each occupied square (1 mm voxels) is kept where BOTH silhouettes cover it;
  the piece top is the highest slice, connected to the base, whose kept area near the square centre is still solid.
  A neighbour that overlaps in one view is carved away by the other.
- Width profile: in each view, at every height on the square's vertical axis, the silhouette's extent across the
  projected axis, converted to mm at that point's distance; the narrower of the two views (overlaps only widen).
- Per piece type: medians over all instances -> height and radius every 5 mm (the planner's profile format).
Writes calib/piece_profiles.json (piece set "measured") and overlays for checking.

  python ik_chess/real/measure_pieces.py --empty DIR_WITH_EMPTY_JPGS --pieces DIR_WITH_PIECE_JPGS [--fen FEN] --out calib
"""
import argparse
import json
import sys
from pathlib import Path

import chess
import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.boardlayout import layout_from_board_model  # noqa: E402
from real.config import Config  # noqa: E402
from board_geometry import Camera, load_board_model  # noqa: E402

TYPES = {chess.PAWN: "pawn", chess.KNIGHT: "knight", chess.BISHOP: "bishop", chess.ROOK: "rook", chess.QUEEN: "queen",
         chess.KING: "king"}
VIEWS = ("overhead", "diagonal")


def masks(empty, full, valid):
    """Silhouette mask: colour difference above a threshold set from the noise on the valid (piece-free) region.
    The piece frame is first matched to the empty frame per channel (gain + offset fitted on the valid region): a
    camera's auto-exposure can change between the two shots."""
    E = cv2.GaussianBlur(empty, (5, 5), 0).astype(np.float32)
    F = cv2.GaussianBlur(full, (5, 5), 0).astype(np.float32)
    for ch in range(3):
        f, e = F[..., ch][valid], E[..., ch][valid]
        use = np.ones(len(f), bool)
        for _ in range(3):                     # robust: refit without the worst 25 % (pieces leaning into the view)
            (gain, off), *_ = np.linalg.lstsq(np.c_[f[use], np.ones(use.sum())], e[use], rcond=None)
            res = np.abs(f * gain + off - e)
            use = res <= np.percentile(res, 75)
        F[..., ch] = F[..., ch] * gain + off
    d = np.linalg.norm(F - E, axis=2)
    dv = d[valid]
    med, mad = np.median(dv), np.median(np.abs(dv - np.median(dv)))
    thr = max(18.0, med + 8.0 * 1.4826 * mad)
    m = (d > thr).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    return m.astype(bool), thr


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--empty", required=True)
    ap.add_argument("--pieces", required=True)
    ap.add_argument("--fen", default=chess.STARTING_FEN)
    ap.add_argument("--layout", default=None, help="json {square: piece type} (one isolated piece per type); overrides --fen")
    ap.add_argument("--config", default=None)
    ap.add_argument("--out", default="calib")
    ap.add_argument("--zmax_mm", type=float, default=110.0)
    a = ap.parse_args()

    cfg = Config.load(a.config)
    bm = load_board_model(Path(cfg.board_model))
    L = layout_from_board_model(bm, cfg.robot_color, cfg.setup, cfg.arm)
    cams = {c["name"]: Camera.from_dict(c) for c in json.load(open(cfg.extrinsics_overhead))}
    top = L.board_top * 1000.0
    if a.layout:
        inv = {v: k for k, v in TYPES.items()}
        occ = {sq: chess.Piece(inv[t], chess.WHITE) for sq, t in json.load(open(a.layout)).items()}
        board = chess.Board(None)
        for sq, pc in occ.items():
            board.set_piece_at(chess.parse_square(sq), pc)
    else:
        board = chess.Board(a.fen)
        occ = {chess.square_name(s): board.piece_at(s) for s in chess.SQUARES if board.piece_at(s)}
    empty_sq = [chess.square_name(s) for s in chess.SQUARES if not board.piece_at(s)]
    S = L.square * 1000.0

    M, imgs = {}, {}
    for v in VIEWS:
        e = cv2.imread(str(Path(a.empty) / f"{v}.jpg")); f = cv2.imread(str(Path(a.pieces) / f"{v}.jpg"))
        imgs[v] = f
        # noise region: the empty squares' centres (no piece can stand there), small discs
        valid = np.zeros(e.shape[:2], np.uint8)
        for n in empty_sq:                               # whole empty squares (inset), both square colours
            c = L.square_xy(n) * 1000.0
            q = np.array([[c[0] + dx * 0.35 * S, c[1] + dy * 0.35 * S, top] for dx, dy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
            cv2.fillPoly(valid, [np.round(cams[v].project(q)).astype(np.int32)], 1)
        valid = valid.astype(bool)
        M[v], thr = masks(e, f, valid)
        print(f"{v}: silhouette threshold {thr:.1f}")

    # voxel grid relative to a square centre (mm)
    g = np.arange(-0.5 * S, 0.5 * S + 0.1, 1.0)
    zs = np.arange(0.5, a.zmax_mm, 1.0)
    GX, GY = np.meshgrid(g, g, indexing="ij")
    rr = np.hypot(GX, GY)
    per = {}
    for n, pc in occ.items():
        c0 = L.square_xy(n) * 1000.0
        c = c0
        for it in range(2):                                     # pass 1: square centre; pass 2: the piece's own centre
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
          V = keep.reshape(len(g), len(g), len(zs))
          low = V[:, :, 2:12].any(2)                            # the base region (2-12 mm up)
          if it == 0 and low.sum() >= 5:
              c = c0 + np.array([GX[low].mean(), GY[low].mean()])
        core = rr <= 0.30 * S                                   # a piece is solid around its axis
        area_core = V[core].sum(0)                              # kept voxels near the axis, per height
        solid = area_core >= max(3, 0.08 * core.sum())
        hz = 0
        for k in range(len(zs)):                                # top = last solid slice connected to the base
            if solid[k]:
                hz = k + 1
            elif k > 2 and not solid[k] and not solid[min(k + 1, len(zs) - 1)]:
                break
        height = float(zs[hz - 1] + 0.5) if hz else 0.0
        # width per height from each view: silhouette run across the projected axis, at that point's depth
        widths = []
        for z in np.arange(1.0, max(height, 1.0), 1.0):
            best = np.inf
            for v in VIEWS:
                cam = cams[v]
                X0 = np.array([c[0], c[1], top + z]); X1 = X0 + [0, 0, 5.0]
                p0, p1 = cam.project(np.array([X0, X1]))
                ax = (p1 - p0) / max(np.linalg.norm(p1 - p0), 1e-9)
                perp = np.array([-ax[1], ax[0]])
                ts = np.arange(-60, 61)
                pts = np.round(p0 + ts[:, None] * perp).astype(int)
                h_, w_ = M[v].shape
                inb = (pts[:, 0] >= 0) & (pts[:, 0] < w_) & (pts[:, 1] >= 0) & (pts[:, 1] < h_)
                on = np.zeros(len(ts), bool); on[inb] = M[v][pts[inb, 1], pts[inb, 0]]
                if not on[60]:
                    continue
                lo = 60
                while lo > 0 and on[lo - 1]:
                    lo -= 1
                hi = 60
                while hi < len(ts) - 1 and on[hi + 1]:
                    hi += 1
                depth = np.linalg.norm(X0 - cam.center)
                mm_per_px = depth / cam.f
                best = min(best, (hi - lo + 1) * mm_per_px)
            widths.append(best)
        per[n] = dict(type=TYPES[pc.piece_type], color="white" if pc.color else "black", height_mm=height,
                      offset_mm=[round(float(x), 1) for x in (c - c0)],
                      width_mm=[float(x) if np.isfinite(x) else None for x in widths])
    # aggregate per type
    prof = {}
    for t in TYPES.values():
        inst = [p for p in per.values() if p["type"] == t and p["height_mm"] > 5]
        if not inst:
            continue
        H = float(np.median([p["height_mm"] for p in inst]))
        r = []
        for k in range(int(np.ceil(H / 5.0))):
            zc = 5.0 * k + 2.5
            vals = [p["width_mm"][int(zc) - 1] for p in inst if int(zc) - 1 < len(p["width_mm"]) and p["width_mm"][int(zc) - 1]]
            r.append(round(float(np.median(vals)) / 2.0, 2) if vals else None)
        good = [x for x in r if x]
        r = [x if x else (good[-1] if good else 5.0) for x in r]
        hs = [p["height_mm"] for p in inst]
        prof[t] = dict(h=round(H / 1000.0, 4), r=r, mass=0.01, n=len(inst), h_spread_mm=[round(min(hs), 1), round(max(hs), 1)])
        print(f"{t:6s}: n={len(inst):2d} height {H:5.1f} mm (instances {min(hs):.1f}-{max(hs):.1f}), "
              f"radius every 5 mm: {r}")
    out = Path(a.out)
    (out / "piece_profiles.json").write_text(json.dumps({"measured": prof, "instances": per}, indent=1))
    print("wrote", out / "piece_profiles.json")
    for v in VIEWS:
        vis = imgs[v].copy()
        vis[M[v]] = (0.5 * vis[M[v]] + [0, 0, 127]).astype(np.uint8)
        for n, p in per.items():
            c = L.square_xy(n) * 1000.0 + np.array(p["offset_mm"])
            b, tp = cams[v].project(np.array([[c[0], c[1], top], [c[0], c[1], top + p["height_mm"]]]))
            cv2.line(vis, tuple(int(x) for x in b), tuple(int(x) for x in tp), (0, 255, 0), 2)
            cv2.circle(vis, tuple(int(x) for x in tp), 3, (0, 255, 255), -1)
        cv2.imwrite(str(out / f"pieces_{v}.jpg"), vis)


if __name__ == "__main__":
    main()
