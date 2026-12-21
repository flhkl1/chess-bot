"""Board state from the overhead AND the side camera, 2026-12-08 (Jack: "you must be using the overhead and side camera ... the board state
should be running continuously asynchronously").

Per camera, per frame:
  grid       Yuan's lattice finder (yuan-closed-loop/src/board/lattice.py) on the frame itself: the 8x8 playing area with pieces on it,
             so no stored camera pose is needed and a camera that was moved still works. Its 4 outer corners come in a cycle whose
             naming (which one is a1) is not decided by the finder.
  pieces     the PiecePose model (YOLO pose; classes P N B R Q K / p n b r q k, keypoints base + top). A piece's base lies on the board
             plane, so the grid's homography maps it straight to board coordinates and a square.
  naming     the 4 rotations of the corner cycle are all tried; the one whose pieces agree best with a reference position (the game's
             board, or the other camera) wins and is kept while the grid stays where it is.
Fusion: per square, each camera's detections vote with their confidence (type and colour), weighted per camera and per half of the
board (the side camera at the h-file sees all files; the overhead is reliable on Black's half in the evening light). Positions are scored
against the fused read: score(board) = sum over squares of the disagreement (missing / extra piece 1, wrong colour 1, wrong type 0.5).

  python board_state.py once --overhead IMG --side IMG [--fen FEN]     one read, printed
"""
from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, "/home/andrew/Desktop/chess/yuan-closed-loop/src/board")
import lattice  # noqa: E402

FILES = "abcdefgh"
BOARD_CORNERS = np.float32([[0, 0], [8, 0], [8, 8], [0, 8]])     # a1, h1, h8, a8 (outer corners, board squares)
LETTERS = "PNBRQKpnbrqk"


def sq_name(f, r):
    return f"{FILES[f]}{r + 1}"


def cycle_cw(C):
    """The 4 corners as a cycle in the order a1 -> h1 -> h8 -> a8 runs on screen for any camera above the board: counter-clockwise as
    a person sees the image (right, up, left), i.e. DECREASING atan2 angle with the image's y axis pointing down. (12-08: sorting by
    increasing angle read the whole board mirrored a <-> h, and rotations cannot undo a mirror.)"""
    c = C.mean(0)
    ang = np.arctan2(C[:, 1] - c[1], C[:, 0] - c[0])
    return C[np.argsort(-ang)]


def grids(img):
    """-> (list of 36 homographies board->img: the 4 namings of the corner cycle, each shifted by 0 / +-1 square in files and ranks;
    corners in image order) or (None, why)."""
    r = lattice.find(img)
    # 2026-12-19 (the rig moved to a sunlit room: the overhead's raw gray frame gave 0 board corners, "no lattice", at every
    # read; CLAHE 2.0 on 8x8 tiles gave 36 corners, 35 clear): when the frame as it is gives no usable lattice, the finder runs
    # once more on a local-contrast-equalized gray copy. The corners are in the same pixels; pieces are still read on the color frame
    if not r.get("ok") and r.get("corners") is None:
        g0 = img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        r2 = lattice.find(cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(g0))
        if r2.get("ok") or r2.get("corners") is not None:
            r = r2
    # 2026-12-20 (evening, the desk lamp beside the board: CLAHE 2.0 on 8x8 tiles also gave "no lattice" at every read, and the side
    # camera was off the USB bus, so no camera read the board): stronger local contrast, CLAHE 4.0 on 16x16 tiles, found the 8x8 area
    # (fix1220/board_now/quads.jpg)
    if not r.get("ok") and r.get("corners") is None:
        r3 = lattice.find(cv2.createCLAHE(clipLimit=4.0, tileGridSize=(16, 16)).apply(g0))
        if r3.get("ok") or r3.get("corners") is not None:
            r = r3
    # 2026-12-16: "position ambiguous" = the finder could not decide which 8x8 block of its lattice is the board (window margin
    # under 1.0; in the morning light most overhead and side reads, so the game waited minutes for any read). The +-1-square
    # hypotheses below and the naming by the pieces decide exactly that, so its best window is used instead of no read at all
    if not r.get("ok") and not (r.get("why") == "position ambiguous" and r.get("corners") is not None):
        return None, r.get("why")
    C = cycle_cw(np.asarray(r["corners"], float).astype(np.float32))
    Hs = [cv2.getPerspectiveTransform(BOARD_CORNERS, np.roll(C, -k, axis=0)) for k in range(4)]
    # 2026-12-16 (game1216a, morning daylight: the overhead's lattice finder framed the 8x8 area ONE RANK toward Black, the light
    # wood frame passing for a row of squares, so every piece read one square off and the game waited forever on 1.d4 e5): the
    # finder's window may sit up to one square off the playing area, so each naming is also tried shifted by one square in every
    # direction; name_grid keeps whichever agrees best with the reference position (a shifted window misplaces every piece)
    T = lambda dx, dy: np.array([[1, 0, dx], [0, 1, dy], [0, 0, 1]], float)
    Hs = [H @ T(dx, dy) for H in Hs for dx in (0, -1, 1) for dy in (0, -1, 1)]
    return Hs, C


def detect(img, model, conf=0.25, imgsz=1280):
    """-> [dict(letter, conf, base_px)] every piece PiecePose sees (no board needed yet)."""
    res = model.predict(img, imgsz=imgsz, conf=conf, iou=0.6, verbose=False, max_det=80)[0]
    if res.keypoints is None or len(res.boxes) == 0:
        return []
    kp = res.keypoints.xy.cpu().numpy()
    cls = res.boxes.cls.cpu().numpy().astype(int)
    cf = res.boxes.conf.cpu().numpy()
    return [dict(letter=res.names[int(c)], conf=float(p), base_px=k[0].astype(float)) for c, p, k in zip(cls, cf, kp)]


def on_squares(dets, H):
    """Detections -> {square: [(letter, conf, (u, v))]} through the homography H (board->img). (u, v) (2026-12-16): where the base
    stands, in squares from a1's outer corner (u along the files, v along the ranks: a1's center is (0.5, 0.5))."""
    Hinv = np.linalg.inv(H)
    out = {}
    for d in dets:
        xy = cv2.perspectiveTransform(np.float32([[d["base_px"]]]), Hinv)[0, 0]
        f, r = int(np.floor(xy[0])), int(np.floor(xy[1]))
        if 0 <= f < 8 and 0 <= r < 8:
            out.setdefault(sq_name(f, r), []).append((d["letter"], d["conf"], (float(xy[0]), float(xy[1]))))
    return out


def best_per_square(sqs):
    """{square: [(letter, conf)]} -> {square: (letter, conf)} the most confident detection on each square."""
    return {s: max(v, key=lambda t: t[1]) for s, v in sqs.items()}


def expected_map(fen):
    import chess
    b = chess.Board(fen)
    return {chess.square_name(s): p.symbol() for s, p in b.piece_map().items()}


def disagreement(read, exp):
    """read: {square: (letter, conf)}; exp: {square: letter}. Missing / extra piece 1, wrong colour 1, wrong type 0.5 (the wooden king
    and queen and some knights/bishops are easily swapped), all scaled by the read's confidence for extra/wrong pieces."""
    cost = 0.0
    for s in set(read) | set(exp):
        r, e = read.get(s), exp.get(s)
        if r is None:
            cost += 1.0
        elif e is None:
            cost += r[1]
        else:
            if r[0].isupper() != e.isupper():
                cost += r[1]
            elif r[0].upper() != e.upper():
                # 12-08: the wooden king and queen are read as each other all night (c8, d1, d4): that swap costs 0.1, other types 0.5
                cost += (0.1 if {r[0].upper(), e.upper()} == {"K", "Q"} else 0.5) * r[1]
    return cost


def name_grid(dets, Hs, ref):
    """The naming of the corner cycle whose read agrees best with the reference position {square: letter}. -> (k, read, costs)."""
    reads = [best_per_square(on_squares(dets, H)) for H in Hs]
    costs = [disagreement(rd, ref) for rd in reads]
    k = int(np.argmin(costs))
    return k, reads[k], costs


def fuse(reads, weights):
    """reads: {cam: {square: (letter, conf[, (u, v)])}}; weights: {cam: fn(square) -> weight}. -> {square: (letter, score, votes, uv)}:
    per square the letter with the highest weighted confidence; 'votes' says which camera said what; uv (2026-12-16, user at the rig:
    after a missed grasp "it needs to find the rook and its position"): where that piece's base stands (on_squares' (u, v)), the
    weighted mean over the cameras that read that letter there, or None when none of them gave a position."""
    out = {}
    allsq = set().union(*[set(r) for r in reads.values()]) if reads else set()
    for s in allsq:
        tally, votes, pos = {}, {}, {}
        for cam, rd in reads.items():
            if s in rd:
                l, c = rd[s][:2]
                wt = c * weights[cam](s)
                tally[l] = tally.get(l, 0.0) + wt
                votes[cam] = (l, round(c, 2))
                if len(rd[s]) > 2 and rd[s][2] is not None and wt > 0:
                    pos.setdefault(l, []).append((wt, rd[s][2]))
        l = max(tally, key=tally.get)
        uv = None
        if pos.get(l):
            wsum = sum(w_ for w_, _ in pos[l])
            uv = (sum(w_ * p[0] for w_, p in pos[l]) / wsum, sum(w_ * p[1] for w_, p in pos[l]) / wsum)
        out[s] = (l, round(tally[l], 2), votes, uv)
    return out


def print_board(read, title=""):
    rows = [title] if title else []
    for r in range(7, -1, -1):
        rows.append(f"  {r + 1} " + " ".join(read[sq_name(f, r)][0] if sq_name(f, r) in read else "." for f in range(8)))
    rows.append("    a b c d e f g h")
    return "\n".join(rows)


def weights_default():
    """The side camera sits at the h-file and sees the whole board; the overhead misses White's light pieces in the evening light, so it
    counts fully on ranks 5-8 and half on ranks 1-4."""
    # 2026-12-16 (game1216a, morning daylight): the overhead read White's pawn on h3 right (P 0.85) and the side camera read it black
    # (p 0.72); at half weight the overhead lost, Bxh3 became a candidate next to the person's Bxf3 and the game waited 8+ minutes.
    # In daylight the overhead sees White's pieces, so both cameras count fully and the more confident reading wins.
    # (The evening rule, overhead at half weight on ranks 1-4: CL_OVERHEAD_LOW_HALF=1.)
    # 2026-12-19 (the rig moved: the side camera now sits at Black's a-file corner, looking across the window light; at the start
    # position it read 12 of 32 pieces with the wrong color, the overhead 30 of 32 right, only its queens as kings): CL_SIDE_WEIGHT
    # (default 1) scales the side camera's votes; at 0.3 it fills in only where the overhead has no reading
    sw = float(os.environ.get("CL_SIDE_WEIGHT", "1.0"))
    if os.environ.get("CL_OVERHEAD_LOW_HALF") == "1":
        return {"side": lambda s: sw, "overhead": lambda s: 1.0 if int(s[1]) >= 5 else 0.5}
    return {"side": lambda s: sw, "overhead": lambda s: 1.0}


def read_board(frames, model, ref_fen, state=None):
    """frames: {cam: BGR image}. ref_fen: the position the cameras are named against (the game's board). state: the per-camera naming
    kept between calls ({cam: dict(k, corners)}); a camera whose grid moved by more than 15 px is named again.
    -> dict(fused, per_cam, naming, why)."""
    state = state if state is not None else {}
    ref = expected_map(ref_fen)
    per_cam, why = {}, {}
    for cam, img in frames.items():
        g, C = grids(img)
        if g is None:
            why[cam] = f"no grid: {C}"
            continue
        dets = detect(img, model)
        st = state.get(cam)
        if st is not None and np.max(np.abs(np.asarray(st["corners"]) - C)) < 15:
            k = st["k"]
            read = best_per_square(on_squares(dets, g[k]))
        else:
            k, read, costs = name_grid(dets, g, ref)
            why[cam] = f"named the grid: rotation {k} (disagreement per rotation {[round(c, 1) for c in costs]})"
        state[cam] = dict(k=k, corners=C.tolist())
        per_cam[cam] = read
    fused = fuse(per_cam, weights_default())
    return dict(fused=fused, per_cam=per_cam, naming=state, why=why)


def rank_positions(fused, fen):
    """The current position and the position after each legal move, scored against the fused read (lower = better).
    -> [(cost, uci or None, fen)] best first."""
    import chess
    b = chess.Board(fen)
    read = {s: (v[0], min(1.0, v[1])) for s, v in fused.items()}
    out = [(disagreement(read, expected_map(b.fen())), None, b.fen())]
    for mv in b.legal_moves:
        if mv.promotion not in (None, chess.QUEEN):
            continue
        b2 = b.copy(stack=False)
        b2.push(mv)
        out.append((disagreement(read, expected_map(b2.fen())), mv.uci(), b2.fen()))
    out.sort(key=lambda t: t[0])
    return out


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["once"])
    ap.add_argument("--overhead", default=None)
    ap.add_argument("--side", default=None)
    ap.add_argument("--fen", default="rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1")
    ap.add_argument("--weights", default="/home/andrew/Desktop/chess/yuan-closed-loop/weights/pose_v2_set42.pt")
    a = ap.parse_args()
    from ultralytics import YOLO
    model = YOLO(a.weights)
    frames = {k: cv2.imread(v) for k, v in (("overhead", a.overhead), ("side", a.side)) if v}
    t0 = time.time()
    r = read_board(frames, model, a.fen)
    for cam, rd in r["per_cam"].items():
        print(print_board(rd, f"{cam}:"))
    print(print_board(r["fused"], "fused:"))
    print("why:", json.dumps(r["why"], indent=1))
    top = rank_positions(r["fused"], a.fen)[:4]
    print("positions, best first:", [(round(c, 2), m) for c, m, _ in top], f"({time.time() - t0:.1f} s)")
