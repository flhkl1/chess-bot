"""Reading the board with the overhead camera and the human's move.

Layers (use the first that is available; every automatic reading is CONFIRMED by the operator unless --no-confirm):
  1. SquareView + square_change_scores + infer_move_from_diff: hardware-light, image differencing of the 64 square
     footprints between the frame before and after the human moved (board_model.json + overhead extrinsics).
     Legal-move constraint: the move whose changed-square set best explains the image change wins.
  2. score_moves(board, probs13) + ProbsMoveReader: the rules layer of src/pieces/rules (issue #7): every legal move
     is scored by the log-likelihood of the new frame under per-square 13-class probabilities
     [P(empty), P(type)*P(white) x6, P(type)*P(black) x6]; argmax wins and the margin flags uncertainty. The
     classifier is a plug-in `frame -> (64, 13)` (the multiset ViT in src/pieces; it needs a GPU: run it through dibs).
  3. KeyboardMoves: the operator types the move (SAN or UCI). Always available, the default.
Verification of the robot's own move uses layer 1 (`verify_robot_move`)."""
from __future__ import annotations

import time
from dataclasses import dataclass

import chess
import numpy as np

SQ_NAMES = [chess.square_name(s) for s in range(64)]
PIECE_CH = "PNBRQKpnbrqk"


# ------------------------------------------------------------------------------------------------ geometry
class SquareView:
    """Pixel footprints of the 64 squares in one camera. cam: board_geometry.Camera; bm: BoardModel."""

    def __init__(self, cam, bm, height_mm=25.0, inner=0.8, size=None):
        import cv2
        self.cv2 = cv2
        self.polys = {}
        for name in SQ_NAMES:
            c = bm.square_center(name)
            f, r = np.array(bm.files_dir), np.array(bm.ranks_dir)
            h = 0.5 * inner * bm.square_mm
            pts = [c + sx * h * f + sy * h * r for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
            pts_hi = [p + height_mm * np.array(bm.normal) for p in pts]
            px = cam.project(np.array(pts + pts_hi), distort=True)
            hull = cv2.convexHull(px.astype(np.float32)).reshape(-1, 2)
            self.polys[name] = hull
        self.size = size

    def mask(self, name, shape):
        m = np.zeros(shape[:2], np.uint8)
        self.cv2.fillConvexPoly(m, self.polys[name].astype(np.int32), 1)
        return m.astype(bool)


def square_change_scores(before, after, view: SquareView) -> np.ndarray:
    """Mean absolute grey-level difference inside every square footprint, after matching the global brightness."""
    cv2 = view.cv2
    a = cv2.cvtColor(before, cv2.COLOR_RGB2GRAY).astype(np.float32)
    b = cv2.cvtColor(after, cv2.COLOR_RGB2GRAY).astype(np.float32)
    allm = np.zeros(a.shape, bool)
    for n in SQ_NAMES:
        allm |= view.mask(n, a.shape)
    b *= (a[allm].mean() + 1e-6) / (b[allm].mean() + 1e-6)
    a, b = cv2.GaussianBlur(a, (0, 0), 2.0), cv2.GaussianBlur(b, (0, 0), 2.0)
    d = np.abs(a - b)
    return np.array([float(d[view.mask(n, a.shape)].mean()) for n in SQ_NAMES])


def expected_changed(board: chess.Board, mv: chess.Move) -> set:
    s = {mv.from_square, mv.to_square}
    if board.is_en_passant(mv):
        s.add(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))
    if board.is_castling(mv):
        r = chess.square_rank(mv.from_square)
        if chess.square_file(mv.to_square) == 6:
            s |= {chess.square(7, r), chess.square(5, r)}
        else:
            s |= {chess.square(0, r), chess.square(3, r)}
    return s


def infer_move_from_diff(board: chess.Board, scores, thr=10.0):
    """-> (best_move | None, margin, ranked[(move, score)]). Score = sum over squares of +s_i/thr if expected to
    change else -s_i/thr clipped at the saturation of 2 (a changed square outside the move is evidence against)."""
    s = np.clip(np.asarray(scores, float) / thr, 0, 2.0)
    ranked = []
    for mv in board.legal_moves:
        ch = expected_changed(board, mv)
        idx = np.zeros(64, bool)
        idx[list(ch)] = True
        ranked.append((mv, float(np.minimum(s[idx], 1.0).sum() - s[~idx].sum() * 1.0)))
    ranked.sort(key=lambda x: -x[1])
    if not ranked:
        return None, 0.0, []
    margin = ranked[0][1] - (ranked[1][1] if len(ranked) > 1 else -9)
    return ranked[0][0], margin, ranked


def verify_robot_move(board_before: chess.Board, mv: chess.Move, scores, thr=10.0):
    """After the robot's move: exactly the expected squares changed? -> (ok, unexpected, missing)."""
    changed = {i for i, v in enumerate(scores) if v > thr}
    exp = expected_changed(board_before, mv)
    unexpected, missing = sorted(changed - exp), sorted(exp - changed)
    return (not unexpected and not missing), [SQ_NAMES[i] for i in unexpected], [SQ_NAMES[i] for i in missing]


def verify_views(board_before: chess.Board, mv: chess.Move, scores_by_cam: dict, hidden_by_cam: dict, thr=10.0):
    """After the robot's move, seen by several fixed cameras (2026-12-04, long arm: the parked arm hides most of the black half from the
    overhead camera; the diagonal one sees it). An expected square is missing when every camera that sees it (not hidden by the parked arm)
    saw no change; one that no camera sees is reported, not failed. An unexpected change counts only when at least two cameras see the square
    and all of them changed (a tall piece spills into the squares behind it, differently per camera; the wrist camera's cable moves).
    -> (ok, unexpected, missing, unseen)."""
    exp = expected_changed(board_before, mv)
    unexpected, missing, unseen = [], [], []
    for i in range(64):
        cams = [c for c in scores_by_cam if i not in hidden_by_cam.get(c, ())]
        ch = [float(scores_by_cam[c][i]) > thr for c in cams]
        if i in exp:
            if not cams:
                unseen.append(SQ_NAMES[i])
            elif not any(ch):
                missing.append(SQ_NAMES[i])
        elif len(cams) >= 2 and all(ch):
            unexpected.append(SQ_NAMES[i])
    return (not unexpected and not missing), unexpected, missing, unseen


def wait_still(grab, motion_thr=2.0, still_s=0.8, timeout=30.0, sleep=time.sleep):
    """Block until consecutive frames stop changing (the hand left); return the last frame."""
    import cv2
    prev, t_still, t0 = None, None, time.time()
    while time.time() - t0 < timeout:
        f = grab()
        g = cv2.GaussianBlur(cv2.cvtColor(f, cv2.COLOR_RGB2GRAY), (0, 0), 3).astype(np.float32)
        if prev is not None and np.abs(g - prev).mean() < motion_thr:
            t_still = t_still or time.time()
            if time.time() - t_still >= still_s:
                return f
        else:
            t_still = None
        prev = g
        sleep(0.1)
    raise TimeoutError("the board never became still (something keeps moving in the overhead view)")


# ------------------------------------------------------------------------------------------------ rules layer
def board_labels(board: chess.Board) -> np.ndarray:
    """(64,) index into the 13 classes: 0 empty, 1..6 white PNBRQK, 7..12 black pnbrqk."""
    out = np.zeros(64, int)
    for sq, pc in board.piece_map().items():
        out[sq] = 1 + PIECE_CH.index(pc.symbol())
    return out


def score_moves(board: chess.Board, probs13: np.ndarray, eps=1e-4):
    """Rules layer: log-likelihood of the observed frame under each legal move. probs13: (64,13)."""
    lp = np.log(np.clip(np.asarray(probs13, float), eps, 1.0))
    ranked = []
    for mv in board.legal_moves:
        b2 = board.copy(stack=False)
        b2.push(mv)
        ranked.append((mv, float(lp[np.arange(64), board_labels(b2)].sum())))
    ranked.sort(key=lambda x: -x[1])
    margin = ranked[0][1] - ranked[1][1] if len(ranked) > 1 else float("inf")
    return ranked[0][0], margin, ranked


class ProbsMoveReader:
    """`classifier(frame) -> (64, 13)` plug-in, e.g. a wrapper over src/pieces/rules (GPU: submit through dibs)."""

    def __init__(self, classifier, min_margin=3.0):
        self.classifier, self.min_margin = classifier, min_margin

    def read(self, board, frame):
        mv, margin, _ = score_moves(board, self.classifier(frame))
        return mv, margin, margin >= self.min_margin


def board_corners_px(cam, bm, distort=True) -> np.ndarray:
    """(4, 2) pixels of the playing-area corners a1, h1, h8, a8 in the RAW camera image (board_geometry.Camera model)."""
    X = np.array([bm.corners_mm[n] for n in ("a1", "h1", "h8", "a8")], float)
    return cam.project(X, distort=distort)


def expected_labels(board: chess.Board, mv: chess.Move) -> np.ndarray:
    b2 = board.copy(stack=False)
    b2.push(mv)
    return board_labels(b2)


def uncertain_squares(post, labels, thr=0.85, limit=6):
    """Squares whose probability of the EXPECTED content is below `thr`, worst first (these get a wrist look). The
    ranking is the calibrated-uncertainty one of src/pieces/probe/core.py applied to the expected board."""
    p_exp = np.asarray(post)[np.arange(64), labels]
    idx = [int(i) for i in np.argsort(p_exp) if p_exp[i] < thr][:limit]
    return [SQ_NAMES[i] for i in idx]


def apply_occupancy(post, occ: dict):
    """Fold wrist-camera occupancy looks (square name -> True/False/None) into the posterior: occupied removes the
    'empty' class, empty makes the square empty. Types are untouched (the wrist look measures occupancy only)."""
    p = np.array(post, float)
    for name, o in occ.items():
        if o is None:
            continue
        i = chess.parse_square(name)
        if o:
            p[i, 0] = 1e-6
        else:
            p[i, :] = 1e-6
            p[i, 0] = 1.0
        p[i] /= p[i].sum()
    return p


class RecogniserMoveReader:
    """The piece recogniser + rules layer. read(board, frame) -> dict(move, margin, ok, post, uncertain)."""

    def __init__(self, recogniser, corners_px, min_margin=3.0, thr=0.85, limit=6):
        self.rec, self.corners, self.min_margin, self.thr, self.limit = recogniser, corners_px, min_margin, thr, limit

    def read(self, board, frame, post=None):
        post = self.rec(frame, self.corners) if post is None else post
        mv, margin, ranked = score_moves(board, post)
        return dict(move=mv, margin=margin, ok=margin >= self.min_margin, post=post, ranked=ranked,
                    uncertain=uncertain_squares(post, expected_labels(board, mv), self.thr, self.limit) if mv else [])


class DiffMoveReader:
    def __init__(self, view: SquareView, before_frame, thr=10.0, min_margin=1.0):
        self.view, self.before, self.thr, self.min_margin = view, before_frame, thr, min_margin

    def read(self, board, frame):
        mv, margin, _ = infer_move_from_diff(board, square_change_scores(self.before, frame, self.view), self.thr)
        return mv, margin, margin >= self.min_margin


# ------------------------------------------------------------------------------------------------ keyboard
def parse_move(board: chess.Board, text: str) -> chess.Move:
    t = text.strip()
    for f in (board.parse_san, board.parse_uci):
        try:
            mv = f(t)
            if mv in board.legal_moves:
                return mv
        except ValueError:
            pass
    raise ValueError(f"'{text}' is not a legal move here (try e.g. e7e5 or Nf6)")


@dataclass
class KeyboardMoves:
    input_fn: callable = input
    out: callable = print

    def ask(self, board: chess.Board, prompt="Your move (SAN or UCI, 'q' to stop): ", suggestion=None):
        while True:
            txt = self.input_fn(prompt + (f"[Enter = {board.san(suggestion)}] " if suggestion else ""))
            if not txt.strip() and suggestion is not None:
                return suggestion
            if txt.strip().lower() in ("q", "quit"):
                return None
            try:
                return parse_move(board, txt)
            except ValueError as e:
                self.out(str(e))
