"""Piece recogniser on REAL photos (the Fenit set with ground-truth corners): accuracy, CPU time, and the rules layer
reading a real move from two real frames. Skipped if the checkpoint or the frames are not on this machine."""
import json
import os
import time
from pathlib import Path

import chess
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
pytest.importorskip("torch")
from real import perception as P
from real.recogniser import TEAM_CKPT, PieceRecogniser

FENIT = Path(os.environ.get("IK_FENIT_DIR", "/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/data/pieces/stress/fenit"))
CKPT = os.environ.get("IK_PIECE_CKPT", TEAM_CKPT)
pytestmark = pytest.mark.skipif(not (FENIT / "gt_all.json").exists() or not Path(CKPT).exists(), reason="real frames/checkpoint missing")


def one_move_pairs(G, limit=4):
    boards = {}
    for k in sorted(G):
        b = chess.Board(None)
        b.set_board_fen(k.replace("_", "/").split()[0])
        boards[k] = b
    keys = list(boards)
    out = []
    for i, a in enumerate(keys):
        for b in keys:
            if a == b:
                continue
            d = sum(boards[a].piece_at(s) != boards[b].piece_at(s) for s in range(64))
            if not 2 <= d <= 4:
                continue
            for turn in (chess.WHITE, chess.BLACK):
                A = boards[a].copy()
                A.turn = turn
                A.castling_rights = A.clean_castling_rights()
                for mv in A.legal_moves:
                    A2 = A.copy()
                    A2.push(mv)
                    if A2.board_fen() == boards[b].board_fen():
                        out.append((a, b, A, mv))
            if len(out) >= limit:
                return out
    return out


@pytest.fixture(scope="module")
def rec():
    from real.recogniser import LocalNet
    return PieceRecogniser(LocalNet(CKPT, threads=4))


@pytest.fixture(scope="module")
def G():
    return json.loads((FENIT / "gt_all.json").read_text())["gt"]


def frame(k):
    return cv2.cvtColor(cv2.imread(str(FENIT / "img" / f"{k}.jpg")), cv2.COLOR_BGR2RGB)


def test_cpu_inference_time_and_accuracy_on_real_frames(rec, G):
    keys = sorted(G)[:3]
    accs, secs = [], []
    for k in keys:
        g = G[k]
        post = rec(frame(k), g["corners"], g["f"])
        secs.append(rec.last_seconds)
        y = np.array(g["y"])
        accs.append(float((post.argmax(1) == y).mean()))
        assert post.shape == (64, 13) and np.allclose(post.sum(1), 1, atol=1e-5)
    print(f"CPU: {np.mean(secs):.1f} s per frame (max {max(secs):.1f}), square accuracy {np.mean(accs):.3f}")
    assert np.mean(accs) > 0.9
    assert max(secs) < 15.0          # generous: the laptop and CI differ; the measured number is printed above


def test_rules_layer_reads_a_real_move_from_a_real_frame(rec, G):
    pairs = one_move_pairs(G)
    assert pairs, "no one-move pair found in the Fenit names"
    hit = 0
    for a, b, A, mv in pairs:
        g = G[b]
        rd = P.RecogniserMoveReader(rec, np.array(g["corners"]))
        post = rec(frame(b), g["corners"], g["f"])
        r = rd.read(A, None, post)
        hit += r["move"] == mv
        print(f"{A.san(mv):6s} read as {A.san(r['move']) if r['move'] else '?':6s} margin {r['margin']:.1f} uncertain {r['uncertain']}")
    assert hit >= len(pairs) - 1


def test_uncertain_squares_and_wrist_occupancy_fold():
    b = chess.Board()
    mv = chess.Move.from_uci("e2e4")
    lab = P.expected_labels(b, mv)
    post = np.full((64, 13), 0.01)
    post[np.arange(64), lab] = 0.9
    post /= post.sum(1, keepdims=True)
    assert P.uncertain_squares(post, lab) == []
    post[chess.E4] = 0.01
    post[chess.E4, 0] = 0.9            # the model believes e4 is empty
    post[chess.E4] /= post[chess.E4].sum()
    unc = P.uncertain_squares(post, lab)
    assert unc == ["e4"]
    fixed = P.apply_occupancy(post, {"e4": True})
    assert fixed[chess.E4, 0] < 1e-3 and np.allclose(fixed.sum(1), 1)
    assert P.score_moves(b, fixed)[0] == mv
