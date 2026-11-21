import chess
import numpy as np
import pytest

from real import perception as P
from real.tests.test_boardlayout import make_model

cv2 = pytest.importorskip("cv2")


def camera():
    from board_geometry import Camera
    f = 900.0
    K = np.array([[f, 0, 640], [0, f, 360], [0, 0, 1.0]])
    T = np.eye(4)
    T[:3, :3] = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1.0]])
    T[:3, 3] = [0, 232, 600]
    return Camera("overhead", K, np.zeros(5), T)


def render(cam, bm, board, hand=False):
    img = np.full((720, 1280, 3), 90, np.uint8)
    for s in range(64):
        c = bm.square_center(chess.square_name(s))
        px = cam.project(c[None], distort=False)[0]
        light = (chess.square_file(s) + chess.square_rank(s)) % 2 == 1
        half = int(0.5 * bm.square_mm * 900 / 600)
        cv2.rectangle(img, (int(px[0]) - half, int(px[1]) - half), (int(px[0]) + half, int(px[1]) + half),
                      (200, 200, 200) if light else (60, 90, 60), -1)
    for s, pc in board.piece_map().items():
        c = bm.square_center(chess.square_name(s))
        px = cam.project(c[None], distort=False)[0]
        col = (250, 250, 250) if pc.color else (10, 10, 10)
        cv2.circle(img, (int(px[0]), int(px[1])), int(0.3 * bm.square_mm * 900 / 600), col, -1)
    return img


@pytest.fixture(scope="module")
def setup():
    bm = make_model("black", cx=0.0, cy=232.0, yaw_files=180.0, z=0.0)
    cam = camera()
    return bm, cam, P.SquareView(cam, bm, height_mm=10)


@pytest.mark.parametrize("fen,uci", [
    (chess.STARTING_FEN, "e2e4"),
    ("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2", "e4d5"),                       # capture
    ("r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1", "e1g1"),                                              # castling
    ("rnbqkbnr/ppp1p1pp/8/3pPp2/8/8/PPPP1PPP/RNBQKBNR w KQkq f6 0 3", "e5f6"),                     # en passant
])
def test_diff_reader_finds_human_move(setup, fen, uci):
    bm, cam, view = setup
    b = chess.Board(fen)
    mv = chess.Move.from_uci(uci)
    before = render(cam, bm, b)
    b2 = b.copy()
    b2.push(mv)
    after = render(cam, bm, b2)
    got, margin, ranked = P.infer_move_from_diff(b, P.square_change_scores(before, after, view))
    assert got == mv, ranked[:3]
    ok, unexp, miss = P.verify_robot_move(b, mv, P.square_change_scores(before, after, view))
    assert ok, (unexp, miss)


def test_verify_detects_a_missed_move_and_a_knocked_piece(setup):
    bm, cam, view = setup
    b = chess.Board()
    mv = chess.Move.from_uci("e2e4")
    before = render(cam, bm, b)
    s = P.square_change_scores(before, before, view)                 # nothing moved
    ok, unexp, miss = P.verify_robot_move(b, mv, s)
    assert not ok and set(miss) == {"e2", "e4"}
    b2 = b.copy(); b2.push(mv); b2.remove_piece_at(chess.D2)         # robot also knocked off d2
    ok, unexp, miss = P.verify_robot_move(b, mv, P.square_change_scores(before, render(cam, bm, b2), view))
    assert not ok and "d2" in unexp


def test_brightness_change_is_not_a_move(setup):
    bm, cam, view = setup
    img = render(cam, bm, chess.Board())
    s = P.square_change_scores(img, (img * 0.8).astype(np.uint8), view)
    assert s.max() < 6


def test_rules_layer_scoring():
    b = chess.Board()
    mv = chess.Move.from_uci("g1f3")
    b2 = b.copy(); b2.push(mv)
    probs = np.full((64, 13), 0.02)
    probs[np.arange(64), P.board_labels(b2)] = 0.9
    got, margin, _ = P.score_moves(b, probs)
    assert got == mv and margin > 3
    reader = P.ProbsMoveReader(lambda f: probs)
    assert reader.read(b, None)[2]


def test_keyboard_parse():
    b = chess.Board()
    assert P.parse_move(b, "e4") == chess.Move.from_uci("e2e4")
    with pytest.raises(ValueError):
        P.parse_move(b, "e5")
    answers = iter(["zz", "Nf3"])
    km = P.KeyboardMoves(lambda p: next(answers), lambda *_: None)
    assert km.ask(b) == chess.Move.from_uci("g1f3")
