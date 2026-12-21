"""WristServo's looks away from the target (controller.py): the camera over the piece (nadir_look), toward the board center
(inward_look), over a placed piece (read_from_above). Each one moves the arm there, and the first two move it back.

2026-12-21 (game1220c, 27. Bxe6#): the nadir look over the bishop on d5 measured the TCP there, about 45 mm from the grasp,
and came back. Every look after it found no board, so the pick took that old TCP for where the jaw closed ("v in the jaw
+41.5 mm"). Each of the 10 places then asked for 66 mm against the 60 mm limit and stopped. Until a look measures it again,
the TCP is the last measurement moved by every move commanded since, as servo and move_side already do."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "closed_loop"))
pytest.importorskip("torch")      # controller imports perceive, which needs torch and cv2
pytest.importorskip("cv2")
import controller as C  # noqa: E402

HOVER = np.array([0.010, 0.020])        # where the TCP stands at the start (board frame, m)
CAM = np.array([0.0, 0.044])            # the wrist camera, beside the TCP


class World:
    def __init__(self):
        self.moves = []

    def move_tcp(self, xy, z):
        self.moves.append(np.asarray(xy, float).copy())

    def expect_offset(self, d, back=False):
        pass


def T_at(xy, z=0.1):
    T = np.eye(4)
    T[:2, 3] = xy
    T[2, 3] = z
    return T


def servo(sees_board, piece=HOVER):
    """A WristServo with only what the looks away use. Its looks measure the TCP exactly where it was commanded, or (sees_board
    False) find no board and, like the real look, leave last_T_tcp alone."""
    s = object.__new__(C.WristServo)
    s.c = C.LoopConfig()
    s.w = World()
    s.trusted, s.letter = True, "B"
    s.cmd_xy, s.cmd_dz = HOVER.copy(), 0.0
    s.piece_est = np.asarray(piece, float).copy()
    s.piece_obs, s.piece_reads, s.log = [], [], []
    s.piece_locked, s.moved_since_look, s.last_read = False, False, None
    s.last_T_tcp = T_at(HOVER)                       # measured at the start
    s.predict_cam = lambda: T_at(np.asarray(s.cmd_xy, float) + CAM)

    def look(tag, piece=False, read=False):
        s.last_read = None
        if not sees_board:
            return None, None
        s.last_T_tcp = T_at(s.cmd_xy)
        return s.last_T_tcp, (np.asarray(s.piece_est, float).copy() if piece else None)

    def servo_(target_fn, z, tag, tries=3, **kw):    # one look, no correction
        T, _ = look(f"{tag}0")
        return T

    s.look, s.servo, s.update_piece = look, servo_, (lambda pc: None)
    return s


@pytest.mark.parametrize("sees_board", [True, False])
def test_nadir_look_leaves_the_tcp_where_the_arm_came_back_to(sees_board):
    s = servo(sees_board)
    s.nadir_look(0.1)
    assert len(s.w.moves) == 2 and np.linalg.norm(s.w.moves[0] - HOVER) > 0.02     # it went over the piece and back
    assert np.allclose(s.cmd_xy, HOVER)
    assert np.allclose(s.last_T_tcp[:2, 3], HOVER, atol=1e-9)


@pytest.mark.parametrize("sees_board", [True, False])
def test_inward_look_leaves_the_tcp_where_the_arm_came_back_to(sees_board):
    s = servo(sees_board)
    s.inward_look(lambda: np.array([0.15, 0.0]), 0.1, "phover")      # an h-file square: the look goes 40 mm toward the center
    assert len(s.w.moves) == 2 and np.linalg.norm(s.w.moves[0] - HOVER) == pytest.approx(0.040)
    assert np.allclose(s.last_T_tcp[:2, 3], s.cmd_xy, atol=1e-9)


def test_read_from_above_without_a_board_still_moves_the_tcp():
    s = servo(False, piece=HOVER + np.array([0.0, 0.08]))
    s.read_from_above(0.12, HOVER)
    assert len(s.w.moves) == 1
    assert np.allclose(s.last_T_tcp[:2, 3], s.cmd_xy, atol=1e-9)
