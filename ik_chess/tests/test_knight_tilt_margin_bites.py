"""#261 guard: moving the held knight's 3 mm in-jaw tilt margin (bba506dd) from the arm to the knight must not weaken it for the KNIGHT.
A carry whose held knight passes between MIN_CLEAR (0.6 mm) and MIN_CLEAR + margin (3.6 mm) from a neighbour is refused; one where only an arm link is that
close (the gripper 3.1 mm from the h1 rook at the pick-up pose) is accepted. Mutation: IK_HELD_MARGIN_KNIGHT_MM=0 must fail the first test."""
import sys
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import motion as M  # noqa: E402


def _planner(held_clear):
    mo = object.__new__(M.Motion)
    mo.min_clear = 0.0006
    mo.w = SimpleNamespace(typ={"w_N_0": "N"})
    mo.held_clear = lambda qs6, held, rel: held_clear
    return mo


def _ok(mo, arm_and_knight_cl):
    extra = mo._held_margin("w_N_0")
    return mo.tilt_margin_ok(arm_and_knight_cl, None, "w_N_0", None, extra)


def test_the_knight_itself_between_0_6_and_3_6_mm_from_a_neighbour_is_refused():
    assert not _ok(_planner(held_clear=0.0020), arm_and_knight_cl=0.0020)      # knight 2.0 mm from a neighbour: inside the tilt margin
    assert not _ok(_planner(held_clear=0.0010), arm_and_knight_cl=0.0010)


def test_the_knight_with_the_full_margin_is_accepted():
    assert _ok(_planner(held_clear=0.0040), arm_and_knight_cl=0.0040)


def test_an_arm_link_alone_at_3_1_mm_is_accepted_but_0_5_mm_is_not():
    assert _ok(_planner(held_clear=0.0100), arm_and_knight_cl=0.0031)          # the gripper 3.1 mm from the rook, the knight far from everything
    assert not _ok(_planner(held_clear=0.0100), arm_and_knight_cl=0.0005)      # an arm link is still held to MIN_CLEAR
