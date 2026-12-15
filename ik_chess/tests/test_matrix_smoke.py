"""Matrix smoke (issue #167 item 3, guard): the sim must keep working across real piece sets, board sizes and both arms. One CI job per cell
(`pytest ik_chess/tests/test_matrix_smoke.py -k <cell>`); per cell four representative moves (pawn push, knight, capture, castle) are PLAYED by the real Player in a fresh world and the
harness invariants (simtest/: executed stream) are checked: move executed, joint limits, collision, neighbour clearance, release dip, bystanders undisturbed.
Sets are real and absolute (never scaled to the board). The cell parameters are the reach agent's scorecard cells (scripts/scorecard.py of PR #169: near gaps, risers, boards).
A known failure is marked strict-xfail in KNOWN with its issue; the cell is never dropped.  Run through dibs locally (about 1 GB per world)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simtest import Case, run_case  # noqa: E402

BOARDS = {   # square, border, hinge gap, board thickness (m)
    "team27": (0.02725, 0.015, 0.0021, 0.01352), "b35": (0.035, 0.015, 0.0, 0.012), "b45": (0.045, 0.020, 0.0, 0.015), "b57": (0.057, 0.025, 0.0, 0.020),
}
# cell: (arm, board, piece set, near gap m, base riser m)
CELLS = {
    "stock-team27-measured": ("stock", "team27", "measured", 0.080, 0.0431),
    "stock-team27-black": ("stock", "team27", "measured", 0.080, 0.0431),      # same board and set, the robot plays BLACK (the team's seat); no library set fits 27.25 mm
    "long-b57-uscf": ("ext:140,150", "b57", "uscf_regulation", 0.100, 0.060),
    "long-b57-warAdmiral": ("ext:140,150", "b57", "wood_war_admiral_44", 0.100, 0.060),
    "long-b45-club3in": ("ext:140,150", "b45", "club_3in", 0.150, 0.0055),
}
START = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1"
BLACK_MOVES = {
    "pawn_e5": ("rnbqkbnr/pppppppp/8/8/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 1", "e7e5"),
    "knight_c6": ("rnbqkbnr/pppp1ppp/8/4p3/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 2", "b8c6"),
    "capture_dxe4": ("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR b KQkq - 0 2", "d5e4"),
    "castle_O-O": ("rnbqk2r/pppp1ppp/5n2/2b1p3/2B1P3/2N2N2/PPPP1PPP/R1BQK2R b KQkq - 0 5", "e8g8"),
}
MOVES = {
    "pawn_e4": (START, "e2e4"),
    "knight_f3": (START, "g1f3"),
    "capture_exd5": ("rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq d6 0 2", "e4d5"),
    "castle_O-O": ("r1bqk2r/pppp1ppp/2n2n2/2b1p3/2B1P3/5N2/PPPP1PPP/RNBQK2R w KQkq - 6 5", "e1g1"),
}
R616 = "#616: still fails at the shoulder-mount floor (-54 deg, PR #610 follow-up), so the old -7 deg spring floor (#466) was not its cause; traced 2026-12-14: the move now plans and executes, but the TCP dips 1.4-2.4 mm after the release (no_release_dip) because the sim arm sags under its load and relaxes when the jaw opens; with IK_SERVO=ff the warAdmiral castle has 0 violations"
KNOWN = {      # (cell, move) -> "#issue: reason"  (strict xfail)
    ("long-b45-club3in", "pawn_e4"): R616 + " [at -7: no_release_dip 1.69 mm, no_tunnelling]",
    # #616 only: the cells #466 marked that still fail after the floor removal; NOT permission to xfail other failures. The release, clearance and dip failures stay RED (#261).
    # Removed 2026-12-14 (they pass at -54, strict XPASS in heavy 48820371383): long-b57-uscf capture_exd5, long-b45-club3in castle_O-O, long-b57-warAdmiral knight_f3.
    ("long-b57-uscf", "castle_O-O"): R616 + " [at -7: grasp: IK infeasible for every yaw/tilt]",
    ("long-b57-warAdmiral", "castle_O-O"): R616 + " [at -7: grasp: IK infeasible for every yaw/tilt]",
    # ("long-b57-warAdmiral", "pawn_e4") passes since #545 (place column top = board top + z_top, PR #546): XPASS(strict) in heavy run 47940888924
}


def _params():
    out = []
    for c in CELLS:
        for m in (BLACK_MOVES if c.endswith("black") else MOVES):
            marks = [pytest.mark.xfail(strict=True, raises=AssertionError, reason=KNOWN[(c, m)])] if (c, m) in KNOWN else []
            out.append(pytest.param(c, m, id=f"{c}-{m}", marks=marks))
    return out


def _camera_hardware_present(w, long_arm):
    """Every robot of every cell carries its wrist camera hardware: the measured housing + bracket (stock), the official hex-nut mount + camera module (long). A config regression must not drop them."""
    names = [w.m.geom(i).name for i in range(w.m.ngeom)]
    for k in range(w.nrob):
        if long_arm:
            for n in (f"r{k}_wristhw_mount_c0", f"r{k}_wristhw_cam_col"):
                assert n in names, f"robot {k}: {n} missing (IK_WRIST_HW mount and camera module)"
        else:
            assert any(n.startswith(f"r{k}_wristmount_") for n in names), f"robot {k}: the measured wrist housing geoms (r{k}_wristmount_*) are missing"
    assert w.m.ncam >= w.nrob, "no wrist camera in the model"


@pytest.mark.parametrize("cell,move", _params())
def test_cell_move_keeps_every_invariant(cell, move, monkeypatch):
    arm, board, pset, near_gap, riser = CELLS[cell]
    long_arm = arm.startswith("ext:")
    if long_arm:
        monkeypatch.setenv("IK_WRIST_HW", "1")          # the long arm carries the official hex-nut mount + 32x32 camera module, like the real one
    else:
        monkeypatch.delenv("IK_WRIST_HW", raising=False)
    sq, border, hinge, thick = BOARDS[board]
    fen, uci = (BLACK_MOVES if cell.endswith("black") else MOVES)[move]
    case = Case(seed=11, arm=arm, square=sq, border=border, piece_set=pset, offset_frac=0.10, fen=fen, uci=uci,
                extra=dict(near_gap=near_gap, hinge_gap=hinge, board_thick=thick, arm_raise=riser, two_robots=True, measured_housing=not long_arm))
    res = run_case(case, pre_play=lambda w, sk, pl: _camera_hardware_present(w, long_arm))
    assert not res.violations, f"{cell} {move}: {res.summary()}\ncase: {res.case.to_json()}"
