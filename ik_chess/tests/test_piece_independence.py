"""Pieces and boards are independent objects (issue #146): a piece set has absolute dimensions; the board's square never sets or changes them, and a set that does not physically fit a board is
refused, not rescaled.   Run from ik_chess/: python -m pytest tests/test_piece_independence.py -q"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import geometry as G  # noqa: E402
from ik_chess.geometry import PIECE_SETS, PieceSetDoesNotFit, check_piece_fit, layout_for, piece_footprint, set_piece_scale  # noqa: E402

CALIB = Path(__file__).resolve().parents[2] / "calib" / "piece_profiles_team.json"
SQUARES = (0.032, 0.040, 0.050, 0.057)
SETS = ("kripner", "slim", "chunky", "tallking", "polyhaven_staunton", "fide_c02", "dgt_plastic_95", "uscf_regulation", "wood_classic_409")


def _dims(L):
    return {t: (L.piece_height(t), PIECE_SETS[L.piece_set][t]["r"]) for t in PIECE_SETS[L.piece_set]}, L.piece_scale, L.tallest


@pytest.mark.parametrize("name", SETS)
def test_changing_only_the_board_changes_no_piece_dimension(name):
    if name not in PIECE_SETS:
        pytest.skip(f"set {name} not registered")
    ref = None
    for sq in SQUARES:
        try:
            L = layout_for(sq, "long", border=0.025, piece_set=name)
        except PieceSetDoesNotFit:
            continue                                   # too big for this (small) board: refused, which is the point
        d = _dims(L)
        assert L.piece_scale == set_piece_scale(name)
        if ref is None:
            ref = d
        assert d == ref, f"{name}: piece dimensions changed with the square ({sq * 1000:.0f} mm)"
    assert ref is not None, f"{name} fits none of the boards"


def test_the_old_board_scaled_default_is_gone():
    """The default set used to scale as square / 30.9 mm (capped at a 95 mm king): a 57 mm board gave a 1.51x set. Now every board gives the set's own size."""
    a, b = layout_for(0.0309, "long", border=0.025), layout_for(0.057, "long", border=0.025)
    assert a.piece_scale == b.piece_scale == 1.0 and a.tallest == b.tallest == PIECE_SETS["kripner"]["king"]["h"]


def test_a_set_too_big_for_the_board_is_refused_with_a_clear_message_not_rescaled():
    with pytest.raises(PieceSetDoesNotFit, match="does not fit a 27.25 mm square"):
        layout_for(0.02725, "stock", border=0.025, piece_set="kripner")        # Kripner's pieces are made for a 30.9 mm board
    fp = piece_footprint("kripner")
    assert max(fp.values()) + G.FIT_MARGIN > 0.02725           # and it is refused because it really is too wide, not because of a rescale


@pytest.mark.skipif(not CALIB.exists(), reason="calib/piece_profiles.json not in this checkout")
def test_the_teams_measured_set_fits_its_27mm_board_at_its_own_size():
    name = G.register_piece_profiles(CALIB)
    L = layout_for(0.02725, "stock", border=0.025, piece_set=name)
    assert L.piece_scale == 1.0
    assert abs(L.piece_height("king") - 0.053) < 1e-9 and abs(L.piece_height("pawn") - 0.028) < 1e-9
    check_piece_fit(0.02725, name)
    with pytest.raises(PieceSetDoesNotFit):
        check_piece_fit(0.024, name)


def test_library_sets_keep_their_real_size_on_every_board():
    for name in ("fide_c02", "uscf_regulation", "wood_classic_409"):
        if name not in PIECE_SETS:
            pytest.skip("library sets not registered")
        kh = G.SET_KING_HEIGHT[name]
        for sq in (0.050, 0.057):
            assert abs(layout_for(sq, "long", border=0.025, piece_set=name).piece_height("king") - kh) < 1e-9


def test_scene_geometry_follows_the_set_not_the_board():
    """world construction: transport heights (Skills.z_top, ladder), the slow zone and the hover height come from the tallest real piece: same set on two boards -> same heights."""
    import chess
    from ik_chess.motion import Skills
    from ik_chess.world import SimWorld
    out = []
    for sq in (0.040, 0.057):
        L = layout_for(sq, "long", two_robots=True, border=0.025, piece_set="slim")
        w = SimWorld(L, seed=1, arm="long")
        w.setup(chess.Board())
        mo = Skills(w, 0, log=lambda *a: None)
        out.append((mo.z_top, mo.ladder, mo.tall))
        del mo, w
    assert out[0] == out[1], out
