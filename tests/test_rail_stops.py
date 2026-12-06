"""Legal carriage stops on the 4x8 table: travel limits from the table doc, mirror-or-clamp policy, which boards it affects. Pure geometry."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ik_chess"))
from ik_chess.rail_stops import Limits, board_centres, legal_stop, station_for  # noqa: E402

L = Limits.table()


def test_travel_matches_the_table_docs_stroke():
    assert L.hi_mm - L.lo_mm == pytest.approx(2063.0, abs=8.0)          # 92 in - 2 x (30 + 107) = 2062.8; the doc rounds it to "about 2,070"


def test_board_centres_match_the_charuco_plan():
    c = board_centres()
    assert c[0] == pytest.approx(262.2, abs=0.1) and c[3] == pytest.approx(2176.2, abs=0.1)


def test_only_board_1_station_is_outside_travel_and_it_is_mirrored():
    stops = [station_for(c, -170.0, L) for c in board_centres()]
    assert [s.mirrored for s in stops] == [True, False, False, False]
    assert not any(s.clamped for s in stops)
    assert stops[0].x_mm == pytest.approx(board_centres()[0] + 170.0)
    assert "beyond travel" in stops[0].reason
    assert all(L.legal(s.x_mm) for s in stops)


def test_clamp_when_the_mirror_is_illegal_too():
    s = station_for(1200.0, -2000.0, L)                                # a dx so large that both sides fail
    assert s.clamped and s.x_mm == L.lo_mm and not s.mirrored


def test_slide_targets_never_pass_the_end_stops():
    assert legal_stop(-50.0, L) == L.lo_mm and legal_stop(9999.0, L) == L.hi_mm and legal_stop(1000.0, L) == 1000.0
