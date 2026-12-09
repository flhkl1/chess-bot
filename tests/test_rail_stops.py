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


def test_only_board_1_station_is_outside_travel_and_it_is_clamped_not_mirrored():
    stops = [station_for(c, -170.0, L) for c in board_centres()]
    assert [s.clamped for s in stops] == [True, False, False, False]
    assert stops[0].x_mm == pytest.approx(L.lo_mm)                      # at the end stop, NOT at centre + 170 (a mirror puts the squares behind the arm: #345 19/64 vs 45-52/64 reachable at -7)
    assert "clamped" in stops[0].reason and not hasattr(stops[0], "mirrored")
    assert all(L.legal(s.x_mm) for s in stops)


def test_overhang_and_arm_offset_move_the_limits_and_make_board_1_legal():
    assert Limits.table(overhang_mm=150).lo_mm == pytest.approx(L.lo_mm - 150) and Limits.table(overhang_mm=150).hi_mm == pytest.approx(L.hi_mm + 150)
    assert Limits.table(arm_offset_mm=48).lo_mm == pytest.approx(L.lo_mm + 48)
    assert not station_for(board_centres()[0], -170.0, Limits.table(overhang_mm=100)).clamped       # board 1's station is 96 mm short of the flush limit: 100 mm of overhang makes it legal


def test_clamp_when_the_mirror_is_illegal_too():
    s = station_for(1200.0, -2000.0, L)
    assert s.clamped and s.x_mm == L.lo_mm


def test_slide_targets_never_pass_the_end_stops():
    assert legal_stop(-50.0, L) == L.lo_mm and legal_stop(9999.0, L) == L.hi_mm and legal_stop(1000.0, L) == 1000.0


def test_10ft_limits_and_driver_stroke_come_from_the_layout_file():
    """#593: the software constants are read from hardware/simul_rail/layout_10ft_D.json (rev N), never hard-coded for 8 ft."""
    import json
    from ik_chess.rail_stops import LAYOUT_10FT, board_centres_from_layout
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "robot"))
    from carriage_driver import CarriageConfig
    lay = json.loads(LAYOUT_10FT.read_text())
    lim = Limits.from_layout()
    assert (lim.lo_mm, lim.hi_mm) == tuple(lay["travel"]["commandable_pan_axis_x"])          # what the driver accepts, not stop to stop
    hard = Limits.hard_from_layout()
    assert (hard.lo_mm, hard.hi_mm) == tuple(lay["travel"]["pan_axis_x"])
    assert board_centres_from_layout() == [c + lay["board_shift_x"] for c in lay["board_base_centres_x"]]
    cfg = CarriageConfig.for_layout()
    c_lo, c_hi = lay["travel"]["platform_centre_x"]
    assert cfg.home_backoff_mm == lay["travel"]["driver"]["home_backoff_mm"] and cfg.soft_margin_mm == lay["travel"]["driver"]["far_soft_margin_mm"]      # one source
    assert cfg.stroke_mm == pytest.approx(hard.hi_mm - hard.lo_mm - cfg.home_backoff_mm)        # x = 0 is home_backoff_mm off the home stop: the far stop is at x = stroke
    assert c_lo + cfg.home_backoff_mm + cfg.stroke_mm == pytest.approx(c_hi)                   # driver x -> platform centre x on the table
    assert cfg.hi_mm < cfg.stroke_mm and cfg.lo_mm > -cfg.home_backoff_mm                      # the soft limits sit inside both stops
    assert c_lo + cfg.home_backoff_mm + cfg.hi_mm < c_hi - 10.0
    assert CarriageConfig().stroke_mm == 2300.0                          # the default is untouched until the freeze
    stops = [station_for(c, lay["board_station_dx"], lim) for c in board_centres_from_layout()]
    assert not any(s.clamped for s in stops)                              # every station is inside the 10 ft travel (the 8 ft table clamps board 1)
    # audit 2 B1: EVERY station in the file (boards and captured-piece slots) is inside the driver's SOFT range, so move_to never raises LimitError
    off = lay["platform"]["pan_axis_offset"]
    pans = [b["station_pan_x"] for b in lay["boards"]] + [sl["station_pan_x"] for sl in lay["captured_slots"]["slots"]]
    for pan in pans:
        x = pan - off - (c_lo + cfg.home_backoff_mm)                      # driver x of this pan-axis position
        assert cfg.lo_mm - 1e-6 <= x <= cfg.hi_mm + 1e-6, pan
    # the real path and the orchestrator use the same range as the planner
    import inspect
    import rail_carriage
    assert rail_carriage.LAYOUT_CFG().stroke_mm == pytest.approx(cfg.stroke_mm) and "LAYOUT_CFG(servo_id=servo_id)" in inspect.getsource(rail_carriage.RealCarriage.open)
    orch = (Path(__file__).resolve().parents[1] / "ik_chess" / "scripts" / "simul_orchestrate.py").read_text()
    assert "Limits.from_layout()" in orch and "Limits.table()" not in orch and "LAYOUT_CFG()" in orch


# ---- ONE layout file: this branch carries a COPY of #594's hardware/simul_rail/layout_10ft_D.json until #594 lands on main (then the copy is removed by a merge from main, never a rebase) ----
PIN_REV = 10
PIN_SHA256 = "abed63f5c10ac37093ddb1797b6240dc6ad7f2bc61ff2a0ef571ddb66a5d306d"      # same pin as tests/test_layout_10ft_d.py in #594: bump both together
PIN_DRIVER_STROKE_MM = 2605.8


def test_layout_copy_is_the_pinned_revision_and_the_constants_follow_it():
    import hashlib
    import json
    from ik_chess.rail_stops import LAYOUT_10FT
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "robot"))
    from carriage_driver import CarriageConfig
    assert LAYOUT_10FT == Path(__file__).resolve().parents[1] / "hardware" / "simul_rail" / "layout_10ft_D.json"      # rail_stops.py reads the canonical path, no private copy elsewhere
    assert json.loads(LAYOUT_10FT.read_text())["rev"] == PIN_REV
    assert hashlib.sha256(LAYOUT_10FT.read_bytes()).hexdigest() == PIN_SHA256
    assert CarriageConfig.for_layout().stroke_mm == pytest.approx(PIN_DRIVER_STROKE_MM)         # the driver's stroke cannot drift from the frozen rev
    lim = Limits.from_layout()
    assert (lim.lo_mm, lim.hi_mm) == tuple(json.loads(LAYOUT_10FT.read_text())["travel"]["commandable_pan_axis_x"])


def test_layout_copy_equals_the_canonical_file_on_the_other_branch_when_it_is_visible():
    """Byte-compare with #594's file (origin/main once #594 landed, else origin/geom10/layout-10ft-D). Skipped only where git cannot see either ref (a shallow CI checkout); the pin above still holds there."""
    import subprocess
    from ik_chess.rail_stops import LAYOUT_10FT
    root = Path(__file__).resolve().parents[1]
    for ref in ("origin/geom10/layout-10ft-D", "origin/main"):
        r = subprocess.run(["git", "-C", str(root), "show", f"{ref}:hardware/simul_rail/layout_10ft_D.json"], capture_output=True)
        if r.returncode == 0:
            assert r.stdout == LAYOUT_10FT.read_bytes(), f"layout copy differs from {ref}: bump the copy (and the pin) with #594"
            return
    pytest.skip("neither origin/geom10/layout-10ft-D nor origin/main is visible to git here")
