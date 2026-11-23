"""Sanity tests for the closed-form simul-rail numbers (issue #202): equilibrium of the four-block reaction model, trapezoid hop times, reach margins, layout monotonicity."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import rail_reach as RR  # noqa: E402
import simul_rail_calc as SC  # noqa: E402


def test_block_reactions_balance_pure_roll():
    # pure roll moment M about the rail axis: the two rails carry +-M/(2 S) per block pair, sum of reactions = carriage weight only
    S, Lb, M = 0.12, 0.12, 30.0
    R, Y, Pe, Fx = SC.block_loads((np.zeros(3), np.array([M, 0, 0])), 0.0, S, Lb, 0.0)
    assert abs(R - M / (2 * S) * 2 / 2) < 1e-6 or abs(R - M / S ** 2 * (S / 2)) < 1e-6        # |R| = M y / S^2 with y = S/2 -> M/(2S)
    assert abs(R - M / (2 * S)) < 1e-9 and Y == 0.0


def test_block_reactions_vertical_force():
    R, Y, Pe, Fx = SC.block_loads((np.array([0, 0, -40.0]), np.zeros(3)), 0.0, 0.1, 0.1, 0.0)
    assert abs(R - 10.0) < 1e-9


def test_hop_monotone_and_trapezoid():
    assert SC.hop(0) == 0 and SC.hop(0.1) < SC.hop(0.5) < SC.hop(3.0)
    d = 3.0
    assert abs(SC.hop(d) - (d / SC.VMAX + SC.VMAX / SC.AMAX)) < 1e-9


def test_layout_two_rows_halves_the_rail():
    a = SC.layout(57)["layouts"]
    assert a["2 rows x 4 facing"]["rail"] < 0.55 * a["1 row x 8"]["rail"]


def test_margin_sign_and_best_gap_prefers_inside_band():
    bands = {t: [100, 500] for t in RR.TYPES}
    assert RR.margin(bands, [0.2, 0.4]) > 0
    assert RR.margin(bands, [0.05]) < 0
    m, g = RR.best_gap(bands, 0.05, [list(range(8))])
    assert m > 0 and g is not None


def test_hop_profiles_reach_distance_and_estop_stops():
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src" / "robot" / "analysis" / "structural"))
    import importlib.util
    src = (Path(__file__).resolve().parents[2] / "src" / "robot" / "analysis" / "structural" / "simul_hop.py").read_text()
    ns = {}
    exec(src[src.index("def trapezoid"):src.index("def find_carry_pose")], {"np": np}, ns)
    T, f = ns["trapezoid"](0.52, 1.0, 0.5)
    assert abs(f(T + 0.1)[0] - 0.52) < 1e-9 and f(T + 0.1)[1] == 0.0 and abs(f(0.0)[2] - 1.0) < 1e-9
    T2, g = ns["estop"](0.5, 5.0)
    assert abs(g(0.0)[1] - 0.5) < 1e-9 and g(T2 + 0.1)[1] == 0.0


def test_folding_table_layout_geometry_checks():
    import importlib.util
    f = Path(__file__).resolve().parents[2] / "hardware" / "simul_rail" / "tools" / "layout_geometry.py"
    spec = importlib.util.spec_from_file_location("layout_geometry", f)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    r = m.build()
    assert len(r["boards"]) == 8 and r["checks"]["max_crossbar_span_mm"] <= 660.0 + 1e-6
    assert r["heights_z"]["base_height_above_table"] == 82.0 and r["clamps_total"] == 16
    assert all(b["y_far"] <= 762.0 for b in r["boards"]) and r["checks"]["joint_between_boards_mm"] > 300
