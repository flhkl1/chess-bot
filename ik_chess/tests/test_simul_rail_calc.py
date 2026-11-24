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


def _layout_module():
    import importlib.util
    f = Path(__file__).resolve().parents[2] / "hardware" / "simul_rail" / "tools" / "layout_geometry.py"
    spec = importlib.util.spec_from_file_location("layout_geometry", f)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_layout_builders_pass_their_own_geometry_asserts():
    """Every variant builds (the builders assert: boards on the table, clock gaps, rows fit) with 8 boards and the planned base heights."""
    m = _layout_module()
    for name, base in (("build_R", 103.3), ("build_B", 103.3), ("build_Bwood", 62.0), ("build_Bwood_lean", 64.0)):
        r = getattr(m, name)()
        assert len(r["boards"]) == 8, name
        assert abs(r["heights_z"]["base_height_above_table"] - base) < 1e-9, name


def test_lean_bwood_beams_joints_and_sides():
    """Lean B-wood (docs/SIMUL_RAIL.md 3h): two beams on edge flush with the boards' near edges, joints staggered at least 380 mm apart, pieces at most 1000 mm, 12 wheels."""
    r = _layout_module().build_Bwood_lean()
    a, b = r["beams"]
    seam = r["table"]["y1"] / 2
    assert abs(a["y1"] - (seam - 35.0)) < 1e-6 and abs(b["y0"] - (seam + 35.0)) < 1e-6          # inner faces 70 mm apart
    assert min(abs(x - y) for x in a["joints_x"] for y in b["joints_x"]) >= 380.0
    assert max(a["pieces_mm"] + b["pieces_mm"]) <= 1000.0
    assert sum(a["pieces_mm"]) == sum(b["pieces_mm"]) == 2380.0
    assert len(r["carriage"]["wheels"]) == 12
    assert min(bd["y_near"] for bd in r["boards"] if bd["row"] == 2) >= b["y1"] - 1e-6       # no board under a beam
