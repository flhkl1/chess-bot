"""Grasp height from the measured profile (the team's calib/piece_profiles.json): the pad contact avoids every steep stretch of the surface; the knight is not grasped on the 20-25 mm drop."""
import sys
from pathlib import Path

import numpy as np
import pytest

from real.grasp_height import choose_all, contact_max_slope, slope_deg

ROOT = Path(__file__).resolve().parents[3]
PROFILES = ROOT / "calib" / "piece_profiles.json"
pytestmark = pytest.mark.skipif(not PROFILES.exists(), reason="needs calib/piece_profiles.json")
PREF = {"king": 0.036, "queen": 0.030, "rook": 0.020, "bishop": 0.022, "knight": 0.017, "pawn": 0.017}      # what the planner / the team's 0.6 h would use


@pytest.fixture(scope="module")
def chosen():
    from ik_chess.geometry import register_piece_profiles
    from ik_chess.pieces import profile_points
    pset = register_piece_profiles(str(PROFILES))
    rep = choose_all(pset, PREF, pad_extent_mm=5.0, max_slope_deg=8.0, mu=0.3)
    prof = {t: np.array(profile_points(t, 1.0, pset)) for t in PREF}
    return rep, prof


def test_every_type_gets_a_contact_that_overlaps_no_segment_steeper_than_8_deg(chosen):
    from real.grasp_height import overlap_slope, segment_slopes
    rep, prof = chosen
    for t, r in rep.items():
        assert r["ok"], f"{t}: no flat band (best {r['slope_deg']:.1f} deg at {1000 * r['height_m']:.1f} mm)"
        segs = segment_slopes([tuple(p) for p in prof[t]])
        assert overlap_slope(segs, r["height_m"] - 0.0025, r["height_m"] + 0.0025) < 8.0, t


def test_the_slip_table_at_mu_0_3_every_chosen_contact_is_inside_the_friction_cone(chosen):
    """Slip table at mu 0.3: the friction angle is atan(0.3) = 16.7 deg. The steepest segment under each chosen contact (and the 5 mm secant slope there) stays well inside it."""
    rep, prof = chosen
    for t, r in rep.items():
        assert r["slope_deg"] < 8.0 and r["friction_margin_deg"] > 8.0, (t, r)


def test_the_knight_is_not_grasped_on_the_24_mm_drop_and_the_queen_not_on_the_crown_flare(chosen):
    rep, prof = chosen
    assert rep["knight"]["height_m"] + 0.0025 <= 0.0226, f"the knight pad contact reaches the 22.5-27.5 mm drop: centre {1000 * rep['knight']['height_m']:.1f} mm"
    assert rep["knight"]["height_m"] < 0.0225                            # the round body (17-22 mm), not the head
    assert rep["queen"]["height_m"] < 0.0345 and not (0.0345 < rep["queen"]["height_m"] < 0.0445)   # not on the 35-40 mm flare


def test_preferred_heights_that_were_already_flat_are_kept(chosen):
    rep, _ = chosen
    for t, r in rep.items():
        if r["preferred_slope_deg"] < 8.0:
            assert abs(r["height_m"] - r["preferred_m"]) < 1e-3, t
