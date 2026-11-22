"""Grasp height from the measured profile (the team's calib/piece_profiles.json, their lower-edge slice convention): the whole pad contact stays inside a band with |slope| < 8 deg, centred in it."""
from pathlib import Path

import numpy as np
import pytest

from real.grasp_height import choose_all, overlap_slope, profile_samples, segment_slopes

ROOT = Path(__file__).resolve().parents[3]
PROFILES = ROOT / "calib" / "piece_profiles.json"
pytestmark = pytest.mark.skipif(not PROFILES.exists(), reason="needs calib/piece_profiles.json")
PREF = {"king": 0.036, "queen": 0.030, "rook": 0.020, "bishop": 0.022, "knight": 0.017, "pawn": 0.017}      # what the planner / the team's 0.6 h would use
PAD = 4.0


@pytest.fixture(scope="module")
def chosen():
    from ik_chess.geometry import register_piece_profiles
    pset = register_piece_profiles(str(PROFILES))
    return choose_all(pset, PREF, pad_extent_mm=PAD, max_slope_deg=8.0, mu=0.3), pset


def test_the_whole_contact_interval_stays_inside_a_flat_band(chosen):
    rep, pset = chosen
    for t, r in rep.items():
        assert r["ok"], f"{t}: no flat band"
        pts, _ = profile_samples(pset, t)
        lo, hi = r["height_m"] - PAD / 2000.0, r["height_m"] + PAD / 2000.0
        assert overlap_slope(segment_slopes(pts), lo, hi) < 8.0, f"{t}: the contact [{1000 * lo:.1f}, {1000 * hi:.1f}] mm overlaps a steep segment"


def test_never_centred_on_a_slice_boundary_and_inside_one_band(chosen):
    """Slice boundaries are multiples of 5 mm: a flat contact keeps half the pad away from the next steep slice, i.e. is centred in its band (not within 1 mm of a 5 mm boundary unless the band spans it)."""
    rep, pset = chosen
    for t, r in rep.items():
        pts, _ = profile_samples(pset, t)
        segs = segment_slopes(pts)
        flat = [(z0, z1) for z0, z1, sl in segs if abs(sl) < 8.0]
        lo, hi = r["height_m"] - PAD / 2000.0, r["height_m"] + PAD / 2000.0
        assert any(z0 - 1e-6 <= lo and hi <= z1 + 1e-6 for z0, z1 in flat) or _spans_adjacent(flat, lo, hi), f"{t} at {1000 * r['height_m']:.2f} mm is not inside a flat band"


def _spans_adjacent(flat, lo, hi):
    flat = sorted(flat)
    for (a0, a1), (b0, b1) in zip(flat, flat[1:]):
        if abs(a1 - b0) < 1e-6 and a0 - 1e-6 <= lo and hi <= b1 + 1e-6:
            return True
    return False


def test_heights_the_team_flagged(chosen):
    """The real queen squirted out at 30 mm (the 30-35 mm slice is -14.1 deg); knight 20 (20-25 is -33.6), bishop 25 (25-30 is -18.6), pawn 20 (-9.5), king 30 (+11.4) are all upper edges."""
    rep, _ = chosen
    mm = {t: 1000 * r["height_m"] for t, r in rep.items()}
    assert abs(mm["queen"] - 30.0) > 1.5, mm
    assert abs(mm["knight"] - 20.0) > 1.5 and abs(mm["knight"] - 24.0) > 3.0, mm
    assert abs(mm["bishop"] - 25.0) > 1.5, mm
    assert abs(mm["pawn"] - 20.0) > 1.5, mm
    assert 15.0 <= mm["pawn"] <= 19.0 and 15.0 <= mm["knight"] <= 19.0 and 20.0 <= mm["bishop"] <= 24.0 and 18.0 <= mm["rook"] <= 23.0 and 25.0 <= mm["queen"] <= 29.0, mm
    assert 25.0 <= mm["king"] <= 29.0 or 35.0 <= mm["king"] <= 39.0, mm


def test_slip_table_at_mu_0_3_every_contact_is_far_inside_the_friction_cone(chosen):
    rep, _ = chosen
    for t, r in rep.items():
        assert r["slope_deg"] < 8.0 and r["friction_margin_deg"] > 8.0, (t, r)


def _cfg_with_profile_path(path):
    from real.config import Config
    cfg = Config.load(str(ROOT / "calib" / "ik_real.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = path
    return cfg


def test_profile_path_resolves_to_the_repos_calib_never_another_pcs_absolute_path():
    from real.boardlayout import resolve_profiles
    assert resolve_profiles("/home/jack/Desktop/chess/chess-bot-ik-real/calib/piece_profiles.json") == str(PROFILES)
    assert resolve_profiles(str(PROFILES)) == str(PROFILES)
    assert resolve_profiles("piece_profiles.json") == str(PROFILES)


def test_the_runner_and_the_twin_pick_identical_grasp_heights_from_the_one_repo_profile_file():
    """Session (the runner) and a bare Twin, with Jack's absolute path in the config AND with the repo path, choose the same height for every type; and it is the height choose_all gives on the repo file."""
    from ik_chess import motion as mo
    from ik_chess.geometry import PIECE_SETS
    from real.boardlayout import load_model
    from real.session import DRY, Session
    from real.twin import Twin
    bm = load_model(str(ROOT / "calib" / "board_model.json"))
    seen = []
    for path in ("/home/jack/Desktop/chess/chess-bot-ik-real/calib/piece_profiles.json", str(PROFILES)):
        cfg = _cfg_with_profile_path(path)
        t = Twin(cfg, bm)
        s = Session(cfg, bm, DRY, out=lambda *a, **k: None)
        for tw in (t, s.twin):
            seen.append({k: round(v["height_m"], 6) for k, v in tw.grasp_report.items()})
            assert tw.grasp_heights_line.startswith("grasp heights (mm; source")
        assert seen[-1] == seen[-2], "runner and twin disagree"
    assert all(x == seen[0] for x in seen), seen
    # the table the planner actually reads (GRASP_H x measured/kripner height) reproduces the chosen heights
    pset = s.twin.L.piece_set
    for typ, r in s.twin.grasp_report.items():
        if "team override" in r["source"]:                    # the team's grasp_h_frac wins: the planner's spec() uses f x h, and the log says so
            assert abs(r["height_m"] - float(cfg.setup["grasp_h_frac"][typ]) * PIECE_SETS[pset][typ]["h"]) < 1e-9
            continue
        gh = mo.GRASP_H[typ] * PIECE_SETS[pset][typ]["h"] / PIECE_SETS["kripner"][typ]["h"] - (0.013 if typ == "knight" else 0.0)
        assert abs(gh - r["height_m"]) < 1e-9, (typ, gh, r["height_m"])


def test_team_override_wins_and_the_log_names_each_source():
    from real.boardlayout import load_model
    from real.twin import Twin
    cfg = _cfg_with_profile_path(str(PROFILES))
    if not cfg.setup.get("grasp_h_frac"):         # the rig's config may carry only preferences (grasp_h_pref): test the
        cfg.setup["grasp_h_frac"] = {"queen": 0.6}  # override mechanism with an override of its own
    bm = load_model(str(ROOT / "calib" / "board_model.json"))
    tw = Twin(cfg, bm)
    rep = tw.grasp_report
    for typ, f in (cfg.setup.get("grasp_h_frac") or {}).items():
        assert "team override" in rep[typ]["source"], typ
        assert rep[typ]["height_m"] > 0
    others = [t for t in rep if t not in (cfg.setup.get("grasp_h_frac") or {})]
    assert others and all(rep[t]["source"] == "profile band" for t in others)
    assert "team override" in tw.grasp_heights_line and "profile band" in tw.grasp_heights_line


def test_king_defaults_to_the_high_flat_band_and_is_gated_on_the_pad_extent():
    """Reach agent: king at 37.5 mm clears the neighbours by >= 9.6 mm (27.5: 2-4 mm). The 35-40 mm band is flat but 30-35 rises at +11.4 deg and 40-45 drops at -32.9 deg: a pad taller than ~5 mm spills into them, so the choice
    falls back to another flat band instead of keeping 37.5."""
    from ik_chess.geometry import register_piece_profiles
    pset = register_piece_profiles(str(PROFILES))
    for e, expect_high in ((4.0, True), (5.0, True), (6.0, False), (8.0, False)):
        k = choose_all(pset, PREF, pad_extent_mm=e)["king"]
        assert (abs(k["height_m"] - 0.0375) < 1e-3) == expect_high, (e, k)
        z = 1000 * k["height_m"]
        pts, _ = profile_samples(pset, "king")
        assert overlap_slope(segment_slopes(pts), k["height_m"] - e / 2000, k["height_m"] + e / 2000) < 8.0 or not k["ok"], (e, k)


def test_no_contact_above_the_last_measured_sample(chosen):
    """The profile has samples only up to its last slice (queen 45 mm of 50): a contact above it overlaps no segment and would count as perfectly flat. Reach agent's repro: preferred 40.1 mm -> 47.5 mm, slope 0."""
    from ik_chess.geometry import register_piece_profiles
    from real.grasp_height import choose_height
    pset = chosen[1]
    for t in ("king", "queen", "rook", "bishop", "knight", "pawn"):
        pts, h = profile_samples(pset, t)
        for pref in (0.0401, 0.5 * h, h):
            c, _, _ = choose_height(pts, h, pref, 4.0, 8.0)
            assert c + 0.002 <= pts[-1][0] + 1e-9, (t, pref, c, pts[-1][0])
