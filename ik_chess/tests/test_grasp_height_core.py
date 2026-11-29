"""ONE grasp-height chooser, in core (ik_chess.grasp_height), used by the sim player (ik_chess.motion) and the real runner (real.twin) (#167). Run from ik_chess/: python -m pytest tests/test_grasp_height_core.py -q"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import motion as MO  # noqa: E402
from ik_chess.geometry import PIECE_SETS, layout_for  # noqa: E402
from ik_chess.grasp_height import choose_all, overlap_slope, profile_samples, segment_slopes, sim_overrides  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

SET = "polyhaven_staunton"


def _skills(piece_set, scale, grasp_heights="auto"):
    L = layout_for(0.057, "long", two_robots=True, border=0.025).with_(piece_set=piece_set, piece_scale=scale)
    w = SimWorld(L, seed=3, arm="long")
    w.reset_arms()
    return w, Skills(w, 0, log=lambda *a: None, grasp_heights=grasp_heights)


def test_sim_chooser_contact_is_flat_in_the_simulators_own_profile():
    """Every sim grasp height is either on a flat part of the profile (< 8 deg) or is a MEASURED table height that says so explicitly (assets/sim_grasp_heights.json, `slope_flat: false`, flagged with its reason).
    The 8 deg limit itself is not relaxed: where the sim jaw only works on a slope (the thin polyhaven pawn: the working window is on the -31 deg flare) the entry must be listed, never silent."""
    from ik_chess.grasp_height import load_sim_table
    table = load_sim_table().get(SET, {})
    ov = sim_overrides(SET, dict(MO.GRASP_H))
    assert ov, "no flat band for any type"
    for t, h in ov.items():
        pts, _ = profile_samples(SET, t, "sim")
        flat = overlap_slope(segment_slopes(pts), h - 0.002, h + 0.002) < 8.0
        if not flat:
            e = table.get(t)
            assert e and e["flagged"] and e["slope_flat"] is False and e["reason"], f"{t} at {h} is on a steep slope and is not an explicit, flagged table entry"


def test_measured_table_heights_are_the_ones_the_sim_uses(monkeypatch):
    """Every section of the table ('set' = pad friction 0.3, 'set@mu0.8' = 0.8) is what sim_overrides returns for that set at that friction. A window under 4 mm, no height, or a steep profile slope is flagged."""
    from ik_chess.grasp_height import load_sim_table
    for key, ents in load_sim_table().items():
        pset, _, mu = key.partition("@mu")
        from simtest.band_table import _registered
        pset = _registered(pset)          # 'measured' is the team's profiles under a hashed name
        monkeypatch.setenv("IK_JAW_MU", mu or "0.3")
        ov = sim_overrides(pset, dict(MO.GRASP_H))
        for t, e in ents.items():
            if e["height_mm"] is not None:
                assert abs(ov[t] - e["height_mm"] / 1000.0) < 1e-9, (key, t)
            assert e["flagged"] == (e["width_mm"] < 4.0 or e["height_mm"] is None or e.get("slope_flat") is False), (key, t, "flag must match the width and the slope")


def test_no_hand_tuned_per_set_pawn_constant_remains():
    import ik_chess.grasp_height as GH
    assert not hasattr(GH, "SIM_PAWN_PREF"), "the per-set magic pawn heights were replaced by the measured table"


def test_real_size_sim_world_uses_the_chooser_and_the_table_world_does_not_and_nothing_is_global():
    before = dict(MO.GRASP_H)
    w1, auto = _skills(SET, 1.0)
    w2, table = _skills(SET, 1.0, "table")
    w3, scaled = _skills(SET, 1.84)                           # a scaled set keeps its validated table heights
    assert auto.gh_override and not table.gh_override and not scaled.gh_override
    _, kr = _skills("kripner", 1.0)
    assert isinstance(kr.gh_override, dict)
    pawn = next(n for n in w1.names if w1.typ[n] == "P")
    pawn2 = next(n for n in w2.names if w2.typ[n] == "P")
    assert abs(auto.spec(pawn)[1] - auto.gh_override["pawn"]) < 1e-9
    assert dict(MO.GRASP_H) == before, "the planner's table was mutated"


def test_two_worlds_with_different_overrides_do_not_interfere():
    w1, a = _skills(SET, 1.0, {"pawn": 0.015})
    w2, b = _skills(SET, 1.0, {"pawn": 0.021})
    p1 = next(n for n in w1.names if w1.typ[n] == "P")
    p2 = next(n for n in w2.names if w2.typ[n] == "P")
    assert abs(a.spec(p1)[1] - 0.015) < 1e-9 and abs(b.spec(p2)[1] - 0.021) < 1e-9


def test_sim_pawn_is_grasped_below_the_head_at_real_size():
    """#167 / #188: the table height (28 mm, tuned on the pieces the old code scaled up 1.84x) puts the jaws on the HEAD of a real-size 33.9 mm kripner pawn: a sweep in the sim world
    (test_put_down's, the determinism game's e7e5) shows grasps at 14, 17, 20 mm hold and at 23, 26 mm 'jaw closed on nothing'. The sim chooser must not pick above 0.62 of a pawn's height."""
    for pset in ("kripner", SET):
        h = PIECE_SETS[pset]["pawn"]["h"]
        got = sim_overrides(pset, dict(MO.GRASP_H)).get("pawn", dict(MO.GRASP_H)["pawn"] * h / PIECE_SETS["kripner"]["pawn"]["h"])
        assert got <= 0.62 * h + 1e-9, (pset, got, 0.62 * h)
