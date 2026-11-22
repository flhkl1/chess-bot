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
    table = dict(MO.GRASP_H)
    ov = sim_overrides(SET, table)
    assert ov, "no flat band for any type"
    for t, h in ov.items():
        pts, _ = profile_samples(SET, t, "sim")
        assert overlap_slope(segment_slopes(pts), h - 0.002, h + 0.002) < 8.0, (t, h)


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
