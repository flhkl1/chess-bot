"""A full probe session on a crowded board in the physics twin, camera housing modelled: zero contact with any piece, nothing displaced.
Heavy (builds the twin, plans legs): run through dibs, `PROBE_TWIN=1 pytest real/tests/test_probe_twin.py` (about 1.7 GB)."""
import os

import pytest

pytestmark = pytest.mark.skipif(os.environ.get("PROBE_TWIN") != "1", reason="heavy twin test; set PROBE_TWIN=1 (run under dibs)")
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess  # noqa: E402

LIB = os.environ.get("PROBE_LIB", os.path.expanduser("~/.cache/claude-scratch/percep-probe/lib.npz"))


VARIANT = os.environ.get("PROBE_HOUSING", "measured")      # measured | official: run once per variant (each twin is ~1.3 GB)
LIBS = {"measured": os.environ.get("PROBE_LIB_MEASURED", os.path.expanduser("~/.cache/claude-scratch/percep-probe/lib_measured.npz")), "official": LIB}


@pytest.fixture(scope="module")
def twin_rig():
    from ik_chess.perception.housing_check import build_variant
    from ik_chess.perception.rig import Rig
    rig = Rig.load()
    return build_variant(rig, VARIANT), rig


@pytest.mark.parametrize("fen", [chess.STARTING_FEN, "r1bq1rk1/pp2bppp/2n1pn2/2pp4/3P1B2/2PBPN2/PP1N1PPP/R2QK2R w KQ - 0 9"])
def test_probe_session_touches_nothing(twin_rig, fen):
    from ik_chess.perception import twin_session as TS
    from ik_chess.perception.probe_planner import Library
    tw, rig = twin_rig
    lib = TS.usable_library(tw, Library.load(LIBS[VARIANT]))
    out = TS.run_session(tw, rig, lib, chess.Board(fen), seed=3, eta_fixed=0.2, eta_wrist=0.01)
    assert out["views"] >= 3, "the session must actually probe"
    assert not out["contacts"], f"arm touched pieces: {out['contacts']}"
    assert not out["knocked"], f"pieces displaced: {out['knocked']}"
    d = out["min_dist_mm"]
    print("MIN DISTANCES mm", VARIANT, d, out["min_dist_where"])
    # explicit signed distances (NOT contacts: the measured housing has contype 0 and never appears in the contact list)
    assert d["housing_piece"] is None or d["housing_piece"] >= 2.0, d       # the planner's housing veto
    assert d["housing_static"] is None or d["housing_static"] >= 2.0, d
    assert d["housing_floor"] is None or d["housing_floor"] >= 2.0, d
    assert d["arm_piece"] is None or d["arm_piece"] > 0.0, d


def test_every_housing_geom_is_in_the_clearance_set(twin_rig):
    from ik_chess.perception.housing_check import assert_housing_covered
    tw, _ = twin_rig
    rows = assert_housing_covered(tw, VARIANT)
    print("housing geoms (name, contype, conaffinity):", rows)
