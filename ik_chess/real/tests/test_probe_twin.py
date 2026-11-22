"""A full probe session on a crowded board in the physics twin, camera housing modelled: zero contact with any piece, nothing displaced.
Heavy (builds the twin, plans legs): run through dibs, `PROBE_TWIN=1 pytest real/tests/test_probe_twin.py` (about 1.7 GB)."""
import os

import pytest

pytestmark = pytest.mark.skipif(os.environ.get("PROBE_TWIN") != "1", reason="heavy twin test; set PROBE_TWIN=1 (run under dibs)")
os.environ.setdefault("IK_WRIST_HW", "1")
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess  # noqa: E402

LIB = os.environ.get("PROBE_LIB", os.path.expanduser("~/.cache/claude-scratch/percep-probe/lib.npz"))


@pytest.fixture(scope="module")
def twin_rig():
    from ik_chess.perception.rig import Rig
    from real.twin import Twin
    rig = Rig.load()
    return Twin(rig.cfg, rig.bm), rig


@pytest.mark.parametrize("fen", [chess.STARTING_FEN, "r1bq1rk1/pp2bppp/2n1pn2/2pp4/3P1B2/2PBPN2/PP1N1PPP/R2QK2R w KQ - 0 9"])
def test_probe_session_touches_nothing(twin_rig, fen):
    from ik_chess.perception import twin_session as TS
    from ik_chess.perception.probe_planner import Library
    tw, rig = twin_rig
    lib = TS.usable_library(tw, Library.load(LIB))
    out = TS.run_session(tw, rig, lib, chess.Board(fen), seed=3, eta_fixed=0.2, eta_wrist=0.01)
    assert out["views"] >= 3, "the session must actually probe"
    assert not out["contacts"], f"arm touched pieces: {out['contacts']}"
    assert not out["knocked"], f"pieces displaced: {out['knocked']}"
