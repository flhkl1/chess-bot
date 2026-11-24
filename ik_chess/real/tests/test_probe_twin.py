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


def test_monitor_has_teeth_and_contacts_are_blind_for_the_measured_housing(twin_rig):
    """Put a piece INSIDE a housing solid: the explicit-distance monitor must report a negative distance. For the measured housing (contype 0) the physics contact list must show NO contact
    with it (the bug: a contact-count test passes vacuously); for the official proxies (contype 1) the contact list sees it."""
    import mujoco
    import numpy as np
    from ik_chess import arm as _arm
    from ik_chess.perception.housing_check import ExplicitMonitor, housing_geom_ids
    tw, _ = twin_rig
    w, cl = tw.w, tw.mo.cl
    chess_board = chess.Board()
    tw._begin(np.asarray(_arm.HOME_Q, float).copy(), chess_board)
    q = tw.mo.ready_pose().copy()
    tw.srv.set_pose(q)
    mujoco.mj_forward(w.m, w.d)
    mon = ExplicitMonitor(tw)
    g = mon.hg[0]
    name = w.names[0]
    p = w.d.geom_xpos[g].copy()
    a = w.qadr[name]
    w.d.qpos[a:a + 3] = p                                        # the piece's origin inside the housing solid
    mujoco.mj_forward(w.m, w.d)
    mon.reset()
    mon.hook()
    dmin = mon.min["housing_piece"][0]
    assert dmin < 0.0, f"explicit distance {dmin} m: the monitor missed a piece inside the housing"
    mujoco.mj_collision(w.m, w.d)
    pg = {int(x) for x in cl.piece_g[name]}
    hits = [i for i in range(w.d.ncon) if ({int(w.d.contact.geom1[i]), int(w.d.contact.geom2[i])} & set(mon.hg)) and ({int(w.d.contact.geom1[i]), int(w.d.contact.geom2[i])} & pg)]
    if all(w.m.geom_contype[x] == 0 for x in mon.hg):
        assert not hits, "contype-0 housing unexpectedly in the contact list"
    else:
        assert hits, "contact-capable housing proxies produced no contact with a piece inside them"


def test_real_adapter_dry_run_one_board(tmp_path):
    """The capture loop through the runner's Session in DRY mode with replay cameras: every plan passes retime + validate_trajectory, the board JSON is written in percep-model's format."""
    import json

    from ik_chess.perception import capture as C
    from ik_chess.perception import capture_real as CR
    from ik_chess.perception.real_io import RealCaptureIO
    from ik_chess.perception.rig import Rig
    from real.session import DRY, Session
    cov_path = os.environ.get("PROBE_COVERAGE")
    assert cov_path and os.path.exists(cov_path), "set PROBE_COVERAGE to a coverage .npz (capture coverage)"
    rig = Rig.load()
    os.environ["IK_WRIST_HW"] = "0"
    s = Session(rig.cfg, rig.bm, DRY, True, rig=CR.replay_rig())
    io = RealCaptureIO(s, rig)
    cov = C.Coverage.load(cov_path)
    sess = C.Session(tmp_path / "sessions", "t_dry")
    bid = C.capture_board(io, rig, cov, sess, C.calib_version(rig))
    d = json.loads((tmp_path / "sessions" / "t_dry" / f"board_{bid}.draft.json").read_text())
    C.capture_format().validate(d)
    assert sum(v["camera"] == "wrist" for v in d["views"]) == len(cov.q)
    assert io.validated and all(r == "OK" for _, r in io.validated), io.validated
    print("DRY RUN", bid, "views", len(d["views"]), "plans validated", len(io.validated), "arm time s", round(d["timing"]["robot_s"], 1))
