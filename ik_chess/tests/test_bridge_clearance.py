"""A joint-space bridge is checked over its whole path including the CURRENT pose and the held piece. It used to skip the start, so a bridge that started in contact with a neighbour and swung
away reported 1000 mm (the b1c3 +x knight carry grazed the c1 bishop while "planned clear"); and the executor refuses a path whose planned clearance at the first sample is below -0.6 mm.
Run from ik_chess/: python -m pytest tests/test_bridge_clearance.py -q"""
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.arm import TorqueInfeasible  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _colliding_start():
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=3, arm="long", offset_frac=0.02, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    mo = Skills(w, 0)
    name = next(n for n in w.names if w.where.get(n, ("",))[0] == "sq" and w.typ[n] == "P" and w.white[n] == L.robot_white[0])
    pos = w.pos(name)
    q0 = mo.ready_pose()[:5]
    q5, e, te, he = mo.kin.solve(np.array([pos[0], pos[1], pos[2] + 0.02]), 0.0, 0.0, q0, iters=80)
    q6 = np.append(q5, 0.3)
    assert mo.cl.min_dist(q6) < -0.002, "the setup pose must collide with the piece"
    mo.srv.set_pose(q6)
    return w, mo, q6


def test_bridge_from_a_colliding_pose_reports_negative_clearance():
    w, mo, q6 = _colliding_start()
    qg = mo.ready_pose().copy()
    pts, cl = mo._bridge(mo.q_now(), [], qg, 0.3, None, None)
    assert cl < 0.0, f"a bridge starting inside a piece reported {cl * 1000:.1f} mm"
    assert cl != 1.0, "the sentinel (no obstacle) must not be reported for a bridge that starts in collision"
    assert np.allclose(pts[0][:5], q6[:5]), "the checked path must start at the current pose"


def test_executor_refuses_a_path_that_starts_inside_a_piece():
    w, mo, q6 = _colliding_start()
    mo.srv.exec_check = mo._exec_clear
    qg = mo.ready_pose().copy()
    path = [mo.q_now() + (qg - mo.q_now()) * f for f in np.linspace(0.1, 1.0, 12)]
    with pytest.raises(TorqueInfeasible, match="starts"):
        mo.srv.run_mj(path)
