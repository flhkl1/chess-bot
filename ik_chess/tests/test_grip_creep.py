"""A held piece must not creep in the jaws (IK_NOSLIP default, bead cb-soue). With MuJoCo's default noslip_iterations 0 a pad contact slowly slides under a steady load (a known solver artifact, not real friction physics): a grasped pawn crept
1.65 mm, a knight 2.9 mm and a rook 0.8 mm in 7 s of holding still (dibs 5194), and board-surface's ridge f2f4 seed 4 pawn slid out of the jaws on the carry. With noslip_iterations 5 the same holds move 0.001-0.006 mm (dibs 5195). The sim default is now 5;
IK_NOSLIP=0 stays as an opt-out. Limit: drift of the piece relative to the gripper over 7 s of holding still under 0.1 mm. One world per piece (about 1 GB): run through dibs. From ik_chess/: python -m pytest tests/test_grip_creep.py -q"""
import os
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.arm import TrackingError  # noqa: E402
from ik_chess.motion import Fail, Skills  # noqa: E402
from simtest import band  # noqa: E402

LIMIT_MM = 0.1


def test_default_is_noslip_5_and_the_opt_out_still_works(monkeypatch):
    monkeypatch.delenv("IK_NOSLIP", raising=False)
    assert band.build_world("polyhaven_staunton", "long", 5).m.opt.noslip_iterations == 5
    monkeypatch.setenv("IK_NOSLIP", "0")
    assert band.build_world("polyhaven_staunton", "long", 5).m.opt.noslip_iterations == 0


@pytest.mark.parametrize("typ", [pytest.param("pawn", marks=pytest.mark.xfail(strict=True, reason="#523: open-loop stock-arm grasp misses under the realistic servo default (#478, #480: real stock tip error 4-12 mm vs ~2 mm tolerance); the jaws close beside the piece")), pytest.param("knight", marks=pytest.mark.xfail(condition=os.environ.get("GITHUB_ACTIONS") != "true", strict=True, raises=(AssertionError, Fail, TrackingError), reason="#466 (passes on GitHub runners, platform-dependent: local 6.6 mm tracking error vs 4.4 mm limit; ci/README.md Parity): long arm at the current spring's -7 deg floor this scenario fails (it passes with IK_SPRING=post, -55); fixed by the spring fix (#138/#464) or new layouts (#345)")), pytest.param("rook", marks=pytest.mark.xfail(strict=True, reason="#523: open-loop stock-arm grasp misses under the realistic servo default (#478, #480: real stock tip error 4-12 mm vs ~2 mm tolerance); the jaws close beside the piece"))])
def test_a_held_piece_does_not_creep_in_the_jaws(typ, monkeypatch):
    monkeypatch.delenv("IK_NOSLIP", raising=False)           # the DEFAULT
    w = band.build_world("polyhaven_staunton", "long", 5)
    name = min([n for n in w.names if n.startswith("w_" + band.TYPES[typ] + "_")], key=lambda n: abs("abcdefgh".index(w.meta["piece_start"][n][0]) - 3.5))
    w.reset_arms()
    mo = Skills(w, 0)
    srv = mo.srv
    mo.pick(name, w.pos(name)[:2])
    qc = srv.q_cmd.copy()
    for _ in range(int(1.0 / srv.dt)):
        srv.tick(qc)

    def rel():
        R = w.d.xmat[mo.rb["gbody"]].reshape(3, 3)
        return R.T @ (w.pos(name) - w.d.site_xpos[mo.rb["site"]])
    p0 = rel()
    for _ in range(int(7.0 / srv.dt)):
        srv.tick(qc)
    creep = 1000 * float(np.linalg.norm(rel() - p0))
    assert creep < LIMIT_MM, f"{typ} crept {creep:.3f} mm in 7 s of holding still (limit {LIMIT_MM} mm; IK_NOSLIP={w.m.opt.noslip_iterations})"
