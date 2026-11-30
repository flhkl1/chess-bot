"""Worlds must build without any IK_MJ_MEMORY (#364, #369). With the stiff pad contact the two-robot worlds overflowed MuJoCo's automatic arena at world construction (the robots start inside each other, 230-680 contacts at step 1, #369):
this builds the largest worlds the tests and the scorecard use (two long arms with the full start position as in simtest/band.py, the stock arm on team27, the long arm on b57) with STIFF_PAD_CONTACT and NO IK_MJ_MEMORY, and checks
(1) construction and the first steps succeed, (2) the peak arena use stays under half the arena set in scene.ARENA_BYTES (a 2x margin), (3) the arena size does not change the physics (bit-identical state after 250 steps).
The rail layout of PR #315 (reach_bwood.py) is covered when that file exists (peak 0.45 MB, one robot)."""
import sys
from pathlib import Path

import chess
import mujoco
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from ik_chess import scene  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.scene import ARENA_BYTES, STIFF_PAD_CONTACT  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _band_world(pset, monkeypatch):
    monkeypatch.delenv("IK_MJ_MEMORY", raising=False)
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set=pset)
    w = SimWorld(L, seed=5, arm="long", offset_frac=0.10, knight_tidy=True, jaw_contact=STIFF_PAD_CONTACT)
    w.setup(chess.Board())
    w.reset_arms()
    return w


def _scorecard_world(arm, board, monkeypatch):
    import scorecard as sc
    monkeypatch.delenv("IK_MJ_MEMORY", raising=False)
    L = sc.make_layout(arm, board, sc.MC.resolve_set("measured"), sc.NEAR_GAP[(arm, board)], sc.RISER_MM.get((arm, board), 5.5) * 1e-3, sc.default_wrist(arm))
    w = SimWorld(L, seed=1, arm=sc.MC.ARMS[arm], offset_frac=0.10, knight_tidy=True, jaw_contact=STIFF_PAD_CONTACT)
    w.setup(chess.Board())
    w.reset_arms()
    return w


@pytest.mark.parametrize("which", ["band_polyhaven", "band_kripner", "stock_team27", "long_b57"])
def test_largest_worlds_build_with_stiff_pads_and_no_env(which, monkeypatch):
    w = {"band_polyhaven": lambda: _band_world("polyhaven_staunton", monkeypatch), "band_kripner": lambda: _band_world("kripner", monkeypatch),
         "stock_team27": lambda: _scorecard_world("stock", "team27", monkeypatch), "long_b57": lambda: _scorecard_world("long", "b57", monkeypatch)}[which]()
    assert w.m.narena == ARENA_BYTES or w.m.narena >= ARENA_BYTES - 4096
    for _ in range(50):
        mujoco.mj_step(w.m, w.d)
    peak = int(w.d.maxuse_arena) + int(w.d.maxuse_stack)
    assert peak < ARENA_BYTES // 2, f"{which}: peak MuJoCo memory {peak / 2**20:.1f} MiB is over half the arena ({ARENA_BYTES / 2**20:.0f} MiB)"


def test_arena_size_does_not_change_the_physics(monkeypatch):
    """Same world, two arena sizes: bit-identical qpos after 250 steps (the arena is memory, not a solver setting)."""
    monkeypatch.setenv("IK_MJ_MEMORY", "400000000")
    L = layout_for(0.057, "long", two_robots=False, border=0.025, piece_set="polyhaven_staunton")
    a = SimWorld(L, seed=3, arm="long", offset_frac=0.10, knight_tidy=True)
    monkeypatch.setenv("IK_MJ_MEMORY", str(ARENA_BYTES))
    b = SimWorld(L, seed=3, arm="long", offset_frac=0.10, knight_tidy=True)
    assert a.m.narena != b.m.narena
    for _ in range(250):
        mujoco.mj_step(a.m, a.d)
        mujoco.mj_step(b.m, b.d)
    assert np.array_equal(a.d.qpos, b.d.qpos)


def test_rail_layout_builds_with_stiff_pads_and_no_env(monkeypatch):
    import importlib.util as u
    p = Path(__file__).resolve().parents[1] / "scripts" / "reach_bwood.py"
    if not p.exists():
        pytest.skip("reach_bwood.py (PR #315) is not on this branch")
    monkeypatch.delenv("IK_MJ_MEMORY", raising=False)
    sp = u.spec_from_file_location("rbw", p)
    R = u.module_from_spec(sp)
    sp.loader.exec_module(R)
    L, _ = R.rb.build(R.J, 5)
    w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0, jaw_contact=STIFF_PAD_CONTACT)
    w.setup(chess.Board())
    w.reset_arms()
    for _ in range(50):
        mujoco.mj_step(w.m, w.d)
    assert int(w.d.maxuse_arena) + int(w.d.maxuse_stack) < ARENA_BYTES // 2
