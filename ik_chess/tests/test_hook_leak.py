"""A discarded Skills (Motion) must be collectable. `Motion.__init__` registered `self._btn_hook` on the world's shared clock hooks and `_plan_exec` set `srv.exec_check = self._exec_clear`; neither was ever undone, so every Skills ever
built on a world (band sweeps, replans, one Player per move) stayed alive with its model copy (Clearance: copy.copy(w.m) + MjData, ~50-100 MB) and its duplicate hook ran on every physics tick (215 MB/min growth in the band sweeps,
12.7 GB in one process). Needs one world (about 1 GB): run through dibs. Run from ik_chess/: python -m pytest tests/test_hook_leak.py -q"""
import gc
import sys
import weakref
from pathlib import Path

import psutil
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


@pytest.fixture()
def world():
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton", robot_white=True)
    w = SimWorld(L, seed=5, arm="long", offset_frac=0.10, knight_tidy=True)
    w.reset_arms()
    return w


def _live(hooks):
    """Hooks that would still run a Motion method (weak wrappers whose Motion died do not count)."""
    return [h for h in hooks if not getattr(h, "dead", lambda: False)()]


def test_discarded_skills_are_collected_and_leave_no_hook(world):
    w = world
    base = len(_live(w.servos[0].hooks))
    refs = []
    for _ in range(6):
        mo = Skills(w, 0)
        refs.append(weakref.ref(mo))
        del mo
    gc.collect()
    assert all(r() is None for r in refs), f"{sum(r() is not None for r in refs)} of 6 discarded Skills are still alive (held by the world's hooks)"
    assert len(_live(w.servos[0].hooks)) == base, "hooks of dead Skills are still registered"


def test_exactly_one_button_hook_per_live_skills(world):
    w = world
    base = len(_live(w.servos[0].hooks))
    a = Skills(w, 0)
    assert len(_live(w.servos[0].hooks)) == base + 1
    b = Skills(w, 0)
    assert len(_live(w.servos[0].hooks)) == base + 2
    del a, b
    gc.collect()
    assert len(_live(w.servos[0].hooks)) == base


def test_exec_check_never_points_at_a_dead_skills(world):
    w = world
    mo = Skills(w, 0)
    mo._set_exec_check() if hasattr(mo, "_set_exec_check") else None
    r = weakref.ref(mo)
    del mo
    gc.collect()
    assert r() is None, "srv.exec_check keeps the discarded Skills alive"


def test_building_many_skills_does_not_grow_memory(world):
    w = world
    p = psutil.Process()
    for _ in range(2):
        Skills(w, 0)
    gc.collect()
    r0 = p.memory_info().rss
    for _ in range(12):
        Skills(w, 0)
    gc.collect()
    grew = (p.memory_info().rss - r0) / 1e6
    assert grew < 300, f"RSS grew {grew:.0f} MB over 12 discarded Skills"
