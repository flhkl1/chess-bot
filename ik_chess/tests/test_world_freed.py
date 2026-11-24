"""A dropped world must be freed by reference counting alone (no cyclic GC): SimWorld + Skills + Player with the cyclic collector DISABLED. `Player.__init__` set `Skills.emit` to a lambda closed over the Player, and the Player holds
the Skills: a Player <-> Skills cycle that kept the whole world (MjModel, MjData, per-robot Clearance copies, about 300 MB) alive until the next full collection, which CPython triggers on Python-object counts, not on native megabytes.
Loops that build a world per iteration (rail_exec, sim_export2, per-ply replans) grew 300 MB per iteration. One world plus one extra world; run through dibs. From ik_chess/: python -m pytest tests/test_world_freed.py -q"""
import gc
import sys
import weakref
from pathlib import Path

import chess
import psutil
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def _build():
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton", robot_white=True)
    w = SimWorld(L, seed=5, arm="long", offset_frac=0.10, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    mo = Skills(w, 0)
    pl = Player(w, mo, "oracle")
    return w, mo, pl


@pytest.fixture()
def gc_off():
    gc.collect()
    gc.disable()
    yield
    gc.enable()
    gc.collect()


def test_world_skills_player_are_freed_without_the_cyclic_gc(gc_off):
    w, mo, pl = _build()
    refs = [weakref.ref(x) for x in (w, mo, pl)]
    del w, mo, pl
    alive = [type(r()).__name__ for r in refs if r() is not None]
    assert not alive, f"still alive after del with the cyclic GC disabled (a reference cycle): {alive}"


def test_five_dropped_worlds_do_not_grow_memory_without_gc(gc_off):
    p = psutil.Process()
    w, mo, pl = _build()
    del w, mo, pl
    r0 = p.memory_info().rss
    for _ in range(5):
        w, mo, pl = _build()
        del w, mo, pl
    grew = (p.memory_info().rss - r0) / 1e6
    assert grew < 500, f"RSS grew {grew:.0f} MB over 5 dropped worlds (about 300 MB each when they wait for the cyclic GC)"
