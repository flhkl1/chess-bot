"""#167: a plan must not depend on how fast the machine is. The planner's search budgets count evaluations (Clearance.n_calls, the via search's candidate count), never the wall clock; a wall-clock overrun is only logged.

The same grasp request is planned (1) on an idle process, (2) while the clock jumps 1000 s at every reading (a machine so slow that every old wall-clock budget would have expired), (3) while busy threads load the CPU.
All three must be BIT-identical (the joint path, the heading, the tilt, the clearance). Run from ik_chess/: python -m pytest tests/test_planner_determinism.py -q   (one world: 1.5 GB, run through dibs)"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess import motion  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


@pytest.fixture(scope="module")
def world():
    L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
    w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
    w.reset_arms()
    return w


def _plan(w, name):
    mo = Skills(w, 0)
    mo.clear_search = True
    p = mo.plan_descent(name, w.pos(name)[:2].copy(), mo.ready_pose()[:5], mo.z_top)
    return None if p is None else (np.asarray(p["qs"], float).tobytes(), float(p["yaw"]), p["tilt"], float(p["clear"]), float(p.get("nb", 0.0)), bool(p.get("blocked", False))), list(mo.clear_alts)


def _burn(stop):
    x = 0
    while not stop.is_set():
        x = (x * 31 + 7) % 1000003


@pytest.mark.parametrize("name", ["w_N_0", "w_P_4"])
def test_the_same_grasp_plan_is_bit_identical_idle_with_a_stalled_clock_and_under_load(world, name, monkeypatch):
    idle, alts_idle = _plan(world, name)
    assert idle is not None
    t = {"now": time.time()}

    def jumpy():
        t["now"] += 1000.0
        return t["now"]
    with monkeypatch.context() as m:
        m.setattr(time, "time", jumpy)
        m.setattr(time, "perf_counter", jumpy)
        stalled, alts_stalled = _plan(world, name)
    stop = threading.Event()
    th = [threading.Thread(target=_burn, args=(stop,), daemon=True) for _ in range(6)]
    for x in th:
        x.start()
    try:
        loaded, alts_loaded = _plan(world, name)
    finally:
        stop.set()
    assert stalled == idle, "the plan changed when the clock jumped: something still reads the wall clock as a switch"
    assert loaded == idle, "the plan changed under CPU load"
    strip = lambda a: [(x["kind"], x["piece"], x["chosen"], x["nb_mm"], x.get("evals")) for x in a]          # noqa: E731
    assert strip(alts_stalled) == strip(alts_idle) == strip(alts_loaded), "the clearance search chose differently or spent a different number of evaluations"


def test_no_search_budget_in_the_planner_reads_the_clock_as_a_switch():
    import inspect
    src = inspect.getsource(motion.Motion._clear_search) + inspect.getsource(motion.Motion._shortest_via)
    code = [l for l in src.splitlines() if ("time.time()" in l or "perf_counter()" in l) and "WARNING" not in l and "t0" not in l.split("=")[0].replace(" ", "") + ""]
    cond = [l.strip() for l in src.splitlines() if l.strip().startswith(("if ", "while ", "elif ")) and ("time.time" in l or "perf_counter" in l)]
    assert not [c for c in cond if "SAFETY_NET_S" not in c and "DIRECT_BUDGET_S" not in c], cond
    assert motion.CLEAR_SEARCH_MAX_EVALS > 0 and not hasattr(motion, "CLEAR_SEARCH_BUDGET_S")
