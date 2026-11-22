"""Repo-wide pytest setup (issue #167: deterministic, bounded-memory, order-independent test runs).

1. `ik_chess/` (the dir that holds the `ik_chess` package) goes first on sys.path. Run from the repo root, the outer `ik_chess/` directory is an
   implicit namespace package that shadowed the real one for test files without their own sys.path line ("cannot import name 'scene' from 'ik_chess' (unknown location)").
2. Environment knobs that make a run a pure function of its inputs (never of wall-clock or machine load): see _DETERMINISTIC_ENV.
3. Per test: global RNGs reseeded, matplotlib figures closed, garbage collected, so a finished test's MuJoCo models/data/renderers
   (each SimWorld is about 1 GB, cyclic garbage) are freed before the next test builds its own.
4. SIMTESTS_RSS=path: append `rss_gb  delta_mb  nodeid` after every test (memory diagnosis; see ci/README.md).
"""
import gc
import os
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "ik_chess"))

_DETERMINISTIC_ENV = {
    # motion.py caps one via-pose search at 3 s of WALL-CLOCK: a loaded machine (CI, dibs neighbours) then takes a different plan than an idle one.
    # The search is already bounded by max_cands, so lifting the time cap keeps it finite and makes the plan machine-independent.
    "IK_DIRECT_BUDGET_S": "1e9",
}
for _k, _v in _DETERMINISTIC_ENV.items():
    os.environ.setdefault(_k, _v)

import numpy as np  # noqa: E402
import pytest  # noqa: E402


@pytest.fixture(autouse=True)
def _seed_close_figures_and_collect():
    random.seed(0)
    np.random.seed(0)
    yield
    plt = sys.modules.get("matplotlib.pyplot")
    if plt is not None:
        plt.close("all")
    # Memory (#167 item 9): a SimWorld (MjModel + MjData + the per-robot Clearance / TorqueModel copies) is about 1 GB, and it is CYCLIC garbage (world <-> skills <->
    # player <-> servo hooks). CPython's collector triggers on the count of Python objects, not on the native megabytes behind them, so finished worlds piled up
    # (+1 GB per test, 3-4 GB per file on a runner, 8-10 GB locally) until a lucky collection. Collect after every test.
    if not os.environ.get("SIMTESTS_NO_GC"):
        for k in ("last_type", "last_value", "last_traceback", "last_exc"):      # pytest leaves the last FAILED test's traceback here: its frames keep that test's whole world alive
            if hasattr(sys, k):
                setattr(sys, k, None)          # SIMTESTS_NO_GC=1 reproduces the old behaviour (for before/after numbers)
        gc.collect()


_RSS = os.environ.get("SIMTESTS_RSS")
if _RSS:
    import psutil
    _last = [psutil.Process().memory_info().rss]

    @pytest.hookimpl(trylast=True)
    def pytest_runtest_teardown(item, nextitem):
        r = psutil.Process().memory_info().rss
        with open(_RSS, "a") as f:
            f.write(f"{r / 1e9:.3f} {(r - _last[0]) / 1e6:+.0f} {item.nodeid}\n")
        _last[0] = r
