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


def _hardware_header():
    """One line per fact that can change the last bits of a float: CPU model and flags, SIMD dispatch, BLAS kernel, libc (#556: the same SHA gave different sim results on different GitHub runners). Never raises."""
    lines = []
    try:
        model, flags = "?", ""
        with open("/proc/cpuinfo") as f:
            for ln in f:
                if ln.startswith("model name") and model == "?":
                    model = ln.split(":", 1)[1].strip()
                elif ln.startswith("flags") and not flags:
                    flags = ln.split(":", 1)[1]
        have = set(flags.split())
        keys = ("avx", "avx2", "fma", "avx512f", "avx512dq", "avx512vl", "avx512_vnni", "amx_tile")
        lines.append(f"hw: cpu={model!r} flags={','.join(k for k in keys if k in have)} nproc={os.cpu_count()} affinity={len(os.sched_getaffinity(0))}")
    except Exception as e:
        lines.append(f"hw: cpuinfo unavailable ({e!r})")
    try:
        from numpy._core._multiarray_umath import __cpu_features__ as feats
        on = sorted(k for k, v in feats.items() if v)
        lines.append(f"hw: numpy {np.__version__} SIMD enabled: {','.join(on)}")
    except Exception as e:
        lines.append(f"hw: numpy {np.__version__} SIMD info unavailable ({e!r})")
    try:
        from threadpoolctl import threadpool_info
        for d in threadpool_info():
            lines.append(f"hw: {d.get('user_api')} {d.get('internal_api')} {d.get('version')} core={d.get('architecture')} threads={d.get('num_threads')} layer={d.get('threading_layer')}")
    except Exception:
        lines.append("hw: threadpoolctl not installed (BLAS core type unknown)")
    try:
        import platform
        import mujoco
        lines.append(f"hw: mujoco {mujoco.__version__} libc {' '.join(platform.libc_ver())} python {platform.python_version()}")
    except Exception as e:
        lines.append(f"hw: mujoco/libc info unavailable ({e!r})")
    pins = {k: os.environ[k] for k in ("OPENBLAS_CORETYPE", "OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "NPY_DISABLE_CPU_FEATURES", "GLIBC_TUNABLES", "PYTHONHASHSEED", "MUJOCO_GL") if k in os.environ}
    lines.append(f"hw: env {pins}")
    return lines


def pytest_report_header(config):
    return _hardware_header()


def pytest_sessionstart(session):
    """ci/run_fast.py runs pytest with -q --no-header, which hides the header above: print the CPU in ONE line that -q does not hide, so every fast-tier log names its hardware (#556)."""
    try:
        tr = session.config.pluginmanager.get_plugin("terminalreporter")
        lines = _hardware_header()
        cpu = lines[0].split("cpu=", 1)[-1].split(" flags=")[0] if lines else "?"
        flags = lines[0].split(" flags=", 1)[-1].split(" nproc=")[0] if " flags=" in lines[0] else "?"
        blas = next((ln.split("core=")[1].split()[0] for ln in lines if "core=" in ln), "?")
        if tr is not None:
            tr.write_line(f"hw-line: cpu={cpu} flags={flags} blas-core={blas} env={os.environ.get('OPENBLAS_CORETYPE', '-')}/{'npy-pinned' if os.environ.get('NPY_DISABLE_CPU_FEATURES') else 'npy-unpinned'}")
    except Exception:      # noqa: BLE001  a header must never break a test run
        pass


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
