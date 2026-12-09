"""#556: IK_JITTER perturbs the sim's START pose only (the nightly jitter check); unset it is a bit-identical no-op. Pure Python on a stub world: no simulator step."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from types import SimpleNamespace

import numpy as np
import pytest

from ik_chess import world as W

Q = np.array([0.1, -0.5, 0.7, 0.2, -0.3, 0.05])


def _reset(monkeypatch, env):
    if env is None:
        monkeypatch.delenv("IK_JITTER", raising=False)
    else:
        monkeypatch.setenv("IK_JITTER", env)
    got = []
    stub = SimpleNamespace(servos=[SimpleNamespace(set_pose=got.append), SimpleNamespace(set_pose=got.append)], home_q=[Q.copy(), Q.copy()])
    W.SimWorld.reset_arms(stub)
    return got


@pytest.mark.parametrize("env", [None, ""])
def test_unset_jitter_is_a_bit_identical_no_op(monkeypatch, env):
    got = _reset(monkeypatch, env)
    assert all(g.tobytes() == Q.tobytes() for g in got)


def test_jitter_moves_only_the_five_arm_joints_by_about_the_amplitude(monkeypatch):
    a = _reset(monkeypatch, "7")
    assert all(g[5] == Q[5] for g in a)                                     # never the gripper
    d = np.concatenate([g[:5] - Q[:5] for g in a])
    assert np.all(d != 0) and np.abs(d).max() < 1e-8                         # default amplitude 1e-9 rad
    assert not np.array_equal(a[0], a[1])                                    # each robot draws its own


def test_jitter_is_a_pure_function_of_seed_and_amplitude(monkeypatch):
    assert all(np.array_equal(x, y) for x, y in zip(_reset(monkeypatch, "7"), _reset(monkeypatch, "7")))
    assert not np.array_equal(_reset(monkeypatch, "7")[0], _reset(monkeypatch, "8")[0])
    big, small = _reset(monkeypatch, "7:1e-4")[0], _reset(monkeypatch, "7")[0]
    assert np.abs(big[:5] - Q[:5]).max() > 1e-6 > np.abs(small[:5] - Q[:5]).max() * 100    # amplitude is honoured


def test_only_the_sim_world_reads_the_variable():
    """The real arm path never perturbs: nothing under ik_chess/real mentions IK_JITTER."""
    from pathlib import Path
    root = Path(__file__).resolve().parents[1] / "real"
    assert not [p.name for p in root.rglob("*.py") if "IK_JITTER" in p.read_text()]


def _report_module():
    import importlib.util
    from pathlib import Path
    spec = importlib.util.spec_from_file_location("jitter_report", Path(__file__).resolve().parents[2] / "ci" / "jitter_report.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


BASE = "XFAIL ik_chess/tests/a.py::t1 - #1\nok   rc=0   3.0s  ik_chess/tests/a.py\nFAIL rc=1   9.0s  ik_chess/tests/b.py\nFAILED ik_chess/tests/b.py::t2 - x\n"


def test_report_lists_only_outcome_changes(tmp_path):
    r = _report_module()
    (tmp_path / "base").mkdir(), (tmp_path / "s1").mkdir(), (tmp_path / "s2").mkdir()
    (tmp_path / "base" / "0.log").write_text(BASE)
    (tmp_path / "s1" / "0.log").write_text(BASE)                                                    # identical: no flips
    (tmp_path / "s2" / "0.log").write_text(BASE.replace("XFAIL ik_chess/tests/a.py::t1", "XPASS ik_chess/tests/a.py::t1") + "FAILED ik_chess/tests/c.py::t3 - y\n")
    flipped, text = r.report(tmp_path / "base", [tmp_path / "s1", tmp_path / "s2"])
    assert flipped
    assert "`s1`: 0 outcome flip" in text and "`s2`: 2 outcome flip" in text
    assert "ik_chess/tests/a.py::t1`: xfail -> xpass" in text and "ik_chess/tests/c.py::t3`: pass -> failed" in text
    assert "b.py::t2" not in text                                                                    # unchanged failures are not flips
    assert r.report(tmp_path / "base", [tmp_path / "s1"])[0] is False
