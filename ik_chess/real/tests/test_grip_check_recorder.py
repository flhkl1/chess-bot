"""The recorder's log-only grip check: ticks of a real Nov 21 run (committed runs/<run>/joints.jsonl) fed to Recorder._grip_check become grip_close / grip_hold_end event lines; nothing is returned or raised.
Run from ik_chess/: python -m pytest real/tests/test_grip_check_recorder.py -q"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from real.recorder import Recorder  # noqa: E402

import gzip  # noqa: E402

TRACES = json.load(gzip.open(Path(__file__).resolve().parents[2] / "tests" / "data" / "grip_traces_nov21.json.gz", "rt"))["traces"]


def _events(tmp_path, run):
    rec = Recorder(tmp_path, session="t")
    for t, c, m in TRACES[run]:
        r = {"t": t, "cmd": [0] * 5 + [c], "meas": [0] * 5 + [m]}
        assert rec._grip_check(r, np.array(r["cmd"]), np.array(r["meas"])) is None          # log-only: returns nothing
    rec.close()
    return [json.loads(line) for line in open(tmp_path / "t" / "events.jsonl")]


def test_a_real_clean_pick_logs_a_holding_close_and_a_stable_hold(tmp_path):
    ev = _events(tmp_path, "20261121_181755")
    close = [e for e in ev if e["event"] == "grip_close"]
    end = [e for e in ev if e["event"] == "grip_hold_end"]
    assert close and close[0]["verdict"] == "holding" and end and end[0]["stable"]


def test_a_real_miss_logs_nothing_and_a_real_loss_is_logged(tmp_path):
    assert [e["verdict"] for e in _events(tmp_path / "a", "20261121_160613") if e["event"] == "grip_close"] == ["nothing"]
    assert any(e["event"] == "grip_lost" for e in _events(tmp_path / "b", "20261121_153226"))


def test_a_failing_grip_check_never_disturbs_the_recorder(tmp_path, monkeypatch):
    import ik_chess.grip_check as G

    def boom(*a, **k):
        raise RuntimeError("boom")
    rec = Recorder(tmp_path, session="x")
    monkeypatch.setattr(G, "GripWatch", boom)
    rec._grip_check({"t": 1.0, "load": [0] * 6}, np.zeros(6), np.zeros(6))
    rec.close()
