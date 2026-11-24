"""Demo-video tools (scripts/nomonitor.py and friends): the monitor replacement must log the first frame the real monitor WOULD have fired, never raise or touch the arm; the scripts must compile."""
import py_compile
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
import nomonitor  # noqa: E402


class _Srv:
    TRACK_LIMIT, TRACK_TICKS, TCP_DEV_MAX, TCP_DEV_FLOOR, TCP_CLEAR_MARGIN = 0.25, 5, 0.060, 0.003, 0.002

    def __init__(self):
        self.qm = np.zeros(6)
        self.touched = False

    def q(self):
        return self.qm

    def _fk_tcp(self, q):
        return np.array([q[0], 0.0, 0.0])           # tool tip x = joint 0 (1 rad = 1 m): a 0.03 rad error is 30 mm


def test_logs_the_first_trip_frame_and_changes_nothing():
    srv, tr = _Srv(), SimpleNamespace(q=[0] * 7)
    info = nomonitor.install(srv, tr)
    for k in range(8):                              # 8 ticks within the limit: no trip
        srv._monitor(np.zeros(6), clear=None)
    assert info["fail_frame"] is None
    srv.qm = np.array([0.08, 0, 0, 0, 0, 0.0])      # 80 mm off the plan > the 60 mm cap
    for k in range(4):
        srv._monitor(np.zeros(6), clear=None)
    assert info["fail_frame"] is None               # 4 ticks over: not yet (TRACK_TICKS = 5)
    srv._monitor(np.zeros(6), clear=None)           # the 5th: trips, and must NOT raise
    assert info["fail_frame"] == 7 and info["fail_dev_mm"] == 80.0
    srv.qm = np.zeros(6)
    srv._monitor(np.zeros(6), clear=None)
    assert info["fail_frame"] == 7                  # only the first trip is kept


def test_clearance_tightens_the_cap():
    srv, tr = _Srv(), SimpleNamespace(q=[])
    info = nomonitor.install(srv, tr)
    srv.qm = np.array([0.01, 0, 0, 0, 0, 0.0])      # 10 mm: fine in free space, over the cap of (clearance 5 mm - 2 mm = 3 mm floor)
    for _ in range(5):
        srv._monitor(np.zeros(6), clear=0.005)
    assert info["fail_frame"] == 0


def test_demo_scripts_compile():
    for f in ("record_departure_trace.py", "record_press_trace.py", "demo_before_after.py", "demo_before_after_v2.py", "nomonitor.py"):
        py_compile.compile(str(SCRIPTS / f), doraise=True, cfile=str(Path("/tmp") / f"{f}.pyc"))
