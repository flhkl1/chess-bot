"""The runner's own probe (run.py probe -> Session.probe_surface), starting the descent 30 mm over the expected contact (not 14) and stopping
4 mm under it (not 12): the arm may hang 12-15 mm lower than FK says, and the free-air baseline (6 steps) must be taken before any contact."""
import sys
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
from real.session import Session
import real.cli as C
_orig = Session.probe_surface
def probe_surface(self, *a, **k):
    k["above_mm"], k["below_mm"] = 30.0, 4.0
    return _orig(self, *a, **k)
Session.probe_surface = probe_surface
C.main(sys.argv[1:])
