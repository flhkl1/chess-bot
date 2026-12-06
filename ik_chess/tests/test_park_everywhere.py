"""USER RULE (2026-11-23, again 2026-11-25): the rest / park pose is the stock rest -- pan about 0, folded on its stops -- on EVERY layout, never sideways, and the arm there is clear of every piece and solid.
`World.park_q` is the stock rest (arm.HOME_Q); on rail layouts `_clear_park` may nudge it only when it is within 5 mm of a piece or solid, and only within the pan window checked here.
Layouts, each built by the builder the scripts use (scripts/simul_layouts.r_layout = departure_sweep's layout R at that board's stop, scripts/rail_bwood.build = B-wood lean, both with the rail axis and
the neighbour boards, pieces and clocks as obstacles): the single board, R (every board's station) and B-wood (every board's station), stock and extended arm.
Run from ik_chess/ (about 2.5 GB per case; through dibs): python -m pytest tests/test_park_everywhere.py -q"""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import rail_bwood  # noqa: E402
from simul_layouts import r_layout  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import PREF_CLEAR, Clearance  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

MAX_PAN_DEG = 10.0
ARMS = {"stock": "stock", "extended": "ext:140,150"}
CASES = ([("single", 0, a) for a in ARMS] + [("R", i, a) for i in range(8) for a in ARMS] + [("B-wood", i, a) for i in range(8) for a in ARMS])
XFAIL = {}        # (layout, station, arm) -> "#issue: why"; strict, filled only for a station that cannot satisfy both


def _layout(kind, i, arm):
    a = ARMS[arm]
    if kind == "single":
        return layout_for(0.04, a, two_robots=True, border=0.025)
    if kind == "R":
        return r_layout(i, a, rail=True, neighbours=True)
    J = json.loads((ROOT / "hardware" / "simul_rail" / "layout_Bwood_lean.json").read_text())
    return rail_bwood.build(J, i, arm=a)[0]


@pytest.mark.parametrize("kind,i,arm", [pytest.param(*c, marks=[pytest.mark.xfail(strict=True, reason=XFAIL[c])] if c in XFAIL else []) for c in CASES], ids=[f"{k}-{i}-{a}" for k, i, a in CASES])
def test_the_park_pose_faces_forward_and_is_clear_at_every_station(kind, i, arm):
    w = SimWorld(_layout(kind, i, arm), seed=3, arm=ARMS[arm], offset_frac=0.0)
    w.reset_arms()
    for k in range(w.nrob):
        q = np.asarray(w.park_q[k], float)
        pan = float(np.degrees(q[0]))
        d = float(Clearance(w, k).min_dist(q))
        assert abs(pan) <= MAX_PAN_DEG, f"{kind} station {i} {arm} robot {k}: park pan {pan:.1f} deg is sideways"
        assert d >= PREF_CLEAR, f"{kind} station {i} {arm} robot {k}: the park pose is {1000 * d:.1f} mm from a piece or solid (need >= {1000 * PREF_CLEAR:.0f})"
