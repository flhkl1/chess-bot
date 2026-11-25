"""#335: building a Twin must not leave planner state behind that changes the NEXT Twin. `ik_chess.arm.LO / HI / HOME_Q` are process-wide arrays the planner clips to; a Twin sets HOME_Q from its
config's home_q_deg and narrows LO/HI. Outcomes of the twin tests depended on which twins had been built earlier in the process (the offset tests passed alone and failed in the full file:
a press/go_home waypoint at wrist flex -1.74 against a range of +-1.66, the HOME_Q a `home_q_deg` twin had left behind).
(1) the globals after a Twin equal what a fresh process has after its first Twin of that config, whatever Twins were built before;
(2) every waypoint of a planned move lies inside the servo's joint limits (`Servo._joint_limits()`), also when a rig with its own parking pose was built earlier.
Run from ik_chess/ (each case builds Twins, about 1.5 GB; through dibs): python -m pytest real/tests/test_twin_globals.py -q"""
import json
import os
import subprocess
import sys
import textwrap
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
import numpy as np
import pytest

from real.config import Config
from real.twin import Twin
from real.tests.test_boardlayout import make_model

IK = Path(__file__).resolve().parents[2]
REST_DEG = [-2.9, -99.83, 89.64, -99.94, 11.8, -9.5]          # Jack's parking pose (wrist flex -1.744 rad: beyond the +-1.66 model range)


def _bm():
    return make_model("black", cx=0.0, cy=242.4, yaw_files=180.0, z=0.0235 * 1000)


def _cfg(kind):
    if kind == "stock_rest":
        return Config(arm="stock", home_q_deg=REST_DEG, wrist_roll_max_deg=57.0)
    return Config(arm=kind)


def _globals():
    from ik_chess import arm as A
    return {"LO": A.LO.tolist(), "HI": A.HI.tolist(), "HOME_Q": A.HOME_Q.tolist()}


_FRESH = textwrap.dedent("""
    import os, sys, json
    os.environ.setdefault("MUJOCO_GL", "osmesa")
    sys.path[:0] = [{ik!r}]
    from real.config import Config
    from real.twin import Twin
    from real.tests.test_boardlayout import make_model
    from real.tests.test_twin_globals import _cfg, _bm, _globals
    Twin(_cfg({kind!r}), _bm())
    print("GLOBALS " + json.dumps(_globals()))
""")


def _fresh(kind):
    out = subprocess.run([sys.executable, "-c", _FRESH.format(ik=str(IK), kind=kind)], capture_output=True, text=True, cwd=IK, env={**os.environ, "PYTHONPATH": str(IK)})
    line = next((l for l in out.stdout.splitlines() if l.startswith("GLOBALS ")), None)
    assert line, out.stderr[-800:]
    return json.loads(line[8:])


@pytest.mark.parametrize("before,kind", [("extended", "extended"), ("stock", "extended"), ("stock_rest", "extended"), ("extended", "stock"), ("stock_rest", "stock")])
def test_a_twin_leaves_the_same_globals_whatever_twins_came_before(before, kind):
    want = _fresh(kind)
    Twin(_cfg(before), _bm())
    Twin(_cfg(kind), _bm())
    got = _globals()
    for k in want:
        assert np.allclose(got[k], want[k], atol=1e-9), f"after a {before} Twin, the {kind} Twin leaves {k} = {np.round(got[k], 4).tolist()}, a fresh process has {np.round(want[k], 4).tolist()}"


def test_every_waypoint_of_a_planned_move_is_inside_the_servo_range_after_a_rig_with_its_own_parking_pose():
    Twin(_cfg("stock_rest"), _bm())                       # leaves its parking pose (wrist flex -1.744 rad) in HOME_Q
    tw = Twin(_cfg("extended"), _bm())
    lo, hi = tw.w.srv._joint_limits()
    q0 = tw.ready_q()
    b = chess.Board()
    b.push_uci("e2e4")
    plan = tw.plan_move(b, chess.Move.from_uci("e7e5"), q0)
    assert plan.ok, plan.why
    over = np.maximum(lo - plan.traj[:, :5], plan.traj[:, :5] - hi).max()
    assert over <= 1e-9, f"a waypoint handed to the servo is {over:.3f} rad outside Servo._joint_limits()"
