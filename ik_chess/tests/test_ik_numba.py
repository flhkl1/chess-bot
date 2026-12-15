"""#367: the compiled IK solver (ik_chess/ik_numba.py, IK_SOLVER=numba).
* its forward kinematics equals MuJoCo's on random configurations of EVERY arm variant (stock, long, long with the wrist camera housing, long on the rail at two carriage positions): tolerance 1e-9 (m, and unitless axes);
* a mutation (a flipped joint axis) FAILS that check, so the check can fail;
* it accepts and rejects the same targets as the numeric solver on a fixed target set, and the joint differences are reported;
* two runs are bit-identical; the import fails loudly (with the install command) without numba.
Run from ik_chess/ through dibs (one world at a time, about 1.5 GB): MUJOCO_GL=osmesa python -m pytest tests/test_ik_numba.py -q -s"""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import gc
import json
import subprocess
import sys
from pathlib import Path

import chess
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "ik_chess"), str(ROOT / "ik_chess" / "scripts"), str(ROOT / "tools" / "simul_render")]

FK_TOL = 1e-9
BAND = (6e-4, 2.0, 0.07)            # ik_path's acceptance test


def _world(variant):
    from ik_chess.world import SimWorld
    if variant == "rail":
        import games
        import rail_bwood
        from real.wrist_housing import housing_geoms
        setup = json.loads((ROOT / "calib/ik_real.json").read_text())["setup"]
        WG = housing_geoms(ROOT / "calib/wrist_hand_eye.json", setup["wrist_housing"])
        J = json.loads((ROOT / "hardware/simul_rail/layout_Bwood_lean.json").read_text())
        fen, _uci, _ = games.position("immortal", 13)
        L, bd = rail_bwood.build(J, 2, None)
        b = chess.Board(fen)
        L = L.with_(robot_white=(bool(b.turn),), yaw_deg=(180.0 if bd["row"] == 1 else 0.0) + (180.0 if b.turn else 0.0), wrist_geoms=WG)
        w = SimWorld(L, seed=7, arm="ext:140,150", offset_frac=0.0)
        w.setup(b)
        w.reset_arms()
        return w
    import matrix_check as MC
    import scorecard as SC
    arm, board, wrist = {"stock": ("stock", "team27", "none"), "long": ("long", "b57", "none"), "long_camera": ("long", "b57", "team")}[variant]
    L = SC.make_layout(arm, board, MC.resolve_set("measured"), SC.NEAR_GAP[(arm, board)], SC.RISER_MM.get((arm, board), 5.5) * 1e-3, wrist)
    w = SimWorld(L, seed=1, arm=MC.ARMS[arm], offset_frac=0.0, knight_tidy=True)
    w.setup(chess.Board())
    w.reset_arms()
    return w


VARIANTS = ["stock", "long", "long_camera", "rail"]


def test_numba_forward_kinematics_equals_mujoco_on_every_arm_variant():
    from ik_chess import arm as A, ik_numba as N
    worst = {}
    for v in VARIANTS:
        w = _world(v)
        rng = np.random.default_rng(1)
        stops = [None] if v != "rail" else [0.0, -0.12]
        for x in stops:
            kin = w.kins[0]
            if x is not None:
                kin.set_rail(x)
            qs = [A.LO + (A.HI - A.LO) * rng.uniform(0, 1, 5) for _ in range(60)]
            err, ok = N.check_fk(kin, qs, tol=FK_TOL)
            worst[(v, x)] = err
            assert ok, f"{v} rail {x}: compiled FK differs from MuJoCo by {err:.3e} (tolerance {FK_TOL})"
        del w
        gc.collect()
    print("\nmax |numba FK - MuJoCo FK| per variant:", {f"{k[0]}@{k[1]}": f"{e:.1e}" for k, e in worst.items()})


def test_a_flipped_joint_axis_fails_the_forward_kinematics_check():
    from ik_chess import arm as A, ik_numba as N
    w = _world("long")
    kin = w.kins[0]
    c = N.kin_constants(kin)
    bad_ax = c[1].copy()
    bad_ax[2] = -bad_ax[2]                                     # the elbow axis flipped
    mutated = (c[0], bad_ax) + tuple(c[2:])
    rng = np.random.default_rng(2)
    qs = [A.LO + (A.HI - A.LO) * rng.uniform(0, 1, 5) for _ in range(30)]
    err, ok = N.check_fk(kin, qs, consts=mutated, tol=FK_TOL)
    assert not ok and err > 1e-3, f"the mutation was not detected (max difference {err:.3e})"
    assert N.check_fk(kin, qs, tol=FK_TOL)[1]                  # and the unmutated constants pass


def _targets(kin, n_reach=80, n_random=40):
    from ik_chess import arm as A
    rng = np.random.default_rng(11)
    T = []
    for _ in range(n_reach):
        q = A.LO + (A.HI - A.LO) * rng.uniform(0.1, 0.9, 5)
        p, _R = kin.fk(q)
        tilt, yaw = kin.tilt_yaw_deg(q)
        T.append((p, yaw, tilt, q + rng.normal(0, 0.2, 5)))          # a pose that exists, from a seed 0.2 rad away
    for _ in range(n_random):
        p = np.array([kin.pan_xy[0] + rng.uniform(-0.6, 0.6), kin.pan_xy[1] + rng.uniform(-0.6, 0.6), rng.uniform(0.0, 0.4)])
        T.append((p, rng.uniform(-3, 3), float(rng.choice([0, 8, -8, 15, -15, 30])), A.HOME_Q[:5]))
    return T


def _accepted(r):
    return r[1] < BAND[0] and r[2] < BAND[1] and abs(r[3]) < BAND[2]


def test_numba_solver_makes_the_same_accept_reject_decisions_as_the_numeric_solver():
    from ik_chess import arm as A, ik_numba as N
    numeric = getattr(A.Kin, "solve_numeric", None) or A.Kin.solve        # the default solver whatever IK_SOLVER selected
    for v in ("stock", "long"):
        w = _world(v)
        kin = w.kins[0]
        dq, flips, acc = [], [], 0
        for i, (p, yaw, tilt, seed) in enumerate(_targets(kin)):
            n0 = kin.n_res
            a = numeric(kin, p, yaw, tilt, seed, iters=60)
            n1 = kin.n_res
            b = N.solve(kin, p, yaw, tilt, seed, iters=60)
            # the planner's search budgets (Motion._work, #307) count IK cost in Kin.n_res: the compiled solver must count exactly what the numeric one counts
            assert kin.n_res - n1 == n1 - n0, f"{v} target {i}: numba counted {kin.n_res - n1} residual evaluations, the numeric solver {n1 - n0}"
            acc += _accepted(a)
            if _accepted(a) != _accepted(b):
                flips.append(i)
            elif _accepted(a):
                dq.append(float(np.abs(a[0] - b[0]).max()))
        dq = np.array(dq)
        print(f"\n{v}: {acc} of 120 accepted by the numeric solver; decision flips {flips}; joint difference (rad) over the {len(dq)} accepted by both: median {np.median(dq):.2e}, p99 {np.percentile(dq, 99):.2e}, max {dq.max():.2e}")
        assert flips == [], f"{v}: accept/reject differs on targets {flips}"
        assert acc >= 60, "the fixed target set no longer exercises accepted solves"
        del w
        gc.collect()


def test_two_numba_runs_are_bit_identical():
    from ik_chess import ik_numba as N
    w = _world("long")
    kin = w.kins[0]
    for p, yaw, tilt, seed in _targets(kin, 20, 10):
        a = N.solve(kin, p, yaw, tilt, seed, iters=60)
        b = N.solve(kin, p, yaw, tilt, seed, iters=60)
        assert np.array_equal(a[0], b[0]) and a[1:] == b[1:]
    code = ("import sys, numpy as np; sys.path.insert(0, %r); from ik_chess import ik_numba as N; "
            "A = np.array([[0,0,1.0],[0,1.0,0],[1.0,0,0],[0,0,1.0],[0,1.0,0]]); N_ = N._solve(np.array([.3,.1,.05]), .4, 10., np.zeros(5), 60, 3e-4, -3*np.ones(5), 3*np.ones(5), np.zeros(2), A, A*.1, np.array([.3,.1,.2]), np.array([0,0,-1.0]), np.array([-1.0,0,0])); print(repr(N_[0].tobytes().hex()), N_[1])" % str(ROOT / "ik_chess"))
    outs = [subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, env={**os.environ, "PYTHONHASHSEED": str(s)}) for s in (0, 123)]
    assert all(o.returncode == 0 for o in outs), outs[0].stderr[-500:]
    assert outs[0].stdout == outs[1].stdout, "two interpreters (different hash seeds, compiled or from the cache) gave different bits"


def test_import_fails_loudly_without_numba_and_the_env_switch_installs_the_solver():
    code = "import sys; sys.modules['numba'] = None; sys.path.insert(0, %r); from ik_chess import ik_numba" % str(ROOT / "ik_chess")
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert r.returncode != 0 and "uv pip install" in r.stderr and "numba==" in r.stderr, r.stderr[-400:]
    # found by the heavy-tier gate with IK_SOLVER=numba in the environment: importing ik_numba BEFORE arm was a circular import (arm.py imports ik_numba at its end)
    code = "import sys; sys.path.insert(0, %r); from ik_chess import ik_numba; from ik_chess import arm; print(arm.Kin.solve.__module__)" % str(ROOT / "ik_chess")
    for env in ({**os.environ, "IK_SOLVER": "numba"}, {k: v for k, v in os.environ.items() if k != "IK_SOLVER"}):
        r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, env=env)
        assert r.returncode == 0, r.stderr[-500:]
    code = "import sys; sys.path.insert(0, %r); from ik_chess import arm; print(arm.Kin.solve.__module__, hasattr(arm.Kin, 'solve_numeric'))" % str(ROOT / "ik_chess")
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, env={**os.environ, "IK_SOLVER": "numba"})
    assert r.returncode == 0 and r.stdout.split() == ["ik_chess.ik_numba", "True"], (r.stdout, r.stderr[-400:])


def _play_hashes(solver, uci="e2e4"):
    """Plays one move in a fresh stock world with `solver` as Kin.solve and returns SHA-256 hashes of (every solve call with inputs and outputs, the planned TCP polylines, the executed commanded stream)."""
    import hashlib
    from ik_chess.arm import Kin
    from ik_chess.motion import Skills
    from ik_chess.player import Player
    from simtest import trace as T
    h = hashlib.sha256()
    saved = Kin.solve

    def wrapped(kin, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        r = solver(kin, p, yaw_j, tilt_deg, q0, iters, tol)
        h.update(np.asarray(p, float).tobytes() + np.float64(yaw_j).tobytes() + np.float64(tilt_deg).tobytes() + np.asarray(q0, float).tobytes() + np.asarray(r[0], float).tobytes()
                 + np.float64(r[1]).tobytes() + np.float64(r[2]).tobytes() + np.float64(r[3]).tobytes())
        return r
    Kin.solve = wrapped
    try:
        w = _world("stock")
        mos = [Skills(w, k, log=None) for k in range(2)]
        sink = []
        for m in mos:
            m.plan_sink = sink.append
        pl = Player(w, mos, "oracle")
        b = chess.Board()
        pl.reset(b)
        tr = T.attach(w, mos, 3, pl)
        res = pl.play(b, chess.Move.from_uci(uci))
        out = (bool(res.ok), h.hexdigest(), hashlib.sha256(repr([(d["robot"], d["kind"], d["pts"]) for d in sink]).encode()).hexdigest(), tr.digest())
    finally:
        Kin.solve = saved
    del w, mos, pl, tr
    gc.collect()
    return out


@pytest.fixture
def _dec10_settings():
    """From the Dec 10 rig branch (#367): the move is planned and executed with the launcher's settings (real/dec10_settings.py); with main's servo-lag
    model (#478) the move fails and the determinism check never runs (#615; user 2026-12-14, "fix everything")."""
    from real.dec10_settings import dec10_env
    with dec10_env():
        yield


@pytest.mark.usefixtures("_dec10_settings")
def test_a_planned_and_executed_move_is_bit_identical_when_repeated_with_numba():
    """Determinism rule: the same move twice in one process gives the same solve calls, planned paths and executed stream, bit for bit (the separate-process case is in test_two_numba_runs_are_bit_identical)."""
    from ik_chess import ik_numba as N
    a, b = _play_hashes(N.solve), _play_hashes(N.solve)
    assert a[0] and b[0], "the move did not succeed"
    assert a == b, f"numba runs differ: solve calls {a[1][:12]} vs {b[1][:12]}, planned paths {a[2][:12]} vs {b[2][:12]}, executed stream {a[3][:12]} vs {b[3][:12]}"


def test_the_repeatability_check_fails_for_a_solver_that_is_not_repeatable():
    """The same check on a deliberately state-dependent solver (its perturbation depends on a counter that survives between the two runs) must report a difference: the test above can fail."""
    from ik_chess import ik_numba as N
    calls = [0]

    def drifting(kin, p, yaw_j, tilt_deg, q0, iters=40, tol=3e-4):
        calls[0] += 1
        q, e, te, h = N.solve(kin, p, yaw_j, tilt_deg, q0, iters, tol)
        return q + 1e-12 * (calls[0] % 7), e, te, h
    a, b = _play_hashes(drifting), _play_hashes(drifting)
    assert a[1] != b[1], "the solve-call hash did not notice a solver whose results depend on hidden state"
