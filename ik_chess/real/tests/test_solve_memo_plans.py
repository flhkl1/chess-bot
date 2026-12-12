"""The Kin.solve memo (arm._install_solve_memo, IK_SOLVE_CACHE=1) on the real runner's twin, LONG arm config: plan the same moves with the memo off and then on IN THE SAME PROCESS (same platform,
same BLAS) and require the plans to be bit for bit equal: planned joint stream bytes, ok / why, the grasp and place logs, the plan's kinds, and the IK work counter (n_res, the planner's budget unit).
The plies are the ones that plan slowly on the real arm (#439): castle O-O, back-rank bishop Bg7-f6 beside a knight, back-rank rook Rf8-e8 beside the king, plus a capture. The wall time of each plan,
memo off and on, goes to $OUT_DIR/solve_memo_plan_times.json (and the test log); speed is reported, not asserted. Run on GitHub: ci-run.yml with this file as the command.
With numba installed the same comparison runs over IK_SOLVER=numba (the memo wraps the compiled solver)."""
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "ik_chess")]

CASES = [("Nf3 g6 d4 Bg7 c4 Nf6 Nc3", "O-O", "castle"),
         ("d4 g6 c4 Bg7 Nc3 d6 e4", "Bf6", "Bg7-f6"),
         ("d4 g6 c4 Bg7 Nc3 d6 e4 Nf6 Nf3 O-O Be2", "Re8", "Rf8-e8"),
         ("e4 d5 exd5", "Qxd5", "capture")]


def _session():
    from real.boardlayout import load_model
    from real.config import Config
    from real.session import DRY, Session
    cfg = Config.load(str(ROOT / "calib" / "ik_real_long.json"))
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    return Session(cfg, load_model(str(ROOT / "calib" / "board_model_long.json")), DRY, out=lambda *a, **k: None, sleep=lambda x: None)


def _plan_all(label):
    import chess
    s = _session()
    tw = s.twin
    k = tw.mo.kin
    q0 = np.asarray(s._sim_q[:5], float)
    k.solve(k.fk(q0)[0] + np.array([0.01, 0.0, 0.0]), 0.0, 0.0, q0)          # warm-up (numba compiles on the first call)
    out = {}
    for line, san, name in CASES:
        b = chess.Board()
        for t in line.split():
            b.push(b.parse_san(t))
        mv = b.parse_san(san)
        tw.mo.grasp_log.clear()
        tw.mo.place_log.clear()
        n0, t0 = k.n_res, time.time()
        plan = tw.plan_move(b, mv, s._sim_q.copy(), None)
        out[name] = dict(secs=time.time() - t0, n_res=k.n_res - n0, ok=bool(plan.ok), why=str(plan.why),
                         traj=np.asarray(plan.traj, float).tobytes(), kinds=list(getattr(plan, "kinds", []) or []),
                         grasps=repr(tw.mo.grasp_log), places=repr(tw.mo.place_log))
        print(f"[{label}] {name}: ok={plan.ok} {out[name]['secs']:.1f} s, n_res {out[name]['n_res']}", flush=True)
    return out


@pytest.mark.parametrize("solver", ["python", "numba"])
def test_memo_plans_are_bitwise_the_plain_plans_and_report_the_plan_time(solver, monkeypatch):
    from ik_chess import arm
    monkeypatch.setenv("IK_SOLVE_CACHE", "1")
    if solver == "numba":
        pytest.importorskip("numba")
        from ik_chess import ik_numba
        monkeypatch.setenv("IK_SOLVER", "numba")
        monkeypatch.setattr(arm.Kin, "solve", arm.Kin.solve)             # restored on exit
        ik_numba.install(arm.Kin)
    else:
        monkeypatch.setenv("IK_SOLVER", "")
    plain_solve = arm.Kin.solve
    off = _plan_all(f"{solver} memo off")
    arm._install_solve_memo(arm.Kin)
    try:
        assert arm.Kin.solve is not plain_solve, "the memo was not installed"
        on = _plan_all(f"{solver} memo on")
    finally:
        arm.Kin.solve = plain_solve
    rows = {}
    for name in off:
        a, b = off[name], on[name]
        rows[name] = dict(off_s=round(a["secs"], 1), on_s=round(b["secs"], 1), speedup=round(a["secs"] / max(b["secs"], 1e-9), 2), n_res_off=a["n_res"], n_res_on=b["n_res"], ok=a["ok"])
    outdir = Path(os.environ.get("OUT_DIR", "out"))
    outdir.mkdir(parents=True, exist_ok=True)
    (outdir / f"solve_memo_plan_times_{solver}.json").write_text(json.dumps(rows, indent=1))
    print(json.dumps(rows, indent=1))
    for name in off:
        a, b = off[name], on[name]
        for key in ("ok", "why", "traj", "kinds", "grasps", "places", "n_res"):
            assert a[key] == b[key], f"{solver} {name}: {key} differs between memo off and on"
