"""Diagnostic wrapper around Kripner's chess.sim.eval_e2e: same arguments, plus (a) the subtask scores log-prob(active) vs
log-prob(next) printed for world 0 at every replan and (b) every finished trial's qpos trace saved to <out>/traces.npz
so the trial can be rendered afterwards (render_trace.py). Used to find why the baseline ends 'done' without moving.

  cd <vla-chess> && PYTHONPATH=. python /path/to/diag_eval.py --ckpt ... --data local/king_reach_stock --schedule schedules/hard_v1.json --k 4 --envs 4 --out OUT
"""
import atexit
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
from chess.sim import eval_e2e as E  # noqa: E402
from chess.sim import truth  # noqa: E402

TRACES, CALLS = [], [0]
_Sig = truth.Signals


class Sig(_Sig):
    def __init__(self, trace, *a, **k):
        TRACES.append(np.asarray(trace, np.float32).copy())
        super().__init__(trace, *a, **k)


truth.Signals = Sig
_load = E._load_policy


def load(a):
    out = _load(a)
    policy = out[0]
    orig = policy.score_subtasks

    def logged(batch, ct, cm, n_cands=2):
        lp = orig(batch, ct, cm, n_cands=n_cands)
        CALLS[0] += 1
        if CALLS[0] % 3 == 1:
            print(f"[subtask] call {CALLS[0]} lp(active,next) per world: {[(round(float(r[0]), 2), round(float(r[1]), 2)) for r in lp.float().cpu()]}", flush=True)
        return lp
    policy.score_subtasks = logged
    return out


E._load_policy = load


def dump():
    if "--out" in sys.argv:
        out = Path(sys.argv[sys.argv.index("--out") + 1])
        if out.exists():
            np.savez_compressed(out / "traces.npz", **{f"t{i}": t for i, t in enumerate(TRACES)})
            print("saved", len(TRACES), "traces to", out / "traces.npz", flush=True)


atexit.register(dump)
sys.argv[0] = "chess.sim.eval_e2e"
raise SystemExit(E.main())          # not runpy: that would execute a fresh copy of the module without the patches
