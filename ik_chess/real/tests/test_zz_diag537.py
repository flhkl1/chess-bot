"""TEMPORARY diagnostic (#537): what carries over between placement-retry attempts. Removed after the run."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import hashlib, json, random, re
import chess, numpy as np
import pytest
from real.driver import MockDriver
import real.tests.test_session as T
import ik_chess.motion as M

ADDR = re.compile(r"0x[0-9a-f]+")


def sig(v, depth=0):
    if isinstance(v, np.ndarray):
        return f"nd{v.shape}:{hashlib.md5(np.ascontiguousarray(v).tobytes()).hexdigest()[:8]}"
    if isinstance(v, (int, float, str, bool, type(None), np.floating, np.integer)):
        return repr(v)
    if isinstance(v, (dict, list, set, tuple)):
        try:
            return f"{type(v).__name__}{len(v)}:{hashlib.md5(ADDR.sub('', repr(v)[:20000]).encode()).hexdigest()[:8]}"
        except Exception:
            return f"{type(v).__name__}{len(v)}"
    return "obj:" + type(v).__name__


def snap(tag, tw):
    out = {}
    for oname, o in (("tw", tw), ("mo", tw.mo), ("w", tw.w), ("srv", tw.w.srv), ("cl", tw.mo.cl), ("player", tw.player)):
        for k, v in vars(o).items():
            if k in ("m", "d", "pm", "pd") or callable(v) or type(v).__module__.startswith("mujoco"):
                continue
            out[f"{oname}.{k}"] = sig(v)
    w = tw.w
    out["np_global_rng"] = hashlib.md5(repr(np.random.get_state()[1][:5]).encode()).hexdigest()[:8] + str(np.random.get_state()[2])
    out["py_random"] = hashlib.md5(repr(random.getstate()[1][:5]).encode()).hexdigest()[:8]
    out["w.rng"] = hashlib.md5(repr(w.rng.bit_generator.state).encode()).hexdigest()[:8]
    out["qpos"] = sig(np.array(w.d.qpos)); out["qvel"] = sig(np.array(w.d.qvel)); out["time"] = repr(float(w.d.time))
    out["cl.n_calls"] = repr(tw.mo.cl.n_calls)
    return out


@pytest.mark.parametrize("run", [("OFF", False), ("ON", True), ("OFF2", False), ("ON2", True)], ids=["r1_OFF", "r2_ON", "r3_OFF", "r4_ON"])
def test_diag(run):
    name, flag = run
    M.HOME_FLOOR = flag
    s0 = T.sess(T.DRY)
    s = T.sess(T.FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
    board, mv = T.AFTER_E4, chess.Move.from_uci("e7e5")
    rest = s.plan_to_rest(board)
    q0 = s.q_now() if rest is None else np.asarray(rest.traj[-1], float)
    tw = s.twin
    mo, w = tw.mo, tw.w
    st = {"att": 0}
    orig_impl, orig_gh = tw._plan_move_impl, mo.go_home

    def impl(*a, **k):
        st["att"] += 1
        print("SIG " + json.dumps({"run": name, "att": st["att"], "sig": snap(name, tw)}, sort_keys=True), flush=True)
        return orig_impl(*a, **k)

    def gh(*a, **k):
        n = next((x for x in w.names if w.where.get(x) == ("sq", "e5")), None)
        e = 1000 * float(np.linalg.norm(w.pos(n)[:2] - np.asarray(w.L.square_xy("e5")))) if n else -1
        print(f"ERR {name} att{st['att']} go_home start: pawn err {e:.3f} mm", flush=True)
        return orig_gh(*a, **k)

    tw._plan_move_impl, mo.go_home = impl, gh
    plan = tw.plan_move(board, mv, q0, None)
    n = next((x for x in w.names if w.where.get(x) == ("sq", "e5")), None)
    e = 1000 * float(np.linalg.norm(w.pos(n)[:2] - np.asarray(w.L.square_xy("e5"))))
    print(f"ERR {name} FINAL {e:.3f} mm after {st['att']} attempts", flush=True)
    M.HOME_FLOOR = True
