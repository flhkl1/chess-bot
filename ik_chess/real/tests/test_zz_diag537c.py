"""TEMPORARY (#537): test_camera_plan's flow, but the move starts from the exact parking pose s.home instead of the end of the go-home plan."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess, numpy as np, pytest
from real.driver import MockDriver
import real.tests.test_session as T
import ik_chess.motion as M


@pytest.mark.parametrize("flag", [False, True, False, True], ids=["OFF", "ON", "OFF2", "ON2"])
def test_diag(flag):
    M.HOME_FLOOR = flag
    s0 = T.sess(T.DRY)
    s = T.sess(T.FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
    board, mv = T.AFTER_E4, chess.Move.from_uci("e7e5")
    rest = s.plan_to_rest(board)
    q_end = s.q_now() if rest is None else np.asarray(rest.traj[-1], float)
    q0 = np.asarray(s.home, float).copy()
    print(f"HYG flag={flag} rest_plan={rest is not None} |q_end-home|max={np.abs(q_end[:5]-q0[:5]).max():.2e}", flush=True)
    tw = s.twin
    w, mo = tw.w, tw.mo
    n_att = [0]
    orig = mo.go_home
    def gh(*a, **k):
        n_att[0] += 1
        n = next(x for x in w.names if w.where.get(x) == ("sq", "e5"))
        print(f"HYG flag={flag} att{n_att[0]} pawn err at go_home start {1000*float(np.linalg.norm(w.pos(n)[:2]-np.asarray(w.L.square_xy('e5')))):.3f} mm", flush=True)
        return orig(*a, **k)
    mo.go_home = gh
    plan = tw.plan_move(board, mv, q0, None)
    n = next(x for x in w.names if w.where.get(x) == ("sq", "e5"))
    e = 1000 * float(np.linalg.norm(w.pos(n)[:2] - np.asarray(w.L.square_xy("e5"))))
    print(f"HYG flag={flag} FINAL {e:.3f} mm ok={plan.ok}", flush=True)
    M.HOME_FLOOR = True
