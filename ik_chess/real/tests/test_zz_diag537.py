import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess, numpy as np
from real.driver import MockDriver
import real.tests.test_session as T


def test_diag():
    s0 = T.sess(T.DRY)
    s = T.sess(T.FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
    board, mv = T.AFTER_E4, chess.Move.from_uci("e7e5")
    rest = s.plan_to_rest(board)
    q0 = s.q_now() if rest is None else np.asarray(rest.traj[-1], float)
    tw = s.twin
    mo = tw.mo
    logs = []
    mo.log = lambda *a, **k: logs.append(" ".join(str(x) for x in a))
    orig = mo.go_home
    def gh(*a, **k):
        w = tw.w
        pawn = next(n for n in w.names if w.where.get(n) == ("sq", "e5"))
        e = lambda: 1000 * float(np.linalg.norm(w.pos(pawn)[:2] - np.asarray(w.L.square_xy("e5"))))
        tcp = mo.kin.fk(mo.q_now()[:5])[0]
        print("DIAG before go_home: pawn err %.2f mm, pq=%d, q_now TCP z above board %.1f mm, at_home=%s" % (e(), len(mo._pq), 1000 * (tcp[2] - w.L.board_top), mo.at_home))
        r = orig(*a, **k)
        mo.srv.wait(0.3)
        print("DIAG after go_home: pawn err %.2f mm" % e())
        return r
    mo.go_home = gh
    plan = tw.plan_move(board, mv, q0, None)
    print("DIAG plan ok", plan.ok)
    for l in logs:
        if "go_home" in l or "retreat" in l:
            print("DIAG LOG", l[:300])
