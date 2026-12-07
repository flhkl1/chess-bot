"""TEMPORARY diagnostic (#537): where does b_P_3 move in the e7e5 flow? Removed after the run."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess, numpy as np, mujoco
from real.driver import MockDriver
import real.tests.test_session as T


def test_diag():
    s0 = T.sess(T.DRY)
    s = T.sess(T.FULL, MockDriver(s0.ready, lag=1.0, piece_jaw=0.15), input_fn=lambda p: "y")
    board, mv = T.AFTER_E4, chess.Move.from_uci("e7e5")
    rest = s.plan_to_rest(board)
    q0 = np.asarray(s.home, float).copy()
    tw = s.twin
    mo, w = tw.mo, tw.w
    m = w.m
    st = {"gh": False, "tcp0": None, "b": False, "att": 0, "ncontact": {}}

    def pawn():
        return next((n for n in w.names if w.where.get(n) == ("sq", "e5")), None)

    def state():
        n = pawn()
        if n is None:
            return None, None, None
        err = 1000 * float(np.linalg.norm(w.pos(n)[:2] - np.asarray(w.L.square_xy("e5"))))
        R = w.d.xmat[w.bid[n]].reshape(3, 3)
        return n, err, float(np.degrees(np.arccos(np.clip(R[2, 2], -1, 1))))

    orig_open, orig_gh = mo._open, mo.go_home

    def op(*a, **k):
        r = orig_open(*a, **k)
        n, e, t = state()
        if n and mo.held is None:
            print(f"DIAG att{st['att']} (a) after jaws open t={w.d.time:.2f}: {n} err {e:.2f} mm tilt {t:.1f} deg", flush=True)
        return r

    def gh(*a, **k):
        st["att"] += 1
        if os.environ.get("DIAG_DEFER") == "1" and not mo._pq:
            qa = mo.q_now()
            qb = qa.copy()
            qb[1] -= 0.05        # a short deferred leg (the shoulder lift 0.05 rad) standing in for a queued retreat
            mo._go([qa + (qb - qa) * t for t in (0.25, 0.5, 0.75, 1.0)], defer=True)
        print(f"DIAG att{st['att']} go_home called with {len(mo._pq)} queued retreat points", flush=True)
        n, e, t = state()
        tcp = mo.kin.fk(mo.srv.q()[:5])[0] if False else w.d.site_xpos[mo.rb["site"]].copy()
        st.update(gh=True, tcp0=tcp, b=False, ncontact={})
        print(f"DIAG att{st['att']} go_home start t={w.d.time:.2f}: {n} err {e:.2f} mm tilt {t:.1f}", flush=True)
        try:
            return orig_gh(*a, **k)
        finally:
            st["gh"] = False
            mo.srv.wait(0.3)
            n, e, t = state()
            print(f"DIAG att{st['att']} (c) end of go_home t={w.d.time:.2f}: {n} err {e:.2f} mm tilt {t:.1f}; contacts: {st['ncontact']}", flush=True)

    mo._open, mo.go_home = op, gh
    if os.environ.get("DIAG_DEFER") == "1":
        import sys
        orig_flush = mo.flush

        def fl(*a, **k):
            fr = sys._getframe(1)
            if fr.f_code.co_filename.endswith("player.py") and mo._pq and mo._kind == "retreat":
                print(f"DIAG skipped the player's flush of {len(mo._pq)} queued retreat points (forces go_home to see a queued retreat)", flush=True)
                return None
            return orig_flush(*a, **k)

        mo.flush = fl
    _log = mo.log

    def lg(msg, *a, **k):
        if str(msg).startswith("go_home:"):
            print("DIAG LOG " + str(msg)[:400], flush=True)
        return _log(msg, *a, **k)

    mo.log = lg

    def hook(sv):
        if not st["gh"]:
            return
        n, e, t = state()
        if n is None:
            return
        tcp = w.d.site_xpos[mo.rb["site"]]
        if not st["b"] and np.linalg.norm(tcp - st["tcp0"]) >= 0.030:
            st["b"] = True
            print(f"DIAG att{st['att']} (b) TCP moved 30 mm t={w.d.time:.2f}: {n} err {e:.2f} mm tilt {t:.1f}", flush=True)
        bid = w.bid[n]
        for i in range(w.d.ncon):
            c = w.d.contact[i]
            b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
            if bid in (b1, b2):
                o = c.geom2 if b1 == bid else c.geom1
                ob = int(m.geom_bodyid[o])
                nm = m.body(ob).name
                if nm in ("world", "") or "board" in (m.geom(o).name or "") or ob == 0:
                    continue
                key = f"{nm}/{m.geom(o).name}"
                if key not in st["ncontact"]:
                    st["ncontact"][key] = (round(w.d.time, 2), round(1000 * float(c.dist), 2))
                    print(f"DIAG att{st['att']} CONTACT t={w.d.time:.2f} depth {1000 * float(c.dist):.2f} mm with {key}", flush=True)

    w.srv.hooks.append(hook)
    plan = tw.plan_move(board, mv, q0, None)
    n, e, t = state()
    print(f"DIAG FINAL plan ok {plan.ok}: {n} err {e:.2f} mm tilt {t:.1f} deg (test limit 4.0)", flush=True)
    for l in getattr(mo, "_diag_logs", []):
        print(l)
