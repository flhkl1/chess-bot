"""A full probe session in the physics twin (dry run: nothing real moves). The arm leaves home, visits the planned wrist views over the planned (collision-checked)
legs, observes through the MODELLED sensor (sim_eval.modelled_read) and comes home, all as MuJoCo physics with the pieces standing; every arm-vs-piece contact on
every physics tick is recorded, and the pieces are compared before and after. The twin comes from housing_check.build_variant (measured or official housing); per-tick EXPLICIT distances (not contacts) are recorded for the housing and the arm."""
from __future__ import annotations

import time

import numpy as np

from ik_chess import arm as _arm

from . import sim_eval as SE
from .probe_planner import Library, ProbePlanner, board_conf, update_with_read
from .housing_check import ExplicitMonitor
from .rig import Rig
from .transit import TransitPlanner
from .visibility import expected_vis_from, view_stats


def usable_library(tw, lib: Library, max_size=800, per_square=6):
    """Poses inside the twin's OWN joint limits (jlo/jhi: narrowed by the wrist-roll cap and the stop margins) and the executor's strict band; a library built for another hardware variant or
    an older limit set is thereby safe to reuse (every leg to a pose is still planned and cleared against THIS twin's housing)."""
    lo, hi = tw.srv.strict_range
    lo, hi = np.maximum(lo[:5], tw.jlo[:5]), np.minimum(hi[:5], tw.jhi[:5])
    ok = np.flatnonzero(((lib.q > lo) & (lib.q < hi)).all(1))
    return lib.subset(ok).prune(per_square=per_square, max_size=max_size)


def run_session(tw, rig: Rig, lib: Library, board, seed=0, eta_fixed=0.05, eta_wrist=0.01, rho=0.0, target=0.99, max_rounds=10, log=print):
    mo, w, cl = tw.mo, tw.w, tw.mo.cl
    from .housing_check import assert_housing_covered
    assert_housing_covered(tw)
    rng = np.random.default_rng(seed)
    tw._begin(np.asarray(_arm.HOME_Q, float).copy(), board)
    before = w.snapshot()
    arm_g = set(cl.arm_g.tolist())
    piece_g = {int(g): n for n, gs in cl.piece_g.items() for g in gs}
    contacts, ticks = {}, [0]

    def hook(s):
        ticks[0] += 1
        d = w.d
        for i in range(d.ncon):
            g1, g2 = int(d.contact.geom1[i]), int(d.contact.geom2[i])
            for a, b in ((g1, g2), (g2, g1)):
                if a in arm_g and b in piece_g and d.contact.dist[i] < 0.0005:
                    contacts[(cl.pm.geom(a).name, piece_g[b])] = min(contacts.get((cl.pm.geom(a).name, piece_g[b]), 1.0), float(d.contact.dist[i]))
    tw.srv.hooks.append(hook)
    mon = ExplicitMonitor(tw)
    tw.srv.hooks.append(mon.hook)
    tp = TransitPlanner(tw)
    pl = ProbePlanner(rig, lib, target=target)
    t0 = time.time()
    # truth and the fixed-camera read (modelled)
    truth = np.zeros(64, int)
    cls_of = {"P": 1, "N": 2, "B": 3, "R": 4, "Q": 5, "K": 6}
    for s, p in board.piece_map().items():
        truth[s] = cls_of[p.symbol().upper()] + (0 if p.color else 6)
    types = SE.to_types(truth)
    P = np.full((64, 13), 1 / 13)
    shared = {}
    fx = {n: view_stats(rig, n) for n in rig.cams}
    for n, st in fx.items():
        vt = expected_vis_from(rig, rig.cams[n].cam.center, np.arange(64), types[None, :])[0] * st["in_frame"]
        P = update_with_read(P, SE.modelled_read(truth, vt, np.full(64, eta_fixed), rho, shared, rng), st["vis"], pl.obs.beta)
    bc0 = board_conf(P)
    pl.update_visibility(P, n_boards=6)
    mo.leave_home()
    mo.flush()
    q = mo.q_now()[:5]
    visited, plan_s, sim_s = [], 0.0, 0.0
    for _ in range(max_rounds):
        if board_conf(P) >= target:
            break
        tp0 = time.time()
        pl._legs = {}
        plan = pl.plan(P, q, max_views=3, leg=tp.leg)
        plan_s += time.time() - tp0
        if not plan.views:
            break
        j = plan.views[0]
        path = tp.leg(q, pl.lib.q[j])
        assert path is not None, "planner returned a view whose leg it cannot plan"
        t_sim = tw.srv.t
        mo._go(path)
        tw.srv.wait(pl.dwell)
        sim_s += tw.srv.t - t_sim
        px = pl.lib.px[j]
        vt = expected_vis_from(rig, pl.lib.T[j, :3, 3] * 1000.0, np.arange(64), types[None, :])[0] * (px >= pl.obs.px_min)
        R = SE.modelled_read(truth, vt, np.minimum(pl.obs.eta(px, pl.lib.el[j]) * (eta_wrist / pl.obs.eta0), 0.9), rho, shared, rng)
        P = update_with_read(P, R, pl.lib.vis[j] * (px >= pl.obs.px_min), pl.obs.beta)
        q = mo.q_now()[:5]
        visited.append(int(j))
    t_sim = tw.srv.t
    mo.go_home()
    sim_s += tw.srv.t - t_sim
    tw.srv.hooks.remove(hook)
    tw.srv.hooks.remove(mon.hook)
    knocked = w.knocked(before, ())
    out = dict(views=len(visited), contacts={f"{a}|{b}": d for (a, b), d in contacts.items()}, knocked=knocked, ticks=ticks[0], bc0=bc0, bc=board_conf(P),
               exact=bool((P.argmax(1) == truth).all()), plan_wall_s=plan_s, sim_motion_s=sim_s, legs_planned=tp.n_planned, wall_s=time.time() - t0, min_dist_mm=mon.report_mm(), min_dist_where={k: v[1] for k, v in mon.worst().items()})
    log(out)
    return out
