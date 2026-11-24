"""Planner-logic evaluation against a MODELLED sensor (not a recognition result; user rule: the sim never evaluates recognition).

Truth boards: random legal positions (random play) and arbitrary positions (any class on any square, so no kings, nine queens, ...).
Modelled reads (explicit assumptions, swept in `--grid`):
  a square is read informatively with probability = its TRUE visible fraction from that camera (neighbours' real pieces block it);
  informative: the reported class is right with prob 1-eta, else a wrong class, the same wrong class as an earlier read with prob rho
  (systematic confusion: correlated looks); hidden: a CONFIDENT random class (the worst case: the reader does not know it is blind).
  The reader reports probs (1-eta) on its class (calibrated for the visible case). Fusion = probe_planner.update_with_read (a stand-in for
  percep-model's read_views) with weights = EXPECTED visibility (what the planner can know), exponent beta.
Metrics: probes needed, path time, declared board_conf, exact-board success, and the success rate AMONG boards declared >= target."""
from __future__ import annotations

import argparse
import json
import time

import chess
import numpy as np

from .probe_planner import Library, ObsModel, ProbePlanner, board_conf, update_with_read
from .rig import Rig
from .visibility import expected_vis_from, view_stats

PIECE_CLS = {(chess.PAWN, True): 1, (chess.KNIGHT, True): 2, (chess.BISHOP, True): 3, (chess.ROOK, True): 4, (chess.QUEEN, True): 5, (chess.KING, True): 6}


def truth_board(kind, rng):
    t = np.zeros(64, int)
    if kind == "legal":
        b = chess.Board()
        for _ in range(int(rng.integers(0, 70))):
            mv = list(b.legal_moves)
            if not mv or b.is_game_over():
                break
            b.push(mv[int(rng.integers(len(mv)))])
        for s, p in b.piece_map().items():
            t[s] = PIECE_CLS[(p.piece_type, True)] + (0 if p.color else 6)
    else:
        occ = rng.random(64) < 0.4
        t[occ] = rng.integers(1, 13, occ.sum())
    return t


def to_types(t):
    return np.where(t == 0, -1, (t - 1) % 6)


def modelled_read(truth, vis_true, eta, rho, shared, rng):
    """-> probs (64,13). `shared` {square: wrong class} is the history of earlier errors on that square (all cameras). Correlation rho: where an earlier read erred, THIS read
    repeats that same wrong class with probability rho (the shared hard case: the same piece fools both cameras), on top of its own independent error rate eta.
    (This is the adversarial reading of 'rho'; the milder 'a wrist error repeats the fixed error with prob rho' is dominated by it.) Hidden squares read a confident random class."""
    out = np.full((64, 13), 1 / 13)
    for s in range(64):
        if rng.random() < vis_true[s]:
            c = int(truth[s])
            if s in shared and rng.random() < rho:
                c = shared[s]
            elif rng.random() < eta[s]:
                c = int(rng.choice([k for k in range(13) if k != truth[s]]))
                shared.setdefault(s, c)
        else:
            c = int(rng.integers(13))
        p = np.full(13, eta[s] / 12)
        p[c] = 1 - eta[s]
        out[s] = p
    return out


FIXED_READ_S = 2.0      # ASSUMED: capture + both fixed-camera reads (percep-model's reader time is not measured here; replace with its number)
WRIST_READ_S = 0.5      # ASSUMED: one wrist capture + read, per look (dwell/settling is already in the planner's per-view dwell)


def _bins(rig, T, sq):
    """(elevation bin, azimuth bin) of the camera at pose T as seen from square sq: elevation < 45 / >= 45 deg, azimuth in 90-degree quadrants."""
    v = T[:3, 3] * 1000.0 - rig.centres[sq]
    el = np.degrees(np.arctan2(v[2], np.hypot(v[0], v[1])))
    return int(el >= 45), int(((np.degrees(np.arctan2(v[1], v[0])) + 360) % 360) // 90)


def needy_squares(looks, flagged, min_looks=2):
    """Mitigation: squares whose fixed reads disagreed (or stayed unsure) need >= min_looks informative wrist looks from DIFFERENT elevation or azimuth bins."""
    out = []
    for s in flagged:
        ls = looks.get(s, [])
        if not any(a != b for a in ls for b in ls) or len(ls) < min_looks:
            out.append(s)
    return out


def run_board(rig, lib, planner, truth, fx_stats, eta_fixed, eta_wrist, rho, beta, target, rng, max_rounds=16, mitigate=False):
    shared = {}
    P = np.full((64, 13), 1 / 13)
    types = to_types(truth)
    fixed_argmax = []
    for name, st in fx_stats.items():
        vt = expected_vis_from(rig, rig.cams[name].cam.center, np.arange(64), types[None, :])[0] * st["in_frame"]
        R = modelled_read(truth, vt, np.full(64, eta_fixed), rho, shared, rng)
        fixed_argmax.append(R.argmax(1))
        P = update_with_read(P, R, st["vis"], beta)
    bc0 = board_conf(P)
    flagged = [s for s in range(64) if len(set(int(a[s]) for a in fixed_argmax)) > 1] if mitigate else []      # the fixed cameras disagreed on the class (agreeing-and-wrong is invisible to any such rule)
    looks = {}
    q = np.zeros(5)
    n_views, t_path, rounds = 0, 0.0, 0
    obs = planner.obs
    while rounds < max_rounds:
        need = needy_squares(looks, flagged) if mitigate else []
        if board_conf(P) >= target and not need:
            break
        Pplan = P.copy()
        allow = None
        if need:                                              # the stop rule is not met until the needy squares have their diverse looks: plan on them as if unseen
            Pplan[need] = 1 / 13
            allow = np.ones_like(planner.lib.px, bool)
            for s in need:
                for j in range(len(planner.lib.q)):
                    b = _bins(rig, planner.lib.T[j], s)
                    if b in looks.get(s, []):
                        allow[j, s] = False
        plan = planner.plan(Pplan, q, max_views=3, allow=allow)
        if not plan.views:
            break
        j = plan.views[0]
        t_path += plan.times[0]
        px, el = lib.px[j], lib.el[j]
        eta = np.minimum(obs.eta(px, el), 0.9)
        vt = expected_vis_from(rig, lib.T[j, :3, 3] * 1000.0, np.arange(64), types[None, :])[0] * (px >= obs.px_min)
        R = modelled_read(truth, vt, eta, rho, shared, rng)
        w = lib.vis[j] * (px >= obs.px_min)
        if mitigate:                                          # a wrist read that contradicts the current call flags the square too
            for s_ in np.flatnonzero((w > 0.5) & (R.argmax(1) != P.argmax(1))):
                if int(s_) not in flagged:
                    flagged.append(int(s_))
        P = update_with_read(P, R, w, beta)
        for s in np.flatnonzero(w > 0.5):
            looks.setdefault(int(s), []).append(_bins(rig, lib.T[j], int(s)))
        q = lib.q[j]
        n_views += 1
        rounds += 1
    need = needy_squares(looks, flagged) if mitigate else []
    declared = bool(board_conf(P) >= target and not need)
    return dict(bc0=bc0, bc=board_conf(P), views=n_views, path_s=t_path, total_s=FIXED_READ_S + t_path + WRIST_READ_S * n_views,
                exact=bool((P.argmax(1) == truth).all()), wrong_sq=int((P.argmax(1) != truth).sum()), declared=declared, flagged=len(flagged))


def summarise(rs):
    d = [r for r in rs if r["declared"]]
    tot = np.array([r["total_s"] for r in rs])
    pth = np.array([r["path_s"] for r in rs])
    return dict(n=len(rs), median_views=float(np.median([r["views"] for r in rs])), declared_frac=len(d) / len(rs),
                exact_rate_declared=(float(np.mean([r["exact"] for r in d])) if d else None), n_declared=len(d), wrong_declared=int(sum(not r["exact"] for r in d)),
                exact_rate_all=float(np.mean([r["exact"] for r in rs])), mean_bc0=float(np.mean([r["bc0"] for r in rs])),
                path_s_p50=float(np.median(pth)), path_s_p90=float(np.percentile(pth, 90)), total_s_p50=float(np.median(tot)), total_s_p90=float(np.percentile(tot, 90)))


_G = {}


def _init(lib_path, lib_size, target):
    rig = Rig.load()
    lib = Library.load(lib_path).prune(per_square=5, max_size=lib_size)
    _G.update(rig=rig, lib=lib, fx={n: view_stats(rig, n) for n in rig.cams}, target=target)


def _job(args):
    cfg, kind, boards, mitigate, seed = args
    rig, lib, fx, target = _G["rig"], _G["lib"], _G["fx"], _G["target"]
    pl = ProbePlanner(rig, lib, ObsModel(eta0=cfg["eta_wrist"], beta=cfg["beta"]), target=target)    # the planner knows the (assumed) wrist reliability
    pl.update_visibility(np.full((64, 13), 1 / 13), n_boards=6)
    rng = np.random.default_rng(seed)
    rs = [run_board(rig, lib, pl, truth_board(kind, rng), fx, cfg["eta_fixed"], cfg["eta_wrist"], cfg["rho"], cfg["beta"], target, rng, mitigate=mitigate) for _ in range(boards)]
    return dict(cfg=cfg, kind=kind, mitigate=mitigate, **summarise(rs))


def main():
    import multiprocessing as mp
    ap = argparse.ArgumentParser()
    ap.add_argument("--lib", required=True)
    ap.add_argument("--boards", type=int, default=20)
    ap.add_argument("--out", required=True)
    ap.add_argument("--target", type=float, default=0.99)
    ap.add_argument("--lib-size", type=int, default=250)
    ap.add_argument("--grid", action="store_true")
    ap.add_argument("--procs", type=int, default=1)
    ap.add_argument("--mitigate", choices=("no", "yes", "both"), default="no")
    ap.add_argument("--eta-fixed", type=float, nargs="+", default=[0.05])
    ap.add_argument("--rhos", type=float, nargs="+", default=[0.0, 0.3, 0.6])
    a = ap.parse_args()
    if a.grid:
        cfgs = [dict(eta_fixed=ef, eta_wrist=ew, rho=rho, beta=0.7) for ef in a.eta_fixed for ew in (0.005, 0.01, 0.02, 0.05) for rho in a.rhos]
    else:
        cfgs = [dict(eta_fixed=a.eta_fixed[0], eta_wrist=0.01, rho=0.0, beta=0.7)]
    mits = {"no": [False], "yes": [True], "both": [False, True]}[a.mitigate]
    jobs = [(c, k, a.boards, m, 1) for c in cfgs for k in ("legal", "arbitrary") for m in mits]
    with mp.Pool(a.procs, initializer=_init, initargs=(a.lib, a.lib_size, a.target)) as pool:
        res = []
        for r in pool.imap(_job, jobs):
            res.append(r)
            print(json.dumps(r), flush=True)
    json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
