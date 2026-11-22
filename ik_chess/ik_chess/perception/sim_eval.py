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


def modelled_read(truth, vis_true, eta, rho, prev_wrong, rng):
    """-> probs (64,13)."""
    out = np.full((64, 13), 1 / 13)
    for s in range(64):
        if rng.random() < vis_true[s]:
            c = truth[s]
            if rng.random() < eta[s]:
                if s in prev_wrong and rng.random() < rho:
                    c = prev_wrong[s]
                else:
                    c = int(rng.choice([k for k in range(13) if k != truth[s]]))
                prev_wrong[s] = c
        else:
            c = int(rng.integers(13))
        p = np.full(13, eta[s] / 12)
        p[c] = 1 - eta[s]
        out[s] = p
    return out


def run_board(rig, lib, planner, truth, fx_stats, eta_fixed, eta_wrist, rho, beta, target, rng, max_rounds=14, use_fixed=True):
    prev_wrong = {}
    P = np.full((64, 13), 1 / 13)
    types = to_types(truth)
    if use_fixed:
        for name, st in fx_stats.items():
            vt = expected_vis_from(rig, rig.cams[name].cam.center, np.arange(64), types[None, :])[0] * st["in_frame"]
            w = st["vis"]
            R = modelled_read(truth, vt, np.full(64, eta_fixed), rho, prev_wrong, rng)
            P = update_with_read(P, R, w, beta)
    bc0 = board_conf(P)
    q = np.zeros(5)
    n_views, t_total, rounds = 0, 0.0, 0
    obs = planner.obs
    while board_conf(P) < target and rounds < max_rounds:
        plan = planner.plan(P, q, max_views=3)
        if not plan.views:
            break
        j = plan.views[0]                           # execute the first view, observe, re-plan
        t_total += plan.times[0]
        px, el = lib.px[j], lib.el[j]
        eta = obs.eta(px, el) * (eta_wrist / obs.eta0)
        eta = np.minimum(eta, 0.9)
        vt = expected_vis_from(rig, lib.T[j, :3, 3] * 1000.0, np.arange(64), types[None, :])[0] * (px >= obs.px_min)
        R = modelled_read(truth, vt, eta, rho, prev_wrong, rng)
        w = (lib.vis[j] if lib.vis is not None else (px >= obs.px_min).astype(float))
        P = update_with_read(P, R, w, beta)
        q = lib.q[j]
        n_views += 1
        rounds += 1
    return dict(bc0=bc0, bc=board_conf(P), views=n_views, time_s=t_total, exact=bool((P.argmax(1) == truth).all()),
                wrong_sq=int((P.argmax(1) != truth).sum()), declared=bool(board_conf(P) >= target))


def summarise(rs, target):
    d = [r for r in rs if r["declared"]]
    return dict(n=len(rs), median_views=float(np.median([r["views"] for r in rs])), mean_time_s=float(np.mean([r["time_s"] for r in rs])),
                mean_bc0=float(np.mean([r["bc0"] for r in rs])), declared_frac=len(d) / len(rs),
                exact_rate_all=float(np.mean([r["exact"] for r in rs])),
                exact_rate_declared=(float(np.mean([r["exact"] for r in d])) if d else None),
                wrong_declared=int(sum(not r["exact"] for r in d)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--lib", required=True)
    ap.add_argument("--boards", type=int, default=20)
    ap.add_argument("--out", required=True)
    ap.add_argument("--target", type=float, default=0.99)
    ap.add_argument("--lib-size", type=int, default=250)
    ap.add_argument("--grid", action="store_true")
    a = ap.parse_args()
    rig = Rig.load()
    lib = Library.load(a.lib).prune(per_square=5, max_size=a.lib_size)
    obs = ObsModel()
    pl = ProbePlanner(rig, lib, obs, target=a.target)
    t = time.time()
    pl.update_visibility(np.full((64, 13), 1 / 13), n_boards=6)          # uniform-belief expected occlusion, cached for the whole evaluation
    print(f"library {len(lib.q)} poses, visibility {time.time() - t:.0f}s", flush=True)
    fx = {n: view_stats(rig, n) for n in rig.cams}
    cfgs = [dict(eta_fixed=0.05, eta_wrist=0.01, rho=0.0, beta=0.7)]
    if a.grid:
        cfgs = [dict(eta_fixed=ef, eta_wrist=ew, rho=rho, beta=0.7) for ef in (0.01, 0.05, 0.2) for ew in (0.01, 0.03, 0.1) for rho in (0.0, 0.5)]
    res = []
    for cfg in cfgs:
        for kind in ("legal", "arbitrary"):
            rng = np.random.default_rng(1)
            rs = [run_board(rig, lib, pl, truth_board(kind, rng), fx, cfg["eta_fixed"], cfg["eta_wrist"], cfg["rho"], cfg["beta"], a.target, rng) for _ in range(a.boards)]
            s = summarise(rs, a.target)
            res.append(dict(cfg=cfg, kind=kind, **s))
            print(cfg, kind, json.dumps(s), flush=True)
    json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
