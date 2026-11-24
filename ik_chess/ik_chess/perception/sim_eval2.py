"""Planner evaluation against the STRUCTURED reader model (reader_model.py): class-dependent confusions, per-board hardness, shared errors with fraction s, calibrated reported probs.
Planner variants: A = the old symmetric-error planner; B = structured channel (class-dependent gains); C = B + tall-piece profile / high-oblique preference + skip confidently-empty squares.
Sensor hypotheses for profile views: 'none' (no benefit) or 'helps' (tall-piece error x0.5 and half of the shared errors not repeated): HYPOTHESES, not measurements.
Fusion = percep-model's fuse() with prior = the validation class frequencies divided out once per view, tau = 0.7 (stop rule: certified_conf with floor 0 here: the grid measures whether the declared boards are right)."""
from __future__ import annotations

import argparse
import json
import time

import numpy as np

from .probe_planner import Library, ObsModel, ProbePlanner, board_conf, update_with_read
from .reader_model import ReaderChannel, StructuredSensor
from .rig import Rig
from .sim_eval import FIXED_READ_S, WRIST_READ_S, truth_board
from .visibility import expected_vis_from, view_stats

_G = {}


def _init(lib_path, lib_size):
    rig = Rig.load()
    lib = Library.load(lib_path).prune(per_square=5, max_size=lib_size)
    _G.update(rig=rig, lib=lib, fx={n: view_stats(rig, n) for n in rig.cams}, ch=ReaderChannel())


def run_board(cfg, kind, rng, pl, sensor, target, max_rounds=16):
    rig, lib, fx, ch = _G["rig"], _G["lib"], _G["fx"], _G["ch"]
    from .sim_eval import to_types
    truth = truth_board(kind, rng)
    types = to_types(truth)
    sensor.begin(truth, rng)
    P = np.full((64, 13), 1 / 13)
    for name, st in fx.items():
        vt = expected_vis_from(rig, rig.cams[name].cam.center, np.arange(64), types[None, :])[0] * st["in_frame"]
        P = update_with_read(P, sensor.read(vt, 1.0, "fixed"), st["vis"], 0.7, ch.freq)
    bc0 = board_conf(P)
    q, nv, tp = np.zeros(5), 0, 0.0
    for _ in range(max_rounds):
        if board_conf(P) >= target:
            break
        plan = pl.plan(P, q, max_views=3)
        if not plan.views:
            break
        j = plan.views[0]
        tp += plan.times[0]
        px, el = lib.px[j], lib.el[j]
        vt = expected_vis_from(rig, lib.T[j, :3, 3] * 1000.0, np.arange(64), types[None, :])[0] * (px >= pl.obs.px_min)
        rel = np.minimum(pl.obs.eta(px, el) / pl.obs.eta0, 50.0)
        # per-square geometry factor (>= 1 at poor pixel size / low elevation); the sensor takes a scalar per call, so use the visible squares' median
        R = sensor.read(vt, float(np.median(rel[px >= pl.obs.px_min])), "wrist", elev=el)
        P = update_with_read(P, R, lib.vis[j] * (px >= pl.obs.px_min), 0.7, ch.freq)
        q, nv = lib.q[j], nv + 1
    return dict(bc0=bc0, bc=board_conf(P), views=nv, path_s=tp, total_s=FIXED_READ_S + tp + WRIST_READ_S * nv, exact=bool((P.argmax(1) == truth).all()),
                declared=bool(board_conf(P) >= target), wrong_sq=int((P.argmax(1) != truth).sum()))


def summarise(rs):
    d = [r for r in rs if r["declared"]]
    tot = np.array([r["total_s"] for r in rs]); pth = np.array([r["path_s"] for r in rs])
    return dict(n=len(rs), mean_bc0=float(np.mean([r["bc0"] for r in rs])), median_views=float(np.median([r["views"] for r in rs])), declared_frac=len(d) / len(rs),
                n_declared=len(d), exact_declared=(float(np.mean([r["exact"] for r in d])) if d else None), wrong_declared=int(sum(not r["exact"] for r in d)),
                exact_all=float(np.mean([r["exact"] for r in rs])), path_p50=float(np.median(pth)), path_p90=float(np.percentile(pth, 90)), total_p50=float(np.median(tot)), total_p90=float(np.percentile(tot, 90)))


def _job(args):
    cfg, kind, boards, target = args
    rig, lib, ch = _G["rig"], _G["lib"], _G["ch"]
    var = cfg["planner"]
    obs = ObsModel(eta0=0.01)
    pl = ProbePlanner(rig, lib, obs, target=target, channel=None if var == "A" else ch, wrist_scale=cfg["mw"], prefer_profile=(var == "C"), empty_floor=(0.001 if var == "C" else None))
    pl.update_visibility(np.full((64, 13), 1 / 13), n_boards=6)
    hyp = cfg["hyp"] == "helps"
    sensor = StructuredSensor(shared=cfg["s"], wrist_scale=cfg["mw"], profile_gain=0.5 if hyp else 1.0, profile_decorr=0.5 if hyp else 0.0, channel=ch)
    rng = np.random.default_rng(3)
    rs = [run_board(cfg, kind, rng, pl, sensor, target) for _ in range(boards)]
    return dict(cfg=cfg, kind=kind, **summarise(rs))


def main():
    import multiprocessing as mp
    ap = argparse.ArgumentParser()
    ap.add_argument("--lib", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--boards", type=int, default=40)
    ap.add_argument("--procs", type=int, default=4)
    ap.add_argument("--lib-size", type=int, default=250)
    ap.add_argument("--target", type=float, default=0.99)
    a = ap.parse_args()
    cfgs = [dict(s=s, mw=1.0, planner=v, hyp="none") for s in (0.0, 0.3, 0.6) for v in "ABC"]
    cfgs += [dict(s=s, mw=1.0, planner="C", hyp="helps") for s in (0.3, 0.6)] + [dict(s=0.3, mw=2.0, planner="B", hyp="none"), dict(s=0.3, mw=0.5, planner="B", hyp="none")]
    jobs = [(c, k, a.boards, a.target) for c in cfgs for k in ("legal", "arbitrary")]
    with mp.Pool(a.procs, initializer=_init, initargs=(a.lib, a.lib_size)) as pool:
        res = []
        for r in pool.imap(_job, jobs):
            res.append(r)
            print(json.dumps(r), flush=True)
    json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
