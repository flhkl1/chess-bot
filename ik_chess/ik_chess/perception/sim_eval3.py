"""Board-level calibration of the stop rule in simulation (structured reader model), for two certificates computed on the SAME runs:
  product : prod_s max_c of percep-model's fused per-square posterior (what `board_conf` was);
  hier    : board_conf with a latent per-board hardness (board_certify.HardnessPosterior), with the sharing fraction s of the model equal to the true s ('hier') or 0 ('hier0': misspecified).
Each board is probed up to 16 wrist views; at every step both certificates and the exactness of the corresponding argmax board are logged, so one run feeds
  * declared stats per rule: first step with conf >= 0.99 -> exact rate among declared boards (+ binomial 95% interval), path time at that step;
  * reliability: over all steps, conf bins vs the exact rate.
This shows the METHOD is self-consistent against the model that generated the data. It says nothing about calibration on the real rig (paired real captures, bad light: deferred by the user)."""
from __future__ import annotations

import argparse
import json

import numpy as np

from .board_certify import HardnessPosterior
from .probe_planner import Library, ObsModel, ProbePlanner, board_conf, update_with_read
from .reader_model import ReaderChannel, StructuredSensor
from .rig import Rig
from .sim_eval import FIXED_READ_S, WRIST_READ_S, to_types, truth_board
from .visibility import expected_vis_from, view_stats

BINS = [0.0, 0.5, 0.8, 0.9, 0.95, 0.99, 1.0001]
_G = {}


def _init(lib_path, lib_size):
    rig = Rig.load()
    lib = Library.load(lib_path).prune(per_square=5, max_size=lib_size)
    _G.update(rig=rig, lib=lib, fx={n: view_stats(rig, n) for n in rig.cams}, ch=ReaderChannel())


def run_board(cfg, kind, rng, pl, sensor, hp, hp0, target, max_rounds=16):
    rig, lib, fx, ch = _G["rig"], _G["lib"], _G["fx"], _G["ch"]
    truth = truth_board(kind, rng)
    types = to_types(truth)
    sensor.begin(truth, rng)
    P = np.full((64, 13), 1 / 13)
    reads, ws, scales = [], [], []
    for name, st in fx.items():
        vt = expected_vis_from(rig, rig.cams[name].cam.center, np.arange(64), types[None, :])[0] * st["in_frame"]
        R = sensor.read(vt, 1.0, "fixed")
        P = update_with_read(P, R, st["vis"], 0.7, ch.freq)
        reads.append(sensor.last_reads.copy()); ws.append(np.asarray(st["vis"], float)); scales.append(1.0)
    steps, q, tp = [], np.zeros(5), 0.0

    def log(nv):
        h, h0 = hp.certify(reads, ws, scales), hp0.certify(reads, ws, scales)
        steps.append(dict(nv=nv, path_s=tp, prod=board_conf(P), prod_exact=bool((P.argmax(1) == truth).all()), hier=h["conf"], hier_exact=bool((h["marg"].argmax(1) == truth).all()),
                          hier0=h0["conf"], hier0_exact=bool((h0["marg"].argmax(1) == truth).all()), m=h["m_mean"]))
    log(0)
    for r_ in range(max_rounds):
        if steps[-1]["prod"] >= target and steps[-1]["hier"] >= target:
            break
        plan = pl.plan(P, q, max_views=3)
        if not plan.views:
            break
        j = plan.views[0]
        tp += plan.times[0]
        px, el = lib.px[j], lib.el[j]
        vt = expected_vis_from(rig, lib.T[j, :3, 3] * 1000.0, np.arange(64), types[None, :])[0] * (px >= pl.obs.px_min)
        rel = float(np.median(np.minimum(pl.obs.eta(px, el) / pl.obs.eta0, 50.0)[px >= pl.obs.px_min]))
        R = sensor.read(vt, rel, "wrist", elev=el)
        w = lib.vis[j] * (px >= pl.obs.px_min)
        P = update_with_read(P, R, w, 0.7, ch.freq)
        reads.append(sensor.last_reads.copy()); ws.append(np.asarray(w, float)); scales.append(cfg["mw"] * rel)
        log(r_ + 1)
    return steps


def _job(args):
    cfg, kind, boards, target = args
    rig, lib, ch = _G["rig"], _G["lib"], _G["ch"]
    var = cfg["planner"]
    pl = ProbePlanner(rig, lib, ObsModel(eta0=0.01), target=target, channel=None if var == "A" else ch, wrist_scale=cfg["mw"], prefer_profile=(var == "C"), empty_floor=(0.001 if var == "C" else None))
    pl.update_visibility(np.full((64, 13), 1 / 13), n_boards=6)
    sensor = StructuredSensor(shared=cfg["s"], wrist_scale=cfg["mw"], channel=ch)
    hp, hp0 = HardnessPosterior(ch, sensor.k, cfg["s"]), HardnessPosterior(ch, sensor.k, 0.0)
    rng = np.random.default_rng(5)
    runs = [run_board(cfg, kind, rng, pl, sensor, hp, hp0, target) for _ in range(boards)]
    out = dict(cfg=cfg, kind=kind, n=boards)
    for rule in ("prod", "hier", "hier0"):
        dec = []
        for st in runs:
            d = next((x for x in st if x[rule] >= target), None)
            if d is not None:
                dec.append((d[rule + "_exact"], d["path_s"], d["nv"]))
        n = len(dec); k = int(sum(e for e, _, _ in dec))
        rel = []
        for lo, hi in zip(BINS[:-1], BINS[1:]):
            sel = [x for st in runs for x in st if lo <= x[rule] < hi]
            rel.append([lo, hi, len(sel), float(np.mean([x[rule + "_exact"] for x in sel])) if sel else None, float(np.mean([x[rule] for x in sel])) if sel else None])
        out[rule] = dict(declared=n / boards, n_declared=n, exact_declared=(k / n if n else None), wrong_declared=n - k,
                         path_p50=float(np.median([p for _, p, _ in dec])) if dec else None, path_p90=float(np.percentile([p for _, p, _ in dec], 90)) if dec else None,
                         views_p50=float(np.median([v for _, _, v in dec])) if dec else None, reliability=rel)
    out["bc0_prod"] = float(np.mean([st[0]["prod"] for st in runs])); out["bc0_hier"] = float(np.mean([st[0]["hier"] for st in runs]))
    out["exact0"] = float(np.mean([st[0]["prod_exact"] for st in runs]))
    return out


def main():
    import multiprocessing as mp
    ap = argparse.ArgumentParser()
    ap.add_argument("--lib", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--boards", type=int, default=200)
    ap.add_argument("--procs", type=int, default=4)
    ap.add_argument("--lib-size", type=int, default=250)
    ap.add_argument("--target", type=float, default=0.99)
    a = ap.parse_args()
    cfgs = [dict(s=s, mw=1.0, planner=v) for s in (0.0, 0.3, 0.6) for v in "ABC"]
    jobs = [(c, k, a.boards, a.target) for c in cfgs for k in ("legal", "arbitrary")]
    with mp.Pool(a.procs, initializer=_init, initargs=(a.lib, a.lib_size)) as pool:
        res = []
        for r in pool.imap(_job, jobs):
            res.append(r)
            print(json.dumps({k: v for k, v in r.items() if k in ("cfg", "kind", "n")} | {x: {kk: vv for kk, vv in r[x].items() if kk != "reliability"} for x in ("prod", "hier", "hier0")}), flush=True)
    json.dump(res, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()
