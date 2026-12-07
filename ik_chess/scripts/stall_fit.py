"""#538: fit the long arm's servo tracking model to the real rig logs and score it held out by run.

Minimises the error of the replayer's own stall metric (1 s high-passed deviation at the TCP and every distal geom, mm) over the first 1.6 s of every hover / leave-home / aborted plan; free parameters: velocity lag
per joint (5), stick half-width per joint (5), one velocity-filter constant. Gravity droop and the load-dependent stick stay at the Dec 3 values (high-passed away over a 1 s hover). Prints the Dec 3 model's error, the
refit's, the 5-fold (by run) held-out error and each plan's measured vs predicted peak; writes the fit as json (servo_model.FIT_LONG_538 holds the committed values).
Logs: Jack's rig runs of 2026-12-06 / 12-07 (folders with events.jsonl + joints.jsonl: 20261206_23* and 20261207_02* on his machine; main's laptop has them in ~/.cache/claude-scratch/main/rig_20261206/<run> and
.../rig42_save/rig_20261207/runs/<run>, board models .../rig_20261207/board_model_long.{pre_ruler,ruler}.json). Not committed (size); the three stall prefixes are in real/tests/data/stall538_logs.json.
Run (heavy: MuJoCo twin, ~20 min: dibs) from ik_chess/:  python scripts/stall_fit.py --board-pre B1.json --board-post B2.json --out fit.json RUN_DIR..."""
import argparse
import json
import math
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np  # noqa: E402
from scipy.optimize import least_squares  # noqa: E402

from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.servo_model import TrackingParams, tracking_lag_series  # noqa: E402
from real.session import DRY, Session  # noqa: E402
from stall_replay import RIG, load_plans  # noqa: E402

# the Dec 3 long-arm model (realservo._LONG, droop rescaled from the P of the fit to today's P 32 on lift / elbow / flex)
DEC3 = TrackingParams(grav_rad_per_nm=(0.0, -0.03233556, 0.03134256, 0.01126707, 0.0), vel_tau_s=(0.08432082, 0.08862516, 0.06025791, 0.08128966, 0.0884018), vel_ema_s=(0.05, 0.1, 0.05, 0.05, 0.05),
                      play0_rad=(0.008, 0.004, 0.012, 0.004, 0.004), play_per_nm=(0.0, 0.0, 0.0, 0.04, 0.0))
WIN_S = 1.6


def hp_series(t, e, T=1.0):
    ema = e[0].copy()
    out = np.zeros_like(e)
    for k in range(len(t)):
        if k:
            ema = ema + (1 - math.exp(-(t[k] - t[k - 1]) / T)) * (e[k] - ema)
        out[k] = e[k] - ema
    return out


class Plan:
    pass


def mm(tw, ref, h):
    return np.array([1000 * np.linalg.norm(tw.points_of(ref[i] + h[i]) - tw.points_of(ref[i]), axis=1).max() for i in range(len(ref))])


def predict(o, prm):
    lag = tracking_lag_series(o.t, o.c, o.tau, prm)
    return mm(o.tw, o.c - lag[0], hp_series(o.t, -(lag - lag[0])))


def mk(x):
    return TrackingParams(grav_rad_per_nm=DEC3.grav_rad_per_nm, vel_tau_s=tuple(np.abs(x[:5])), vel_ema_s=(abs(x[10]),) * 5, play0_rad=tuple(np.abs(x[5:10])), play_per_nm=DEC3.play_per_nm)


def resid(x, pls):
    prm = mk(x)
    return np.concatenate([(predict(o, prm) - o.hp_meas)[o.win] for o in pls])


def peaks(prm, pls):
    return np.array([o.hp_meas[o.win].max() for o in pls]), np.array([predict(o, prm)[o.win].max() for o in pls])


def report(prm, pls, tag):
    m, p = peaks(prm, pls)
    rr = np.concatenate([(predict(o, prm) - o.hp_meas)[o.win] for o in pls])
    print(f"{tag}: tick rms {np.sqrt((rr ** 2).mean()):.2f} mm; per-plan peak error rms {np.sqrt(((p - m) ** 2).mean()):.2f} mm, bias {np.mean(p - m):+.2f}, worst {np.abs(p - m).max():.2f}", flush=True)
    return m, p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--board-pre", required=True)
    ap.add_argument("--board-post", required=True)
    ap.add_argument("--post-from", default="20261207")
    ap.add_argument("--out", default="fit.json")
    a = ap.parse_args()
    twins = {t: Session(Config(**RIG), load_model(p), DRY, out=lambda *x, **k: None).twin for t, p in (("pre", a.board_pre), ("post", a.board_post))}
    pls = []
    for r in a.runs:
        tw = twins["post" if Path(r).name >= a.post_from else "pre"]
        for p in load_plans(r):
            if not (p["name"].startswith("hover") or p["name"] == "leave home" or p["aborted"]):
                continue
            o = Plan()
            o.run, o.name, o.t, o.c, o.ab, o.tw = p["run"], p["name"], p["t"], p["cmd"][:, :5], p["aborted"], tw
            o.tau = np.array([tw.sag.gravity_torque(q) for q in o.c])
            ref = o.c - (o.c[0] - p["meas"][0, :5])
            o.hp_meas = mm(tw, ref, hp_series(o.t, p["meas"][:, :5] - ref))
            o.win = o.t < WIN_S
            pls.append(o)
    print(len(pls), "plans,", sum(o.ab for o in pls), "aborted", flush=True)
    x0 = np.r_[DEC3.vel_tau_s, DEC3.play0_rad, DEC3.vel_ema_s[0]]
    xs = np.r_[[0.05] * 5, [0.005] * 5, 0.05]
    report(DEC3, pls, "Dec 3 model")
    res = least_squares(resid, x0, args=(pls,), diff_step=1e-2, max_nfev=40, x_scale=xs)
    fit = mk(res.x)
    m, p = report(fit, pls, "refit, all plans")
    runs = sorted({o.run for o in pls})
    err = []
    for f in range(5):
        te = [o for o in pls if runs.index(o.run) % 5 == f]
        tr = [o for o in pls if runs.index(o.run) % 5 != f]
        if te:
            pf = mk(least_squares(resid, x0, args=(tr,), diff_step=1e-2, max_nfev=25, x_scale=xs).x)
            err += [predict(o, pf)[o.win].max() - o.hp_meas[o.win].max() for o in te]
        print("fold", f, "done", flush=True)
    err = np.array(err)
    print(f"held out by run (5 folds): per-plan peak error rms {np.sqrt((err ** 2).mean()):.2f} mm, bias {err.mean():+.2f}, worst {np.abs(err).max():.2f}")
    for o, mm_, pp in zip(pls, m, p):
        print(f"{o.run} {o.name[:11]:11s} {'ABORT' if o.ab else '     '} measured {mm_:5.1f} predicted {pp:5.1f}")
    json.dump(dict(vel_tau_s=[round(float(v), 4) for v in fit.vel_tau_s], play0_rad=[round(float(v), 4) for v in fit.play0_rad], vel_ema_s=[round(float(fit.vel_ema_s[0]), 4)] * 5), open(a.out, "w"))


if __name__ == "__main__":
    main()
