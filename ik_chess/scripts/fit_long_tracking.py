"""#478: evaluate FIT189 on the Dec 3 long-arm runs and refit the tracking model (leave-one-run-out). usage: python scripts/fit_long_tracking.py RUNDIR... ; prints params + LORO metrics as JSON."""
import itertools
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np  # noqa: E402

from ik_chess import realtrack as R  # noqa: E402
from real.servo_model import FIT189, TrackingParams, tracking_components  # noqa: E402
from ik_chess.restpose import make_world  # noqa: E402

w = make_world(arm="long", square=0.057, border=0.025, two_robots=False)
tm = w.srv._torque_model()
runs = []
for d in sys.argv[1:]:
    r = R.load_run(d)
    r["tau"] = np.array([tm.tau(q[:5], np.zeros(5), np.zeros(5)) for q in r["cmd"]])
    runs.append(r)


def lag_series(r, P):
    out = np.zeros((len(r["t"]), 5))
    g, a, tv, w0, w1 = P.arrays()
    for j in range(5):
        off, v = tracking_components(r["t"], r["cmd"][:, j], r["tau"][:, j], tv[j], w0[j], w1[j])
        out[:, j] = off + g[j] * r["tau"][:, j] + a[j] * v
    return out


def metrics(rs, P):
    res = {}
    for j, n in enumerate(R.JOINTS):
        real = np.concatenate([r["cmd"][:, j] - r["meas"][:, j] for r in rs])
        pred = np.concatenate([lag_series(r, P)[:, j] for r in rs])
        res[n] = dict(real_rms=float(np.degrees(np.sqrt((real ** 2).mean()))), pred_rms=float(np.degrees(np.sqrt((pred ** 2).mean()))),
                      corr=float(np.corrcoef(real, pred)[0, 1]) if pred.std() > 0 else 0.0,
                      gap_rms=float(np.degrees(np.sqrt(((real - pred) ** 2).mean()))))
    return res


def fit(rs):
    """per joint: grid over (vel_ema, play0, play_per_nm), inner LS for (grav, vel_tau)."""
    P = dict(g=[0.0] * 5, a=[0.0] * 5, tv=[0.1] * 5, w0=[0.0] * 5, w1=[0.0] * 5)
    for j in range(5):
        y = np.concatenate([r["cmd"][:, j] - r["meas"][:, j] for r in rs])
        best = None
        for tv, w0, w1 in itertools.product((0.05, 0.1, 0.2), (0.0, 0.004, 0.008, 0.012), (0.0, 0.04, 0.08) if j in (1, 2, 3) else (0.0,)):
            offs, vs, ts = [], [], []
            for r in rs:
                off, v = tracking_components(r["t"], r["cmd"][:, j], r["tau"][:, j], tv, w0, w1)
                offs.append(off); vs.append(v); ts.append(r["tau"][:, j])
            off, v, tau = map(np.concatenate, (offs, vs, ts))
            A = np.stack([tau, v], 1) if j in (1, 2, 3) else np.stack([np.zeros_like(tau), v], 1)
            c, *_ = np.linalg.lstsq(A, y - off, rcond=None)
            e = ((A @ c + off - y) ** 2).mean()
            if best is None or e < best[0]:
                best = (e, tv, w0, w1, c)
        _, tv, w0, w1, c = best
        P["g"][j], P["a"][j], P["tv"][j], P["w0"][j], P["w1"][j] = float(c[0]), float(c[1]), tv, w0, w1
    return TrackingParams(grav_rad_per_nm=tuple(P["g"]), vel_tau_s=tuple(P["a"]), vel_ema_s=tuple(P["tv"]), play0_rad=tuple(P["w0"]), play_per_nm=tuple(P["w1"]))


import dataclasses
g16 = list(FIT189.grav_rad_per_nm)
P32 = dataclasses.replace(FIT189, grav_rad_per_nm=(g16[0], g16[1] / 2, g16[2] / 2, g16[3], g16[4]))   # physical prediction, no fitting: P 32 on lift + elbow halves the P droop (Dec 3: wrist flex stayed P16)
out = {"FIT189_all": metrics(runs, FIT189), "FIT189_P32_lift_elbow": metrics(runs, P32)}
full = fit(runs)
out["refit_params"] = {k: list(getattr(full, k)) for k in ("grav_rad_per_nm", "vel_tau_s", "vel_ema_s", "play0_rad", "play_per_nm")}
out["refit_in_sample"] = metrics(runs, full)
loro = {}
for i in range(len(runs)):
    P = fit(runs[:i] + runs[i + 1:])
    loro[Path(sys.argv[1 + i]).name] = metrics([runs[i]], P)
out["refit_loro"] = loro
print("RESULT " + json.dumps(out))
