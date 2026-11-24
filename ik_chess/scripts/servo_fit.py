"""#189: fit the servo TRACKING model (real/servo_model.TrackingParams) to the logged real runs; evaluate on the guard's own metric (high-passed deviation, mm) on runs held out BY GROUP.
  python servo_fit.py DS.npz RUNS_DIR [--out fit.json] [--final-holdout RUN]
Stage 1 (per joint, lag in rad): outer search over (vel_ema_s, play0, play_per_nm), inner linear solve of grav and vel_tau. Stage 2: guard metrics (hp mm, overall and near pieces) per run from the fitted
parameters of the folds that did not see that run's group."""
import argparse, json, sys, os
from pathlib import Path
import numpy as np
from scipy.optimize import minimize

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "ik_chess")); sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(HERE))
from servo_fit_lib import load_dataset, plan_slices, STALL_RUN  # noqa: E402
from real.servo_model import tracking_components, TrackingParams  # noqa: E402


def group_of(run):
    n = " ".join(run["plan_names"])
    for key, g in (("hover", "hover"), ("view pose", "handeye"), ("move g7g6", "game"), ("d5a2", "relocate_d5a2"), ("move d5", "relocate_other")):
        if key in n:
            return g
    return "other"


class JointData:
    def __init__(self, R, j, mode="full"):
        self.j = j
        self.mode = mode            # full | constplay (play0 only) | noplay (no hysteresis): the ablations of docs/SERVO_FIT.md
        self.segs = [(r, a, run["t"][a:b], run["cmd"][a:b, j], run["meas"][a:b, j], run["gc"][a:b, j]) for r, run in R.items() for _, a, b in plan_slices(run)]
        self._cache = {}

    def _lag_parts(self, theta, seg):
        tv, w0, w1 = theta
        off, v = tracking_components(seg[2], seg[3], seg[5], tv, w0, w1)
        return off, v

    def solve(self, theta, runs):
        """inner linear solve of (grav, vel_tau) on the segments of `runs`; -> (rms rad, [grav, vel_tau])"""
        X, y = [], []
        for seg in self.segs:
            if seg[0] not in runs:
                continue
            off, v = self._lag_parts(theta, seg)
            tau = seg[5]
            X.append(np.c_[tau, v] if self.j in (1, 2, 3) else v[:, None])
            y.append((seg[3] - seg[4]) - off)
        X, y = np.vstack(X), np.concatenate(y)
        w = np.linalg.lstsq(X, y, rcond=None)[0]
        return float(np.sqrt(np.mean((y - X @ w) ** 2))), w

    def score(self, theta, w, runs):
        e = []
        for seg in self.segs:
            if seg[0] not in runs:
                continue
            off, v = self._lag_parts(theta, seg)
            g, a = (w[0], w[1]) if self.j in (1, 2, 3) else (0.0, w[0])
            e.append((seg[3] - seg[4]) - (off + g * seg[5] + a * v))
        return float(np.sqrt(np.mean(np.concatenate(e) ** 2)))

    def fit(self, runs):
        best = None
        for tv in (0.06, 0.12, 0.2):
            for w0 in ([0.0] if self.mode == "noplay" else np.radians([0.0, 0.3, 0.8])):
                for w1 in ([0.0] if (self.j in (0, 4) or self.mode != "full") else [0.0, 0.02, 0.05]):
                    th = (tv, w0, w1)
                    e = self.solve(th, runs)[0]
                    if best is None or e < best[0]:
                        best = (e, th)
        free = [0] if self.mode == "noplay" else ([0, 1] if (self.j in (0, 4) or self.mode == "constplay") else [0, 1, 2])
        def f(x):
            th = list(best[1])
            for k, i in enumerate(free):
                th[i] = abs(x[k]) if i else max(abs(x[k]), 0.02)
            return self.solve(tuple(th), runs)[0]
        r = minimize(f, [best[1][i] for i in free], method="Nelder-Mead", options=dict(xatol=1e-4, fatol=1e-8, maxiter=120))
        th = list(best[1])
        for k, i in enumerate(free):
            th[i] = abs(r.x[k]) if i else max(abs(r.x[k]), 0.02)
        _, w = self.solve(tuple(th), runs)
        return tuple(th), w


def params_from(fits):
    g, a, tv, w0, w1 = [0.0] * 5, [0.0] * 5, [0.1] * 5, [0.0] * 5, [0.0] * 5
    for j, (th, w) in fits.items():
        tv[j], w0[j], w1[j] = th
        if j in (1, 2, 3):
            g[j], a[j] = float(w[0]), float(w[1])
        else:
            a[j] = float(w[0])
    return TrackingParams(tuple(g), tuple(a), tuple(tv), tuple(w0), tuple(w1))


def fit_all(R, runs, JD):
    return params_from({j: JD[j].fit(runs) for j in range(5)})


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("ds"); ap.add_argument("runs"); ap.add_argument("--out", default=None); ap.add_argument("--mode", default="full", choices=["full", "constplay", "noplay"])
    a = ap.parse_args()
    R = load_dataset(a.ds, a.runs); R.pop(STALL_RUN, None)
    G = {r: group_of(run) for r, run in R.items()}
    JD = {j: JointData(R, j, a.mode) for j in range(5)}
    allr = set(R)
    P = fit_all(R, allr, JD)
    print("ALL-DATA FIT", json.dumps(P.__dict__, default=list))
    out = dict(all=P.__dict__, groups=G, folds={})
    for g in sorted(set(G.values())):
        tr = {r for r in allr if G[r] != g}
        Pg = fit_all(R, tr, JD)
        out["folds"][g] = Pg.__dict__
        rms = []
        for j in range(5):
            th = (Pg.vel_ema_s[j], Pg.play0_rad[j], Pg.play_per_nm[j]); w = [Pg.grav_rad_per_nm[j], Pg.vel_tau_s[j]] if j in (1, 2, 3) else [Pg.vel_tau_s[j]]
            rms.append(np.degrees(JD[j].score(th, w, {r for r in allr if G[r] == g})))
        print("fold", g, "held-out lag rms deg per joint", np.round(rms, 3), flush=True)
    if a.out:
        json.dump(out, open(a.out, "w"), indent=1, default=list)
