"""Servo thermal model + rest-break schedule for long IK-player sessions (subproject S0b, issue #91).

Torques: `mj_inverse` on the recorded IK-player traces (contacts off, spring included via the model's passive forces; the
carried piece is added as a small payload term), the arm that moved in each ply. Gripper: the recorded actuator force.
Model per servo (first order RC, copper loss only, plus a small constant electronics/idle term):

    P(t)  = P_IDLE + P_STALL * (tau / TAU_STALL)^2           [W]   (I = tau/kt, P = R I^2, so P/P_stall = (tau/tau_stall)^2)
    dT/dt = (T_amb + Rth * P - T) / tau_th,  tau_th = TAU_HEAT while the servo carries load (P_cu > P_REST), TAU_COOL at rest

Constants are STS3215 12 V values from the datasheet (stall torque 2.94 N.m, stall current ~2.7 A -> ~32 W at stall)
and ASSUMED thermal constants (Rth, tau_heat, tau_cool) that are not published: to be fitted on the real servo
(hold-load test + cool-down, subprojects/ik-teaches-vla/README.md). Conservative defaults are used.

    chess-bot/.venv/bin/python src/ikteach/thermal.py --ik-root ../chess-bot-ik/ik_chess --traces ../chess-bot-ik/results/ik_chess \
        --out results/ik_teaches_vla/thermal
"""
from __future__ import annotations

import argparse
import glob
import json
import pickle
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

JUMP_RAD = 0.25
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


@dataclass
class Thermal:
    tau_stall: float = 2.94          # N.m, STS3215 at 12 V
    p_stall: float = 32.4            # W, 12 V x 2.7 A
    p_idle: float = 0.5              # W, electronics + no-load current while powered
    t_amb: float = 25.0              # C
    rth: float = 2.6                 # K/W case-to-ambient, ASSUMED (mounted in a plate pocket, no fan)
    tau_heat: float = 150.0          # s, ASSUMED (winding+case thermal mass)
    tau_cool: float = 420.0          # s, ASSUMED (cools slower at rest than it heats: still air, plates)
    p_rest: float = 1.5              # W above which the servo counts as "loaded"
    protect_c: float = 70.0          # servo protection temperature (factory default)
    margin_c: float = 15.0           # required margin below protection

    @property
    def limit_c(self):
        return self.protect_c - self.margin_c

    def power(self, tau):
        return self.p_idle + self.p_stall * np.clip(np.abs(tau) / self.tau_stall, 0, 1.5) ** 2

    def step_series(self, T0, tau, dt):
        """Exact-exponential integration of a (N, J) torque series sampled every dt s. -> temperatures (N, J), end state."""
        P = self.power(tau)
        out = np.empty_like(P)
        T = np.array(T0, float)
        for i in range(len(P)):
            loaded = P[i] > self.p_rest
            tau_th = np.where(loaded, self.tau_heat, self.tau_cool)
            Tss = self.t_amb + self.rth * P[i]
            T = Tss + (T - Tss) * np.exp(-dt / tau_th)
            out[i] = T
        return out, T


def inverse_torques(ik_root: Path, trace: Path):
    """-> list of per-ply dicts {ply, arm, tau (N,6) [N.m], dt}, torques of the arm that moved (mj_inverse + payload)."""
    import mujoco
    sys.path.insert(0, str(ik_root))
    from ik_chess import scene
    z = np.load(trace, allow_pickle=False)
    meta = pickle.loads(z["meta"].tobytes())
    model, mm = scene.build(meta["layout"], arm=meta["arm"], style=meta["style"])
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    d = mujoco.MjData(model)
    dt = float(z["frame_period_s"])
    events = json.loads(str(z["events"]))
    Q, PLY, TAUA = z["q"], z["ply"], z["qfrc_actuator"]
    out = []
    for n in np.unique(PLY):
        idx = np.nonzero(PLY == n)[0]
        if len(idx) < 5:
            continue
        ev = [e for e in events if e["frame"] in set(idx.tolist())]
        arm = int(next((e for e in ev if e["type"] == "grasp"), next((e for e in ev if e["type"] == "ply_start"), {"arm": 0}))["arm"])
        rb = mm["robots"][arm]
        q = Q[idx][:, rb["qadr"]].astype(float)
        qs = q.copy()
        qs[1:-1] = (q[:-2] + 2 * q[1:-1] + q[2:]) / 4              # light smoothing before differentiating (12.5 Hz trace)
        v = np.gradient(qs, dt, axis=0)
        a = np.gradient(v, dt, axis=0)
        jump = np.abs(np.diff(q, axis=0)).max(1) > JUMP_RAD        # trace discontinuity (reset / teleport): no real acceleration
        bad = np.zeros(len(q), bool)
        for j in np.nonzero(jump)[0]:
            bad[max(0, j - 2):j + 3] = True
        v[bad] = 0
        a[bad] = 0
        tau = np.zeros((len(idx), 6))
        for k, i in enumerate(idx):
            d.qpos[:] = Q[i]
            d.qvel[:] = 0
            d.qacc[:] = 0
            d.qvel[rb["vadr"]] = v[k]
            d.qacc[rb["vadr"]] = a[k]
            mujoco.mj_inverse(model, d)
            tau[k] = d.qfrc_inverse[rb["vadr"]]
        tau[:, 5] = TAUA[idx][:, 6 * arm + 5]                       # gripper: the recorded actuator force (holds the piece)
        act = TAUA[idx][:, 6 * arm:6 * arm + 6].astype(float)       # what the sim's servos actually applied (force-limited at stall)
        out.append(dict(ply=int(n), arm=arm, tau=tau, tau_act=act, dt=dt))
    return out


def session(th: Thermal, plies: list[dict], minutes=120.0, gap_s=3.0, rest_every=None, rest_min=0.0, seed=0, key="tau"):
    """Play shuffled plies back to back (gap_s of near-zero load between plies: the park pose) for `minutes`, optionally
    resting `rest_min` minutes after every `rest_every` plies. -> (t_s, T (N,6), n_plies)."""
    rng = np.random.default_rng(seed)
    dt = plies[0]["dt"]
    T = np.full(6, th.t_amb)
    ts, Ts, t, n = [], [], 0.0, 0
    cool = np.zeros((int(round(60 / dt)), 6))                  # one minute of rest, ~zero torque on a stop
    while t < minutes * 60:
        p = plies[rng.integers(len(plies))]
        for tau, step in ((p[key], dt), (np.zeros((max(1, int(gap_s / dt)), 6)), dt)):
            Tt, T = th.step_series(T, tau, step)
            ts.append(t + step * np.arange(1, len(Tt) + 1))
            Ts.append(Tt)
            t += step * len(Tt)
        n += 1
        if rest_every and n % rest_every == 0:
            for _ in range(int(rest_min)):
                Tt, T = th.step_series(T, cool, dt)
                ts.append(t + dt * np.arange(1, len(Tt) + 1))
                Ts.append(Tt)
                t += dt * len(Tt)
    return np.concatenate(ts), np.concatenate(Ts), n


def plan_breaks(th: Thermal, plies, minutes=120.0, search=(5, 10, 15, 20, 30, 40, 60, 90), key="tau"):
    """Smallest total-rest schedule (rest_min per rest_every plies) whose predicted peak case temperature stays <= limit."""
    base = session(th, plies, minutes, key=key)
    best = None
    if base[1].max() <= th.limit_c:
        return dict(rest_every=None, rest_min=0, peak=float(base[1].max()), plies=base[2], minutes=minutes), base
    for rm in (1, 2, 3, 5, 8, 10):
        for re in sorted(search, reverse=True):
            ts, T, n = session(th, plies, minutes, rest_every=re, rest_min=rm, key=key)
            if T.max() <= th.limit_c:
                cand = dict(rest_every=re, rest_min=rm, peak=float(T.max()), plies=n, minutes=minutes, rest_frac=rm * (n // re) / minutes)
                if best is None or n > best[0]["plies"]:
                    best = (cand, (ts, T, n))
    return best if best else (None, base)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ik-root", required=True, type=Path)
    ap.add_argument("--traces", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--max-traces", type=int, default=6)
    ap.add_argument("--minutes", type=float, default=120)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    plies = []
    for f in sorted(glob.glob(str(a.traces / "*.trace.npz")))[: a.max_traces]:
        z = np.load(f)
        if "scripted_failure" in f or len(z["q"]) < 1000:
            continue
        pl = inverse_torques(a.ik_root, Path(f))
        print(f, len(pl), "plies", flush=True)
        plies += pl
    th = Thermal()
    res = {}
    for key, label in (("tau", "mj_inverse (needed torque)"), ("tau_act", "recorded qfrc_actuator (applied, force-limited)")):
        tq = np.concatenate([p[key] for p in plies])
        stats = {j: dict(peak=float(np.abs(tq[:, i]).max()), rms=float(np.sqrt((tq[:, i] ** 2).mean())), p99=float(np.percentile(np.abs(tq[:, i]), 99)),
                         frac_above_80pct_stall=float((np.abs(tq[:, i]) > 0.8 * th.tau_stall).mean()), mean_power_w=float(th.power(tq[:, i]).mean()))
                 for i, j in enumerate(JOINTS)}
        ts, T, n = session(th, plies, a.minutes, key=key)
        sched, (ts2, T2, n2) = plan_breaks(th, plies, a.minutes, key=key)
        res[key] = dict(label=label, stats=stats, ts=ts, T=T, n=n, sched=sched, ts2=ts2, T2=T2)
        print(label, json.dumps({j: (round(v["frac_above_80pct_stall"], 3), round(v["peak"], 2), round(float(T[:, i].max()), 1)) for i, (j, v) in enumerate(stats.items())}), "schedule", sched, flush=True)
    worst = max(res, key=lambda k: res[k]["T"].max())            # the schedule uses the higher heat
    json.dump(dict(constants=th.__dict__, n_plies=len(plies), schedule_from=res[worst]["label"],
                   schedule=res[worst]["sched"], per_source={k: dict(label=v["label"], torque_stats=v["stats"], plies_in_session=v["n"],
                                                                     peak_c=dict(zip(JOINTS, v["T"].max(0).tolist())), schedule=v["sched"]) for k, v in res.items()}),
              open(a.out / "thermal.json", "w"), indent=1)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 1, figsize=(11, 11), sharex=True)
    for k, (key, v) in enumerate(res.items()):
        for i, j in enumerate(JOINTS):
            ax[k].plot(v["ts"] / 60, v["T"][:, i], lw=1, label=f"{j}: >80% stall {v['stats'][j]['frac_above_80pct_stall']:.1%}, peak {v['T'][:, i].max():.0f} C")
        ax[k].axhline(th.limit_c, color="k", ls="--", lw=1)
        ax[k].axhline(th.protect_c, color="r", ls=":", lw=1)
        ax[k].set_title(f"No breaks, {a.minutes:.0f} min ({v['n']} plies), torque = {v['label']}", fontsize=10)
        ax[k].set_ylabel("servo case temperature (C)")
        ax[k].legend(ncol=2, fontsize=7, loc="upper left")
    w = res[worst]
    sc = w["sched"]
    for i, j in enumerate(JOINTS):
        ax[2].plot(w["ts2"] / 60, w["T2"][:, i], lw=1, label=j)
    ax[2].axhline(th.limit_c, color="k", ls="--", lw=1, label=f"limit {th.limit_c:.0f} C (protection {th.protect_c:.0f} - {th.margin_c:.0f})")
    ax[2].axhline(th.protect_c, color="r", ls=":", lw=1, label="protection")
    ax[2].set_title("Schedule from the hotter source: " + (f"rest {sc['rest_min']} min after every {sc['rest_every']} plies ({sc['plies']} plies in {a.minutes:.0f} min incl. rests)" if sc and sc["rest_every"] else "no feasible / none needed: " + str(sc)), fontsize=10)
    ax[2].set_ylabel("servo case temperature (C)")
    ax[2].set_xlabel("minutes")
    ax[2].legend(ncol=4, fontsize=7)
    fig.tight_layout()
    fig.savefig(a.out / "thermal_2h.png", dpi=130)


if __name__ == "__main__":
    main()
