"""Free-base MuJoCo runs vs the quasi-static wrench model (issue #61).  python antitip_sim_run.py [--quick]
Scenarios (follower, plate 250 x 250 x 12 mm, pan axis 45 mm from the front edge, mu 0.3; leader likewise, payload 0, rigid servos):
  ramp  : worst stall / hand samples per tipping edge: force on the TCP ramped 0 -> stall (or 30 N) at the pose, free-standing and with 4 corner screws,
  traj  : e7-e5 (50 Hz command) and the AlphaZero robot-0 trace, free and screwed,
  power : servos off from the far-reach pose.
Compared with the quasi-static prediction for the same sample: lift-off scale lambda* (free-standing) and the fastener tension (screws)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stability_whole as sw                    # noqa: E402
import stability_fix as sf                      # noqa: E402
from antitip_freebase import FreeBase, KV_OVER_KP   # noqa: E402
from antitip_data import NPZ2, EXT              # noqa: E402
from common import RESULTS                      # noqa: E402

OUT = RESULTS / "stability"
X = 0.25; PAN_FRONT = 0.045
SCREWS = [dict(x=sx * (X / 2 - 0.02), y=sy * (X / 2 - 0.02), cap_pull=sf.CAP["screw_pull"], cap_lat=sf.CAP["screw_shear"]) for sx in (-1, 1) for sy in (-1, 1)]


def make_sheet(robot, holds=(), mu=0.3):
    return sf.Sheet(X, X, 0.012, 0.45, [dict(x=X / 2 - PAN_FRONT, y=0.0, yaw=0.0)], robot, (), list(holds), mu)


def qs_lambda(sh, F0, M0, Fv, Mv):
    """quasi-static lift-off scale of the TCP force part: min over edges of (rest - over0) / over_v, and the sliding scale (mu N = Fh)."""
    rest = sh.rest(); lam = np.inf; edge = None
    o0 = sh.over(0, F0[None], M0[None]); ov = sh.over(0, Fv[None], Mv[None])
    for e in rest:
        a, b = float(o0[e][0]), float(ov[e][0])
        if b > 1e-9:
            l = (rest[e] - a) / b
            if l < lam:
                lam, edge = l, e
    return lam, edge


def qs_tension(sh, F, M, SF=1.0):
    rest = sh.rest(); lev = sh.levers(); o = sh.over(0, F[None], M[None]); best = 0.0
    for e in rest:
        sel = lev[e] > sh.span(e) / 2
        best = max(best, max(0.0, SF * float(o[e][0]) - rest[e]) / float(lev[e][sel].sum()))
    return best


def ramp_case(arm, q, F_dir_s, holds, mu=0.3, servo_force=2.94, payload=0.06, hold_s=3.0, ramp_s=4.0):
    """settle at q, ramp the TCP force from 0 to F (N, world force on the TCP) -> (lambda at lift-off or None, log)."""
    fb = FreeBase(EXT, payload, holds=[dict(h) for h in holds], mu=mu, pan_from_front=PAN_FRONT, servo_force=servo_force)
    fb.reset(q); dt = fb.m.opt.timestep; ns, nr = int(hold_s / dt), int(ramp_s / dt)
    ctrl = lambda i: (q, np.zeros(4))
    force = lambda i: F_dir_s * (0.0 if i < ns else min(1.0, (i - ns) / nr))
    lg = fb.run(ns + nr + int(0.5 / dt), ctrl, force, log_every=10)
    fn = lg["fn"]; W = (0.45 + 0.147 + fb.m.body_subtreemass[fb.m.body("shoulder").id]) * 9.81
    lam_t = np.clip((lg["t"] - hold_s) / ramp_s, 0, 1)
    lifted = np.array(lg["lift"]) > 0.3                          # a plate corner is more than 0.3 mm above the table (tilt, not just an unloaded foot)
    return fb, lg, lam_t, lifted


def main(quick=False):
    cases, robot, D = sf.load_cases(); Z = np.load(NPZ2, allow_pickle=True)
    fol, led = sw.Arm(0.06, ext=EXT), sw.Arm(0.0, ext=EXT)
    R = dict(ramp=[], traj=[], power=[])
    sh_free, sh_screw = make_sheet(robot), make_sheet(robot, SCREWS)
    # ---- ramps: worst stall samples per edge (follower) and hand samples (leader)
    sets = [("follower stall", fol, Z["fol_stall06_F"], Z["fol_stall06_M"], Z["fol_stall06_info"], 2.94, 0.06),
            ("leader hand 30 N", led, Z["led_hand30_F"], Z["led_hand30_M"], Z["led_hand30_info"], 100.0, 0.0)]
    for name, arm, F, M, info, sfrc, pay in sets:
        LIM = np.array([1.92, 1.745, 1.69, 1.658]) - 0.09                      # stay 5 deg inside the joint stops (a push into a hard stop is an impact, not a stall)
        ok = np.all(np.abs(info[:, :4]) <= LIM, axis=1)
        o = {k: np.where(ok, v, -1e9) for k, v in sh_screw.over(0, F, M).items()}
        for e in ("front", "rear", "left", "right"):
            i = int(np.argmax(o[e])); q = info[i, :4]; u = info[i, 4:7]
            s = info[i, 7] if name == "follower stall" else 30.0
            F0, M0, _, p = arm.eval(q); Fv = s * u; Mv = np.cross(p - arm.O, Fv)
            lam_qs, edge_qs = qs_lambda(sh_free, F0, M0, Fv, Mv)
            LAM = 0.9                                              # stay 10% below the servo stall limit: at exactly stall the arm itself collapses
            T_qs = qs_tension(sh_screw, F0 + LAM * Fv, M0 + LAM * Mv)
            row = dict(lam_end=0.9, set=name, edge=e, q_deg=np.degrees(q).round(0).tolist(), u=u.round(2).tolist(), F_tcp_N=float(s), qs_lambda_lift=float(lam_qs), qs_edge=edge_qs, qs_tension_N=float(T_qs))
            if not quick or e in ("rear", "front"):
                fb, lg, lam_t, lifted = ramp_case(arm, q, Fv, [], servo_force=sfrc, payload=pay)
                k = np.argmax(lifted & (lam_t > 0)); row["sim_free_lambda_lift"] = float(lam_t[k]) if (lifted & (lam_t > 0)).any() else None
                row["sim_free_lift_at_rest"] = bool(lifted[:int(len(lam_t) * 0.3)].any())
                fb2, lg2, lam2, lift2 = ramp_case(arm, q, LAM * Fv, SCREWS, servo_force=sfrc, payload=pay)
                ten = lg2["hold"][:, :, 0]; sh_ = lg2["hold"][:, :, 1]
                row.update(sim_screw_max_tension_N=float(ten.max()), sim_screw_max_shear_N=float(sh_.max()), sim_screw_min_foot_N=float(lg2["fn"].min()),
                           sim_screw_lift=bool(lift2.any()), sim_screw_slip_mm=float(np.abs(lg2["disp"]).max() * 1e3))
            print(row, flush=True); R["ramp"].append(row)
    json.dump(R, open(OUT / "freebase_ramp.json", "w"), indent=1, default=float)


def traj_case(name, q, qd, dt_tr, holds, robot, Fq, Mq, fol, mu=0.3, speed=1.0):
    """drive the position servos along the (smoothed) joint path; compare the free-body result with the quasi-static per-frame wrench."""
    n_tr = len(q); T = (n_tr - 1) * dt_tr
    fb = FreeBase(EXT, 0.06, holds=[dict(h) for h in holds], mu=mu, pan_from_front=PAN_FRONT); fb.reset(q[0]); dt = fb.m.opt.timestep
    ts = np.arange(n_tr) * dt_tr
    def ctrl(i):
        t = min(i * dt, T); return np.array([np.interp(t, ts, q[:, k]) for k in range(4)]), np.array([np.interp(t, ts, qd[:, k]) for k in range(4)])
    lg = fb.run(int((T + 0.5) / dt), ctrl, None, log_every=10)
    sh = make_sheet(robot, holds, mu)
    over = sh.over(0, Fq, Mq); rest = sh.rest()
    sf = np.array([min((rest[e] / over[e][k] if over[e][k] > 1e-9 else np.inf) for e in rest) for k in range(len(Fq))])
    T_qs = np.array([qs_tension(sh, Fq[k], Mq[k]) for k in range(len(Fq))]) if holds else None
    row = dict(case=name, n_frames=int(len(Fq)), qs_min_SF_free=float(sf.min()), qs_frac_frames_SF_lt_1=float((sf < 1).mean()))
    if not holds:
        row.update(sim_max_lift_mm=float(np.max(lg["lift"])), sim_frac_time_lifted=float((np.array(lg["lift"]) > 0.3).mean()), sim_slip_mm=float(np.abs(lg["disp"]).max() * 1e3))
        # frame-wise agreement: sim lifted at time t vs qs SF<1 at the same frame
        tl = lg["t"]; idx = np.clip((tl / dt_tr).astype(int), 0, len(Fq) - 1); lifted = np.array(lg["lift"]) > 0.3
        row["agree_frac_lift_vs_SFlt1"] = float(np.mean(lifted == (sf[idx] < 1)))
    else:
        ten = lg["hold"][:, :, 0]; tl = lg["t"]; idx = np.clip((tl / dt_tr).astype(int), 0, len(Fq) - 1)
        row.update(qs_max_tension_N=float(T_qs.max()), sim_max_tension_N=float(ten.max()), sim_max_shear_N=float(lg["hold"][:, :, 1].max()), sim_slip_mm=float(np.abs(lg["disp"]).max() * 1e3),
                   corr_tension=float(np.corrcoef(T_qs[idx], ten.max(1))[0, 1]), sim_min_pull_margin_N=float(sf_cap(holds) - ten.max()))
    return row


def sf_cap(holds):
    return min(h["cap_pull"] for h in holds)


def trajectories_and_events(quick=False):
    import antitip_traj as tr
    cases, robot, D = sf.load_cases(); Z = np.load(NPZ2, allow_pickle=True); fol = sw.Arm(0.06, ext=EXT); res = []
    e7, dt7 = tr.load_e7e5(); q, qd, qdd = e7["cmd"]
    az, _ = tr.load_az()
    items = [("e7-e5 (50 Hz command)", q, qd, dt7, Z["e7e5_F"], Z["e7e5_M"])]
    if not quick:
        q0, qd0, _ = az["robot0"]; items.append(("AlphaZero trace, robot 0", q0, qd0, tr.AZ_DT, Z["az_robot0_F"], Z["az_robot0_M"]))
    for name, q_, qd_, dt_, Fq, Mq in items:
        for hn, holds in (("free", []), ("4 screws", SCREWS)):
            r = traj_case(f"{name} / {hn}", q_, qd_, dt_, holds, robot, Fq, Mq, fol); print(r, flush=True); res.append(r)
    # power loss from the far-reach pose
    far = np.load(sf.NPZ, allow_pickle=True)["far_q"]
    for hn, holds in (("free", []), ("4 screws", SCREWS)):
        fb = FreeBase(EXT, 0.06, holds=[dict(h) for h in holds], pan_from_front=PAN_FRONT); fb.reset(far); dt = fb.m.opt.timestep
        n0 = int(1.0 / dt)
        def ctrl(i): return far, np.zeros(4)
        lg1 = fb.run(n0, ctrl, None, log_every=10)
        fb.power_off()
        lg = fb.run(int(4.0 / dt), ctrl, None, log_every=10)
        row = dict(case=f"power loss from far reach / {hn}", sim_max_lift_mm=float(np.max(lg["lift"])), sim_slip_mm=float(np.abs(lg["disp"]).max() * 1e3), sim_min_foot_N=float(lg["fn"].min()),
                   sim_max_tension_N=float(lg["hold"][:, :, 0].max()) if holds else None, sim_max_shear_N=float(lg["hold"][:, :, 1].max()) if holds else None)
        print(row, flush=True); res.append(row)
    # leader yank: 90 N pulse of 30 ms at the worst direction per edge
    led = sw.Arm(0.0, ext=EXT); F, M, info = Z["led_yank90_F"], Z["led_yank90_M"], Z["led_yank90_info"]
    LIM = np.array([1.92, 1.745, 1.69, 1.658]) - 0.09; ok = np.all(np.abs(info[:, :4]) <= LIM, axis=1); shs = make_sheet(robot, SCREWS)
    for e in ("front", "rear", "left"):
        o = np.where(ok, shs.over(0, F, M)[e], -1e9); i = int(np.argmax(o)); qq = info[i, :4]; u = info[i, 4:7]
        F0, M0, _, p = led.eval(qq); Fv = 90.0 * u; T_qs = qs_tension(shs, F0 + Fv, M0 + np.cross(p - led.arm_O if hasattr(led, "arm_O") else p - led.O, Fv))
        fb = FreeBase(EXT, 0.0, holds=[dict(h) for h in SCREWS], pan_from_front=PAN_FRONT, servo_force=100.0); fb.reset(qq); dt = fb.m.opt.timestep; n0 = int(2.0 / dt); npl = int(0.03 / dt)
        lg = fb.run(n0 + npl + int(1.0 / dt), lambda k: (qq, np.zeros(4)), lambda k: Fv if n0 <= k < n0 + npl else np.zeros(3), log_every=2)
        row = dict(case=f"leader yank 90 N / 30 ms, edge {e}", qs_tension_N=float(T_qs), sim_peak_tension_N=float(lg["hold"][:, :, 0].max()), sim_peak_shear_N=float(lg["hold"][:, :, 1].max()), sim_slip_mm=float(np.abs(lg["disp"]).max() * 1e3))
        print(row, flush=True); res.append(row)
    json.dump(res, open(OUT / "freebase_traj.json", "w"), indent=1, default=float)


if __name__ == "__main__":
    if "--traj" in sys.argv:
        trajectories_and_events("--quick" in sys.argv)
    else:
        main("--quick" in sys.argv)
