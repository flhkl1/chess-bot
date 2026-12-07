"""Per-segment time-optimal timing of a planned move for the REAL stock arm (#147, #141).

The planner's plan is a path (one row per `plan.dt`) timed by the simulator's law; the session then slows the WHOLE plan by one factor until its fastest instant is under the real speed cap
(0.8 rad/s per joint, elbow 20 deg/s). That is the x0.24 of the team's first game: one fast stretch (the wrist lift out of the parking pose) set the speed of every other stretch.
`retime_plan` keeps the path and re-times each motion segment on its own, with `timelaw.plan` (TOPP, jerk-smoothed), under the REAL limits:

  speed ............ per-joint caps (`Limits.joint_speed`, else `max_speed`): measured clean to 0.8 rad/s, the elbow to 23 deg/s (cap 20)
  torque ........... at most `torque_frac` (0.6) of stall, gravity + inertia from the twin's MuJoCo model: above 80 % for the protection time the servo switches its torque OFF
  acceleration ..... `acc_max` rad/s2 (an engineering choice: a 0.8 rad/s peak reached in 0.2 s); the servo's 6 deg lead cap and tau are not binding below it
  clearance ........ the servo's velocity lag tau_j * qdot_j (ServoModel.tau, fitted on the team's runs) moves the TCP and every distal geom off the plan by dev(s) = |points(q + tau qdot) - points(q)|;
                     the segment is slowed where dev would exceed the replayer's own guard limits x a safety fraction: free space (kind move / park) the stall guard (40 mm high-passed) x 0.5; near pieces
                     max(5 mm, half the planned clearance) x 0.8 (replay.py), less `uncertainty_mm`. So the schedule does not trip the guards. (The stock rig's absolute 3 mm pacing and 10 mm cross-track are OFF; with them on, speeds would be far lower.)
  near a released piece: timelaw's RETREAT_V cap (kind of the segment).

Gripper-only stretches (closing on a piece, opening) and holds are NOT re-timed for speed: they keep the planner's durations scaled by `jaw_scale` (0.25: the scale the grasp contact detection, the squeeze hold
and the release were fitted and run at on the real arm) and `hold_scale`. Nothing here replaces a safety check: validate_trajectory, the tracking abort, the cross-track abort and the pacing all still run on the new plan.

NOT validated on the real arm. Default OFF (`Config.timing`); every number it relies on (tau, caps, torque model) is stated above and in `docs/TIMING.md`."""
from __future__ import annotations

from dataclasses import dataclass, field, replace

import numpy as np
from scipy.interpolate import PchipInterpolator

from ik_chess import timelaw


@dataclass
class TimingParams:
    vmax: np.ndarray                      # (5,) rad/s per joint (0 = use max_speed)
    max_speed: float = 0.8
    acc_max: tuple = (4.0, 4.0, 4.0, 4.0, 4.0)     # rad/s2 per joint (assumed)
    tau: tuple = (0.04, 0.055, 0.09, 0.06, 0.06)   # s, servo velocity lag per joint (ServoModel defaults, fitted on runs/test_*)
    stall_mm: float = 40.0                # the replayer's stall guard (high-passed deviation, 1 s): the free-space bound (cfg.stall_guard_mm)
    near_floor_mm: float = 5.0            # near-piece guard: max(this, half the planned clearance) in the kinds other than move / park
    free_safety: float = 0.5              # plan the predicted servo-lag deviation to this fraction of the free-space bound (the team's clean runs reach 25 mm high-passed: the guard is not a target)
    near_safety: float = 0.8              # ... and to this fraction near pieces
    uncertainty_mm: float = 1.0           # taken off the bound before the speed is chosen (read noise, the model's error)
    jaw_scale: float = 0.25
    hold_scale: float = 1.0
    min_hold_s: float = 0.3
    speed_margin: float = 0.97            # the commanded peak stays this fraction under the cap (the per-tick check after the smoothing tightens it further)
    servo: object = None                  # servo_model.TrackingParams (Config.servo_model): the fitted tracking model drives the guard prediction and the velocity-lag speed cap; None = the older DIR_GAIN model with `tau` above
    refine_iters: int = 4                 # closed-loop passes: predict the guards on the new stream, slow the stretches that would exceed guard_target of their limit, repeat
    guard_target: float = 0.85


def _segments(traj, eps_arm=1e-6, eps_jaw=1e-6, join_gap=3):
    """[(kind, i0, i1)] covering the rows: 'arm' (arm joints move), 'jaw' (only the gripper moves), 'hold' (nothing moves). Arm segments separated by fewer than `join_gap` still rows are merged."""
    d_arm = np.abs(np.diff(traj[:, :5], axis=0)).max(1)
    d_jaw = np.abs(np.diff(traj[:, 5]))
    lab = np.where(d_arm > eps_arm, 2, np.where(d_jaw > eps_jaw, 1, 0))
    # merge short holds inside arm motion
    k = 0
    while k < len(lab):
        if lab[k] == 0:
            j = k
            while j < len(lab) and lab[j] == 0:
                j += 1
            if 0 < k and j < len(lab) and lab[k - 1] == 2 and lab[j] == 2 and j - k < join_gap:
                lab[k:j] = 2
            k = j
        else:
            k += 1
    out, k = [], 0
    names = {0: "hold", 1: "jaw", 2: "arm"}
    while k < len(lab):
        j = k
        while j < len(lab) and lab[j] == lab[k]:
            j += 1
        out.append((names[int(lab[k])], k, j))        # transitions k..j  = rows k..j
        k = j
    return out


def _servo_dev_fn(points_of, tau, bound_m_at, pace_safety, unc_m):
    """vcap_fn for timelaw.PathLimits: the path speed (s-units/s) at which the servo's velocity lag moves the TCP / distal geoms off the plan by the allowed deviation at that point."""
    tau = np.asarray(tau, float)

    def fn(q, dq, P, s):
        n = len(s)
        cap = np.full(n, np.inf)
        for k in range(n):
            lag = tau * dq[k]                                         # rad of lag per unit path speed
            dp = np.linalg.norm(points_of(q[k, :5] - lag) - points_of(q[k, :5]), axis=1).max()      # m of deviation per unit speed
            allow = max(pace_safety * bound_m_at(s[k]) - unc_m, 0.2 * pace_safety * bound_m_at(s[k]))      # never below 20 % of the bound: a floor, not a stop
            if dp > 1e-9:
                cap[k] = allow / dp
        return cap
    return fn


def guard_trace(traj, dt, kinds, clear, twin, prm: TimingParams, i0=0):
    """Predicted (tick index, hp_mm, limit_mm) of the replayer's stall / near-piece guards for a stream of rows at `dt` (servo model: direction-dependent droop + lag, high-passed with 1 s), the same
    quantities as nov21_timing_suite.guards. kinds / clear are indexed like traj."""
    from .servo_model import predicted_measured
    traj = np.asarray(traj, float)
    pm = predicted_measured(traj, dt, twin.sag.gravity_torque, tracking=prm.servo)
    base = traj[0, :5] - pm[0, :5]
    ref = traj[:, :5] - base
    e = pm[:, :5] - ref
    a = dt / (1.0 + dt)
    ema = e[0].copy()
    idx, hp, lim = [], [], []
    for i in range(len(traj)):
        ema = ema + a * (e[i] - ema)
        if i % 2:
            continue
        h = 1000.0 * float(np.linalg.norm(twin.points_of(ref[i] + (e[i] - ema)) - twin.points_of(ref[i]), axis=1).max())
        l_ = prm.stall_mm
        if kinds is not None and kinds[i] not in ("move", "park"):
            c = 1000.0 * clear[i] if clear is not None and np.isfinite(clear[i]) else 1e3
            l_ = min(prm.stall_mm, max(prm.near_floor_mm, 0.5 * c))
        idx.append(i); hp.append(h); lim.append(l_)
    return np.array(idx), np.array(hp), np.array(lim)


def retime_plan(plan, twin, prm: TimingParams, log=None):
    """-> (plan2, report). plan2 has the same path, the same checkpoints (re-indexed), `clear_m` / `kinds` resampled; scale 1.0 is the right replay scale for it.
    report: per segment dict(kind, i0, i1, T_old, T_new, binding), plus `report[-1]['guards']`-style whole-plan closed-loop passes in `plan2.timing_passes` is NOT stored on the plan: see report entry kind 'summary'.
    The closed loop runs on the WHOLE new stream (the servo model's direction state and droop carry across segments, which a per-segment check missed): the stretches whose predicted guard deviation exceeds
    `guard_target` of the limit are slowed in proportion and the plan is rebuilt, up to `refine_iters` times."""
    traj = np.asarray(plan.traj, float)
    if len(traj) < 2:
        return plan, []
    dt = plan.dt
    tm = twin.w.srv._torque_model()
    fk = twin.kin.fk
    caps = np.append(np.where(np.asarray(prm.vmax, float) > 0, np.asarray(prm.vmax, float), prm.max_speed), 3.0)
    vmax6 = caps * prm.speed_margin
    clear = getattr(plan, "clear_m", None)
    kinds = getattr(plan, "kinds", None)
    segs = _segments(traj)
    mults = {}                                           # arm segment index -> speed multiplier over that segment's path coordinate S (<= 1)
    Ss = {}
    passes = []

    def build():
        rows_new, src_old, report = [traj[0].copy()], [0.0], []      # src_old: continuous old row index each new row came from
        seg_of, S_of = [-1], [0.0]
        for si, (kind, i0, i1) in enumerate(segs):
            seg = traj[i0:i1 + 1]
            T_old = (i1 - i0) * dt
            if kind == "hold":
                T = max(T_old * prm.hold_scale, prm.min_hold_s) if T_old > 0 else 0.0
                n = max(1, int(round(T / dt)))
                for m in range(1, n + 1):
                    rows_new.append(seg[-1].copy()); src_old.append(min(i0 + (i1 - i0) * m / n, i1)); seg_of.append(-1); S_of.append(0.0)
                report.append(dict(kind=kind, i0=i0, i1=i1, T_old=T_old, T_new=n * dt, binding=None))
            elif kind == "jaw":
                T = T_old / prm.jaw_scale
                n = max(1, int(round(T / dt)))
                for m in range(1, n + 1):
                    f = i0 + (i1 - i0) * m / n
                    a = int(np.floor(f)); b = min(a + 1, i1); w = f - a
                    rows_new.append(traj[a] * (1 - w) + traj[b] * w); src_old.append(f); seg_of.append(-1); S_of.append(0.0)
                report.append(dict(kind=kind, i0=i0, i1=i1, T_old=T_old, T_new=n * dt, binding=None))
            else:
                dq = np.abs(np.diff(seg, axis=0))
                S = np.concatenate([[0.0], np.cumsum(dq[:, :5].max(1) + 0.3 * dq[:, 5])])
                keep = np.concatenate([[True], np.diff(S) > 1e-9])
                sp = PchipInterpolator(S[keep], seg[keep], axis=0)
                kd = (kinds[i0] if kinds is not None else None)
                kd = kd if kd in ("retreat",) else None
                cl = None if clear is None else np.asarray(clear, float)
                mult = mults.setdefault(si, np.ones(len(S)))

                def bound_m_at(s_, S=S, cl=cl, i0=i0, kinds=kinds):
                    """The allowed deviation (m) at path position s_: the replayer's own guard limits (replay.py) x a safety fraction. Free space (kind move / park): the stall guard. Near pieces: max(near floor, half the planned clearance), at most the stall guard."""
                    i = int(np.clip(np.interp(s_, S, np.arange(len(S))) + i0, 0, len(traj) - 1))
                    near = kinds is not None and kinds[i] not in ("move", "park")
                    if not near:
                        return prm.free_safety * prm.stall_mm / 1000.0
                    c = 1e3
                    if cl is not None:
                        w = cl[max(0, i - 10):i + 11]
                        w = w[np.isfinite(w)]
                        if len(w):
                            c = 1000.0 * float(w.min())
                    return prm.near_safety * min(prm.stall_mm, max(prm.near_floor_mm, 0.5 * c)) / 1000.0
                fn = _servo_dev_fn(twin.points_of, (prm.tau if prm.servo is None else prm.servo.vel_tau_s), bound_m_at, 1.0, prm.uncertainty_mm / 1000.0)
                v6 = vmax6.copy()
                for it in range(4):                                         # the per-tick speed the safety layer will measure must not exceed any cap: the smoothing overshoots the target a little
                    fn_it = (lambda qq, dq_, P_, s_, fn=fn, mult=mult, S=S: fn(qq, dq_, P_, s_) * np.interp(s_, S, mult))
                    t, q, info = timelaw.plan(sp, float(S[-1]), tm, fk, v6, held=None, clear_fn=None, dt=dt, kind=kd, acc_max=prm.acc_max, vcap_fn=fn_it)
                    q = np.asarray(q, float)
                    dn = np.abs(np.diff(q, axis=0))
                    pk = dn[:, :5].max(0) / dt
                    over = pk > caps[:5] * 0.9995
                    if not over.any():
                        break
                    v6[:5] = np.where(over, v6[:5] * caps[:5] / pk * 0.99, v6[:5])
                Sn = np.concatenate([[0.0], np.cumsum(dn[:, :5].max(1) + 0.3 * dn[:, 5])])
                Sn = Sn * (S[-1] / max(Sn[-1], 1e-12))
                rows_new.extend(q[m] for m in range(1, len(q)))
                src_old.extend(list(i0 + np.interp(Sn[1:], S, np.arange(len(S)))))
                seg_of.extend([si] * (len(q) - 1)); S_of.extend(list(Sn[1:]))
                Ss[si] = S
                report.append(dict(kind=kind, i0=i0, i1=i1, T_old=T_old, T_new=float(t[-1]), binding=info.get("binding"), rec_kind=kd, torque_util=info.get("torque_util"), T_bangbang=info.get("T_bangbang")))
        new = np.asarray(rows_new)
        src = np.asarray(src_old)
        idx = np.clip(np.round(src).astype(int), 0, len(traj) - 1)
        ck = [(int(np.argmin(np.abs(src - c[0]))), c[1], c[2]) for c in plan.checkpoints]
        plan2 = replace(plan, traj=new, dt=dt, checkpoints=ck, clear_m=None if clear is None else np.asarray(clear)[idx], kinds=None if kinds is None else [kinds[j] for j in idx])
        return plan2, report, np.asarray(seg_of), np.asarray(S_of)

    for it in range(prm.refine_iters + 1):
        plan2, report, seg_of, S_of = build()
        gi, hp, lim = guard_trace(plan2.traj, dt, plan2.kinds, plan2.clear_m, twin, prm)
        bad = hp > prm.guard_target * lim
        passes.append(dict(it=it, over_ticks=int(bad.sum()), worst_margin_mm=round(float((lim - hp).min()), 2), T=round(len(plan2.traj) * dt, 2)))
        if not bad.any() or it == prm.refine_iters:
            break
        for k in np.flatnonzero(bad):
            row = int(gi[k])
            si = int(seg_of[row])
            if si < 0:
                continue                                                     # a hold or a gripper stretch: not speed-controlled
            S = Ss[si]
            w = max(0.05 * float(S[-1]), 0.03)
            r_ = float(np.clip(prm.guard_target * lim[k] / hp[k], 0.3, 1.0))
            m_ = np.abs(S - S_of[row]) <= w
            mults[si][m_] = np.minimum(mults[si][m_], r_)
    report.append(dict(kind="summary", i0=0, i1=len(traj) - 1, T_old=0.0, T_new=0.0, binding=None, passes=passes))
    return plan2, report


# ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
# #538: reach-aware cap on the replay speed (the stall guard's own metric, predicted before the plan runs).
# The stall guard (replay.py) is |high-passed joint error| mapped to millimetres at the TCP and every distal geom, so a joint's lag costs (lever arm x lag) millimetres: at the long arm's far squares 5.5 deg of pan lag
# is 40 mm. The per-joint speed caps are in rad/s and know nothing of the lever arm, so a fast swing to a far square tripped the guard three times in two nights (12-06 23:44 hover a5, 23:56 carry g5-d4, 12-07 02:25 c6-f6).
# `stall_scale` predicts that metric for the stream the replayer will send (fitted tracking model, the same arithmetic as the replayer) and returns the largest replay scale <= 1 that keeps the predicted peak under
# `margin` x the limit. The limit itself is never touched.
# ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
def predicted_stall_peak(traj, dt, gt, points_of, servo, stall_t=1.0):
    """Predicted peak of the replayer's stall metric (mm) for the stream `traj` ((N, 6) rad) sent one row per `dt` seconds. gt: (N, 5) gravity torques at the rows (independent of dt, so callers compute them once)."""
    from .servo_model import tracking_lag_series
    traj = np.asarray(traj, float)
    n = len(traj)
    lag = tracking_lag_series(np.arange(n) * dt, traj[:, :5], gt, servo)
    e = -(lag - lag[0])                                    # measured minus reference: the replayer's reference is the command minus the standing offset at the start
    ref = traj[:, :5] - lag[0]
    a = dt / (stall_t + dt)
    ema = e[0].copy()
    peak = 0.0
    for i in range(n):
        ema = ema + a * (e[i] - ema)
        if i % 2:
            continue
        h = 1000.0 * float(np.linalg.norm(points_of(ref[i] + (e[i] - ema)) - points_of(ref[i]), axis=1).max())
        peak = max(peak, h)
    return peak


def stall_scale(traj, dt, twin, servo, stall_mm=40.0, margin=0.75, floor=0.25, iters=9):
    """-> (scale, info). `traj` is sent at one row per `dt` seconds at scale 1 (the replayer sends at dt / scale). scale <= 1 is the largest replay scale (searched over [floor, 1]) whose PREDICTED peak of the
    stall metric stays under margin * stall_mm; 1.0 if the plan already does. info: peak_1 (mm at scale 1), peak (mm at the returned scale), limit (mm), T_ratio (1 / scale). If even `floor` is not enough the floor is returned and
    info['ok'] is False (the guard may still trip: the caller logs it)."""
    traj = np.asarray(traj, float)
    gt = np.array([twin.sag.gravity_torque(q[:5]) for q in traj])
    lim = margin * stall_mm

    def peak(s):
        return predicted_stall_peak(traj, dt / s, gt, twin.points_of, servo)
    p1 = peak(1.0)
    info = dict(peak_1=p1, limit=lim, ok=True)
    if p1 <= lim:
        return 1.0, dict(info, peak=p1, T_ratio=1.0)
    lo, hi = floor, 1.0
    p_lo = peak(lo)
    if p_lo > lim:
        return floor, dict(info, peak=p_lo, T_ratio=1.0 / floor, ok=False)
    for _ in range(iters):                                  # bisection on the log scale: the peak falls with the scale (lag ~ speed)
        mid = float(np.sqrt(lo * hi))
        if peak(mid) <= lim:
            lo = mid
        else:
            hi = mid
    return lo, dict(info, peak=peak(lo), T_ratio=1.0 / lo)
