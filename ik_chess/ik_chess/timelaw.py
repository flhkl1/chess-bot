"""Time law of a path under every limit at once (issue #111): a numerical time-optimal path parameterisation (TOPP) with a jerk-smoothed result.

For a joint path q(s) (s = the executor's path parameter, `Servo.run_mj`), the state is (s, sdot) and the control is sddot. Every limit is a bound on sddot at (s, sdot):
  speed ......... |q'_i| sdot <= VMAX_i                                                    (joint speed, traj.VMAX)
  torque ........ |tau_i| <= 80 % of the 2.94 N.m stall, tau = c + A sddot + E sdot + Q sdot^2 from MuJoCo inverse dynamics (gravity, the shoulder spring, inertia, Coriolis, joint damping)
  slip .......... MEASURED capacity of the pinch, not computed from the squeeze: scripts/grip_probe.py ramps an external force on the held piece along each gripper axis (closing, pad face, toward the tips)
                  and finds the acceleration a_slip at which it first moves 1 mm / turns 3 deg; the law limits the CoG acceleration along each gripper axis to a_slip / SAFETY (assets/slip_table.json,
                  per piece type, interpolated in the jaw friction mu = scene.jaw_mu()). No table for the type -> the law refuses (the executor keeps the old time law).
  tip-over ...... while the piece's base is within TIP_ZONE of the board, horizontal |a| <= g r_base / h_cog / SAFETY (stopping acceleration against base width and height)
  neighbours .... TCP speed <= V_NEAR wherever the planned clearance is under NEAR_CLEAR (a tracking error must not reach a neighbour; the executor's Cartesian monitor stays on)
The maximum-velocity curve and the forward / backward passes give the bang-bang time-optimal profile; its velocity is then smoothed in time (two moving averages), which makes the
acceleration continuous (bounded jerk) at the price of about SMOOTH_S seconds per move, and the exact torque of the smoothed stream is checked again (budget shrinks until it holds)."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

G = 9.81
SAFETY = 1.5              # slip / tip limits are divided by this (documented margin)
V_NEAR = 0.25             # m/s TCP speed near neighbours
NEAR_CLEAR = 0.015        # m planned clearance below which V_NEAR applies
TIP_ZONE = 0.010          # m: base height above the board below which the tip-over limit applies
SMOOTH_S = 0.05           # s, length of each of the two moving-average passes
RETREAT_V = float(__import__("os").environ.get("IK_RETREAT_V", "0.10"))     # m/s: TCP speed cap while the open gripper leaves a just-released piece (first RETREAT_H of the retreat); 0 = off
PRESS_V = float(__import__("os").environ.get("IK_PRESS_V", "0.08"))       # m/s: TCP speed cap over the last RETREAT_H of the approach to the clock button; 0 = off
RETREAT_H = 0.03          # m above the release pose
NV = 40                   # velocity grid per path point


def tip_mask_of(held, base_z, cog):
    """Path points where the held piece's base is within TIP_ZONE of the board (it can tip there): above the surface under the CoG on a measured board, else above the flat board_top."""
    ground = held.board_top if held.top_at is None else np.asarray(held.top_at(np.asarray(cog, float)[:, :2]), float)
    return (np.asarray(base_z, float) - ground) < TIP_ZONE


@dataclass
class HeldPiece:
    mass: float               # kg
    cog_local: np.ndarray     # m, centre of gravity relative to the TCP, in the gripper frame
    r_base: float             # m, base radius (tip-over)
    h_cog: float              # m, CoG height above the base
    typ: str = "pawn"
    axis_a: object = None     # (3,) m/s2 per gripper axis (close, face, tips): measured a_slip / SAFETY; None = no measured table -> the law refuses
    mu: float = field(default_factory=lambda: __import__("ik_chess.scene", fromlist=["jaw_mu"]).jaw_mu())      # pad friction: scene.jaw_mu() (IK_JAW_MU), the SAME value the sim's jaws use; 0.3 bare printed pad, ~0.8 TPU skin (FINGERTIPS.md)
    grip_n: float = field(default_factory=lambda: __import__("ik_chess.scene", fromlist=["grip_n"]).grip_n())      # N per pad: scene.grip_n() (IK_GRIP_N), measured in the sim by scripts/grip_probe.py; on the real arm the servo current limit (T12)
    rho: float = 0.003        # m: radius of the pad / round-piece contact patch (assumed, 3 mm)
    board_top: float = 0.0
    top_at: object = None     # optional (N, 2) xy -> (N,) surface height: the ground under the CoG on a measured (non-flat) board; None = the flat `board_top`

    @property
    def c_pivot(self):
        return 2.0 * (2.0 / 3.0) * self.mu * self.rho * self.grip_n

    @property
    def a_shear(self):
        return 2.0 * self.mu * self.grip_n / self.mass / SAFETY

    @property
    def a_tip(self):
        return G * self.r_base / self.h_cog / SAFETY


def _interval_lin(a, lo_rhs, hi_rhs):
    """sddot interval from lo_rhs <= a sddot <= hi_rhs (a, rhs: (n,) arrays) -> (lo, hi); empty gives lo > hi."""
    pos, neg = a > 1e-9, a < -1e-9
    lo = np.full(a.shape, -np.inf)
    hi = np.full(a.shape, np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        lo = np.where(pos, lo_rhs / a, np.where(neg, hi_rhs / a, lo))
        hi = np.where(pos, hi_rhs / a, np.where(neg, lo_rhs / a, hi))
    zero = ~(pos | neg)
    bad = zero & ((lo_rhs > 0) | (hi_rhs < 0))
    return np.where(bad, np.inf, lo), np.where(bad, -np.inf, hi)


def _interval_norm(u, h, A):
    """sddot interval from |u sddot + h| <= A, u, h: (n,3)."""
    uu = (u * u).sum(1)
    uh = (u * h).sum(1)
    hh = (h * h).sum(1)
    disc = uh * uh - uu * (hh - A * A)
    with np.errstate(divide="ignore", invalid="ignore"):
        sq = np.sqrt(np.maximum(disc, 0.0))
        lo = (-uh - sq) / uu
        hi = (-uh + sq) / uu
    tiny = uu < 1e-12
    ok_tiny = hh <= A * A
    lo = np.where(tiny, np.where(ok_tiny, -np.inf, np.inf), lo)
    hi = np.where(tiny, np.where(ok_tiny, np.inf, -np.inf), hi)
    empty = (disc < 0) & ~tiny
    return np.where(empty, np.inf, lo), np.where(empty, -np.inf, hi)


class PathLimits:
    """Everything that depends on the geometric path only (not on the time law), on a grid of n points."""

    def __init__(self, sp, S, tm, fk, vmax, held: HeldPiece = None, clear_fn=None, n=None, tau_frac=1.0, kind=None, acc_max=None, vcap_fn=None):
        if held is not None and held.axis_a is None:
            raise ValueError(f"no measured slip limit for a {held.typ} at jaw mu {held.mu}: run scripts/grip_probe.py and merge it into assets/slip_table.json")
        n = int(n or np.clip(S / 0.004, 120, 400))
        self.S, self.n = S, n
        self.s = np.linspace(0.0, S, n)
        self.ds = self.s[1] - self.s[0]
        q = np.asarray(sp(self.s), float)
        self.q = q
        dq = np.gradient(q[:, :5], self.s, axis=0, edge_order=2)
        ddq = np.gradient(dq, self.s, axis=0, edge_order=2)
        self.dq6 = np.gradient(q, self.s, axis=0, edge_order=2)
        self.tm, self.tau_frac = tm, tau_frac
        # ---- torque coefficients: tau(s, sd, sdd) = c + A sdd + E sd + Q sd^2 ----
        z = np.zeros(5)
        c = np.empty((n, 5)); A = np.empty((n, 5)); E = np.empty((n, 5)); Q = np.empty((n, 5))
        for k in range(n):
            c[k] = tm.tau(q[k, :5], z, z)
            A[k] = tm.tau(q[k, :5], z, dq[k]) - c[k]
            b1 = tm.tau(q[k, :5], dq[k], ddq[k]) - c[k]
            b2 = tm.tau(q[k, :5], 2 * dq[k], 4 * ddq[k]) - c[k]
            Q[k] = (b2 - 2 * b1) / 2.0
            E[k] = b1 - Q[k]
        self.c, self.A, self.E, self.Q = c, A, E, Q
        self.lim = np.maximum(tm.limit * tau_frac, np.abs(c) + 0.25)         # a pose whose gravity alone is over budget keeps 0.25 N.m of room (as TorqueModel.ratio)
        self.static_over = float((np.abs(c) > tm.limit).any(1).mean())
        self.vcap = (vmax[:5][None, :] / np.maximum(np.abs(dq), 1e-9)).min(1)
        self.dq = dq
        self.ddq = ddq
        # ---- Cartesian quantities ----
        P = np.empty((n, 3)); Rm = np.empty((n, 3, 3))
        for k in range(n):
            P[k], Rm[k] = fk(q[k, :5])
        self.P = P
        dP = np.gradient(P, self.s, axis=0, edge_order=2)
        self.dP = dP
        spd_tcp = np.linalg.norm(dP, axis=1)
        self.near = np.zeros(n, bool)
        if clear_fn is not None:
            self.near = np.asarray(clear_fn(q), float) < NEAR_CLEAR
            self.vcap = np.where(self.near, np.minimum(self.vcap, V_NEAR / np.maximum(spd_tcp, 1e-9)), self.vcap)
        self.acc_max = None if acc_max is None else np.asarray(acc_max, float)[:5]      # per-joint acceleration caps (rad/s2): |q'' sdd + q''' sd^2| <= a_j (the real arm: #147)
        if vcap_fn is not None:                         # extra speed cap along the path (the real arm: the clearance-aware servo-lag term): vcap_fn(q (n,6), dq (n,5), P (n,3), s (n,)) -> (n,) in s-units per second
            self.vcap = np.minimum(self.vcap, np.asarray(vcap_fn(q, dq, P, self.s), float))
        if kind == "retreat" and RETREAT_V > 0:        # the open jaws are still beside the piece just put down (0.5 mm drags in the final 20-ply game): leave it slowly
            lift = (P[:, 2] - P[0, 2]) < RETREAT_H
            self.vcap = np.where(lift, np.minimum(self.vcap, RETREAT_V / np.maximum(spd_tcp, 1e-9)), self.vcap)
        if kind == "press" and PRESS_V > 0:           # the last 3 cm onto the clock button: arrive slowly (a 0.7 mm brush that did not register a press in the final 20-ply game)
            near_end = (P[:, 2] - P[-1, 2]) < RETREAT_H
            self.vcap = np.where(near_end, np.minimum(self.vcap, PRESS_V / np.maximum(spd_tcp, 1e-9)), self.vcap)
        self.held = held
        if held is not None:
            cog = P + np.einsum("kij,j->ki", Rm, held.cog_local)
            c1 = np.gradient(cog, self.s, axis=0, edge_order=2)
            c2 = np.gradient(c1, self.s, axis=0, edge_order=2)
            g0 = np.array([0.0, 0.0, G])
            r = cog - P
            ax = Rm[:, :, 0]
            m = held.mass
            self.ax_alpha = np.einsum("kji,kj->ki", Rm, c1)          # CoG acceleration component along each gripper axis = alpha s'' + beta s'^2
            self.ax_beta = np.einsum("kji,kj->ki", Rm, c2)
            self.c1, self.c2, self.g0 = c1, c2, g0
            base_z = cog[:, 2] - held.h_cog
            self.tip_mask = tip_mask_of(held, base_z, cog)
        # ---- velocity grid and the sddot interval on it ----
        self.vg = self.vcap[:, None] * np.linspace(0.0, 1.0, NV)[None, :]
        self.LO = np.empty((n, NV)); self.HI = np.empty((n, NV))
        for j in range(NV):
            self.LO[:, j], self.HI[:, j] = self.interval(self.vg[:, j])
        feas = self.LO <= self.HI + 1e-12
        # the maximum-velocity curve: the largest grid velocity whose interval is non-empty (and ends are at rest)
        idx = np.array([np.flatnonzero(f).max() if f.any() else 0 for f in feas])
        self.mvc = self.vg[np.arange(n), idx]
        self.mvc[0] = 0.0
        self.mvc[-1] = 0.0

    def interval(self, sd, frac=1.0, idx=None):
        """(lo, hi) of sddot at sdot=sd (array over all n points, or scalar sd with idx a single point)."""
        sl = slice(None) if idx is None else slice(idx, idx + 1)
        sd = np.atleast_1d(sd)
        lim = self.lim[sl] * frac
        rest = self.c[sl] + self.E[sl] * sd[:, None] + self.Q[sl] * (sd[:, None] ** 2)
        lo = np.full(len(sd), -np.inf); hi = np.full(len(sd), np.inf)
        for i in range(5):
            l_, h_ = _interval_lin(self.A[sl][:, i], -lim[:, i] - rest[:, i], lim[:, i] - rest[:, i])
            lo, hi = np.maximum(lo, l_), np.minimum(hi, h_)
        if self.acc_max is not None:
            for i in range(5):
                if self.acc_max[i] > 0:
                    l_, h_ = _interval_lin(self.dq[sl][:, i], -self.acc_max[i] * frac - self.ddq[sl][:, i] * sd ** 2, self.acc_max[i] * frac - self.ddq[sl][:, i] * sd ** 2)
                    lo, hi = np.maximum(lo, l_), np.minimum(hi, h_)
        hp = self.held
        if hp is not None:
            for ai in range(3):
                A_ = hp.axis_a[ai] * frac
                l_, h_ = _interval_lin(self.ax_alpha[sl][:, ai], -A_ - self.ax_beta[sl][:, ai] * sd ** 2, A_ - self.ax_beta[sl][:, ai] * sd ** 2)
                lo, hi = np.maximum(lo, l_), np.minimum(hi, h_)
            if self.tip_mask[sl].any():
                u = self.c1[sl].copy(); u[:, 2] = 0
                h2 = self.c2[sl] * (sd ** 2)[:, None]; h2[:, 2] = 0
                l_, h_ = _interval_norm(u, h2, hp.a_tip * frac)
                m_ = self.tip_mask[sl]
                lo = np.where(m_, np.maximum(lo, l_), lo); hi = np.where(m_, np.minimum(hi, h_), hi)
        return lo, hi

    def _lookup(self, k, v, which):
        row = self.HI[k] if which == "hi" else self.LO[k]
        return float(np.interp(v, self.vg[k], row))

    def profile(self):
        """Time-optimal sdot^2 on the grid (forward then backward pass). Returns (v (n,), t (n,))."""
        n, ds = self.n, self.ds
        v = np.zeros(n)
        for k in range(n - 1):
            a = self._lookup(k, v[k], "hi")
            v[k + 1] = min(self.mvc[k + 1], np.sqrt(max(v[k] ** 2 + 2 * ds * max(a, 0.0), 0.0)))
        v[-1] = 0.0
        for k in range(n - 1, 0, -1):
            a = self._lookup(k, v[k], "lo")                       # most negative sddot at point k
            v[k - 1] = min(v[k - 1], np.sqrt(max(v[k] ** 2 + 2 * ds * max(-a, 0.0), 0.0)))
        vm = np.maximum(v, 1e-3)
        dt = 2 * ds / (vm[:-1] + vm[1:])
        return v, np.concatenate([[0.0], np.cumsum(dt)])


def sample(pl: PathLimits, v, t, dt=0.02, smooth=SMOOTH_S):
    """Bang-bang profile -> smoothed uniform-time stream. Returns (t_out, s_out (monotone, ends at S))."""
    T = t[-1]
    h = 0.005
    tf = np.arange(0.0, T + 2 * smooth * 2 + h, h)
    sdot = np.interp(tf, t, v, right=0.0)
    w = max(1, int(round(smooth / h)))
    ker = np.ones(w) / w
    for _ in range(2):
        sdot = np.convolve(sdot, ker, mode="full")[: len(tf)]
    s = np.concatenate([[0.0], np.cumsum(0.5 * (sdot[1:] + sdot[:-1]) * h)])
    s *= pl.S / max(s[-1], 1e-9)                                   # area is conserved up to the discretisation: pin the end
    keep = np.flatnonzero(sdot > 1e-4)
    t_end = tf[keep[-1]] + h if len(keep) else T
    n = int(np.ceil(t_end / dt)) + 1
    tt = np.arange(n) * dt
    ss = np.interp(tt, tf, s)
    ss[-1] = pl.S
    return tt, np.minimum(ss, pl.S)


def binding(pl: PathLimits, t, s, q=None):
    """Which limit is closest to binding along the executed stream: fractions of samples per class (utilisation = demand / limit, the largest one wins)."""
    tt = np.asarray(t)
    sd = np.gradient(s, tt)
    sdd = np.gradient(sd, tt)
    k = np.clip(np.searchsorted(pl.s, s), 0, pl.n - 1)
    util = {}
    tau = pl.c[k] + pl.A[k] * sdd[:, None] + pl.E[k] * sd[:, None] + pl.Q[k] * (sd ** 2)[:, None]
    util["torque"] = (np.abs(tau) / pl.lim[k]).max(1)
    util["speed"] = sd / np.maximum(pl.vcap[k], 1e-9)
    if pl.held is not None:
        for ai, nm in enumerate(("slip_close", "slip_face", "slip_tips")):
            util[nm] = np.abs(pl.ax_alpha[k][:, ai] * sdd + pl.ax_beta[k][:, ai] * sd ** 2) / pl.held.axis_a[ai]
        a3 = pl.c1[k] * sdd[:, None] + pl.c2[k] * (sd ** 2)[:, None] + pl.g0
        a2 = a3[:, :2] - pl.g0[:2]
        util["tip"] = np.where(pl.tip_mask[k], np.linalg.norm(a2, axis=1) / pl.held.a_tip, 0.0)
    names = list(util)
    U = np.stack([util[n] for n in names], 1)
    moving = sd > 0.02 * max(sd.max(), 1e-9)
    win = U.argmax(1)
    out = {n: float(np.mean(win[moving] == i)) for i, n in enumerate(names)} if moving.any() else {}
    out["_peak_util"] = {n: float(util[n].max()) for n in names}
    return out


def plan(sp, S, tm, fk, vmax, held=None, clear_fn=None, dt=0.02, tau_frac=1.0, max_iter=6, kind=None, acc_max=None, vcap_fn=None):
    """-> (t (M,), q (M,6), info dict). Shrinks the budget until the smoothed stream passes the exact check (torque from finite differences of the stream)."""
    pl = PathLimits(sp, S, tm, fk, vmax, held, clear_fn, tau_frac=tau_frac, kind=kind, acc_max=acc_max, vcap_fn=vcap_fn)
    frac = 1.0
    for it in range(max_iter):
        v, t = pl.profile() if frac == 1.0 else _scaled_profile(pl, frac)
        tt, ss = sample(pl, v, t, dt)
        q = np.asarray(sp(ss), float)
        prof = tm.profile(tt, q)
        over = float((np.abs(prof) / pl.lim[np.clip(np.searchsorted(pl.s, ss), 0, pl.n - 1)]).max())
        sd = np.gradient(ss, tt)
        sp_over = float((np.abs(np.gradient(q[:, :5], tt, axis=0)) / vmax[:5]).max())
        if over <= 1.03 and sp_over <= 1.03:
            break
        frac *= 0.9
    info = dict(T=float(tt[-1]), iters=it + 1, frac=frac, torque_util=over, speed_util=sp_over, static_over=pl.static_over, T_bangbang=float(t[-1]), binding=binding(pl, tt, ss))
    return tt, q, info


def _scaled_profile(pl, frac):
    LO0, HI0 = pl.LO.copy(), pl.HI.copy()
    for j in range(NV):
        pl.LO[:, j], pl.HI[:, j] = pl.interval(pl.vg[:, j], frac=frac)
    feas = pl.LO <= pl.HI + 1e-12
    idx = np.array([np.flatnonzero(f).max() if f.any() else 0 for f in feas])
    mvc0 = pl.mvc.copy()
    pl.mvc = pl.vg[np.arange(pl.n), idx]
    pl.mvc[0] = pl.mvc[-1] = 0.0
    try:
        return pl.profile()
    finally:
        pl.LO, pl.HI, pl.mvc = LO0, HI0, mvc0


def slip_threshold(mass, mu, grip_n):
    """Horizontal acceleration (m/s2) at which a pinch of squeeze grip_n per pad and friction mu lets go: 2 mu N = m sqrt(g^2 + a^2). 0.0 if it cannot hold at rest."""
    r = (2.0 * mu * grip_n / mass) ** 2 - G * G
    return float(np.sqrt(r)) if r > 0 else 0.0


def allowed_accel(held: HeldPiece):
    """The law's own horizontal acceleration limit for the shear slip (the SAFETY-reduced threshold)."""
    r = held.a_shear ** 2 - G * G
    return float(np.sqrt(r)) if r > 0 else 0.0


import json as _json
import os as _os
from pathlib import Path as _Path

TABLE_PATH = _Path(_os.environ.get("IK_SLIP_TABLE", str(_Path(__file__).resolve().parent / "assets" / "slip_table.json")))


def slip_limits(typ, mu, table=None):
    """(3,) measured a_slip / SAFETY per gripper axis (close, face, tips) for piece type `typ` at jaw friction `mu`, or None when there is no table / no entry.
    The table maps mu -> type -> a_slip per axis; between tabulated mu values the capacity is interpolated linearly (the tapered-contact capacity mu cos(theta) - sin(theta) is affine in mu);
    below the lowest tabulated mu it is scaled down proportionally, above the highest it is held at the highest value (conservative both ways)."""
    if table is None:
        try:
            table = _json.load(open(TABLE_PATH))
        except (OSError, ValueError):
            return None
    rows = sorted((float(k), v[typ]["a_slip"]) for k, v in table.items() if typ in v)
    if not rows:
        return None
    ax = ("close", "face", "tips")
    vals = np.array([[np.inf if r[1].get(a) is None else r[1][a] for a in ax] for r in rows])
    mus = np.array([r[0] for r in rows])
    if mu <= mus[0]:
        out = vals[0] * mu / mus[0]
    elif mu >= mus[-1]:
        out = vals[-1]
    else:
        out = np.array([np.interp(mu, mus, vals[:, i]) for i in range(3)])
    return np.minimum(out, 50.0) / SAFETY             # an axis that never slipped in the probe (inf) is capped at 50 m/s2 before the safety factor
