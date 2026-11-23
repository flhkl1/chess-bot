"""The safety layer: independent of the planner, the last thing before a command reaches the arm.

* `validate_trajectory`: joint limits (with margin), per-tick step, speed, TCP workspace box, hover z floor/lock.
  A trajectory that fails ANY check is never started (nothing moves).
* `EStop`: keyboard (space / Esc / q in a tty), SIGINT, or an `ESTOP` file; polled every tick.
* `Deadline`: segment and move timeouts.
Abort policy: stop sending, re-send the present position once so the arm holds, raise. Torque is NOT cut by default
(a powered-off arm falls); the power switch is the real e-stop and the arm should be supported by hand when cut."""
from __future__ import annotations

import select
import signal
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np


class SafetyAbort(RuntimeError):
    pass


def floor_at(lim, p):
    """The hover floor (m) under TCP p: the flat floor + the board plane's slope + the measured surface's residual. None when there is no floor."""
    if lim.z_floor is None:
        return None
    zf = lim.z_floor + (0.0 if lim.plane is None else lim.plane[0] * (p[0] - lim.plane[2]) + lim.plane[1] * (p[1] - lim.plane[3]))
    return zf + (0.0 if lim.floor_extra is None else float(lim.floor_extra(np.asarray(p, float)[:2])))


@dataclass
class Limits:
    lo: np.ndarray            # 6 (rad), inner joint limits incl. margin; gripper included
    hi: np.ndarray
    max_step: float           # rad per tick (arm joints)
    max_speed: float          # rad/s at time_scale 1 (arm joints)
    ws_xy: tuple              # x_min, x_max, y_min, y_max (m)
    ws_z: tuple               # z_min, z_max (m)
    z_floor: float | None = None      # hover mode: TCP never below this (measured at the board centre)
    plane: tuple | None = None        # (slope_x, slope_y, cx, cy): the board plane's height change per metre; the hover floor follows it (a tilted board: ranks 1 and 8 are +-6 mm off the centre height)
    floor_extra: object = None        # callable (x, y) real-frame m -> m: the measured board surface's height above the board plane; the hover floor follows it too (BoardSurface)
    lock_gripper: float | None = None  # hover mode: gripper command must stay within 0.02 rad of this
    joint_speed: np.ndarray | None = None   # per-joint speed caps (rad/s at time_scale 1, 0 = no cap): the speeds the team has MEASURED the real joints to follow (#141)

    @staticmethod
    def from_config(cfg, lo5, hi5, g_lo=-0.17, g_hi=1.74, keep_inside=None):
        """keep_inside: a 5-joint pose (the parking pose HOME_Q, which sits on the stops) that must stay legal."""
        m = np.deg2rad(cfg.joint_margin_deg)
        lo = np.append(np.asarray(lo5, float) + m, g_lo)
        hi = np.append(np.asarray(hi5, float) - m, g_hi)
        if keep_inside is not None:
            k = np.asarray(keep_inside, float)[:5]
            lo[:5], hi[:5] = np.minimum(lo[:5], k - 0.004), np.maximum(hi[:5], k + 0.004)
        js = np.deg2rad(np.asarray(cfg.joint_speed_dps, float)) if len(cfg.joint_speed_dps) == 5 else None
        return Limits(lo, hi, np.deg2rad(cfg.max_step_deg), cfg.max_speed_rad_s, tuple(cfg.workspace_xy_m),
                      tuple(cfg.workspace_z_m), joint_speed=js)


def validate_trajectory(traj, dt: float, lim: Limits, tcp_of, time_scale: float = 1.0, start_q=None, start_tol=0.06):
    """Return a list of human-readable violations (empty = safe). traj: (N, 6) rad, one row per tick of `dt` s of
    planner time; they are replayed at dt/time_scale. tcp_of(q5) -> xyz (m), robot frame."""
    traj = np.asarray(traj, float)
    bad: list[str] = []
    if traj.ndim != 2 or traj.shape[1] != 6 or len(traj) == 0:
        return ["empty or malformed trajectory"]
    if not np.all(np.isfinite(traj)):
        return ["non-finite joint values"]
    if start_q is not None and np.abs(traj[0, :5] - np.asarray(start_q)[:5]).max() > start_tol:
        bad.append(f"start pose is {np.degrees(np.abs(traj[0, :5] - np.asarray(start_q)[:5]).max()):.1f} deg from the arm")
    below, above = traj < lim.lo - 1e-9, traj > lim.hi + 1e-9
    # Starting outside the limits (the arm rests on its own stops, beyond the planner model's range) is allowed while
    # that joint only moves back towards the range: a leading run of out-of-range ticks that never moves further out.
    for j in range(6):
        for mask, sign in ((below, 1.0), (above, -1.0)):
            if not mask[0, j]:
                continue
            if mask[:, j].all():
                continue                     # never gets back into range: rejected below
            n = int(np.argmin(mask[:, j]))   # first tick back inside
            if np.all(sign * np.diff(traj[:n + 1, j]) >= -1e-9):
                mask[:n, j] = False          # recovering into range: fine; anything after re-entry is checked as usual
    for j in range(6):
        if below[:, j].any() or above[:, j].any():
            k = int(np.flatnonzero(below[:, j] | above[:, j])[0])
            bad.append(f"joint {j} out of limits at tick {k}: {np.degrees(traj[k, j]):.1f} deg "
                       f"(allowed {np.degrees(lim.lo[j]):.1f}..{np.degrees(lim.hi[j]):.1f})")
    d = np.abs(np.diff(traj[:, :5], axis=0))
    if len(d) and d.max() > lim.max_step + 1e-9:
        bad.append(f"joint step {np.degrees(d.max()):.2f} deg/tick exceeds {np.degrees(lim.max_step):.2f}")
    v = d.max() / (dt / time_scale) if len(d) else 0.0
    if v > lim.max_speed + 1e-9:
        bad.append(f"joint speed {v:.2f} rad/s exceeds {lim.max_speed:.2f} (time_scale {time_scale})")
    if lim.joint_speed is not None and len(d):
        vj = d.max(0) / (dt / time_scale)
        for j in range(5):
            if lim.joint_speed[j] > 0 and vj[j] > lim.joint_speed[j] + 1e-9:
                bad.append(f"joint {j} speed {np.degrees(vj[j]):.1f} deg/s exceeds the measured-safe {np.degrees(lim.joint_speed[j]):.1f} deg/s (time_scale {time_scale})")
    if lim.lock_gripper is not None and np.abs(traj[:, 5] - lim.lock_gripper).max() > 0.02:
        bad.append("hover mode: gripper command changes")
    stride = max(1, len(traj) // 4000)
    lo_b = np.array([lim.ws_xy[0], lim.ws_xy[2], lim.ws_z[0]]); hi_b = np.array([lim.ws_xy[1], lim.ws_xy[3], lim.ws_z[1]])
    box_dist = lambda p: float(np.linalg.norm(np.maximum(lo_b - p, 0) + np.maximum(p - hi_b, 0)))   # noqa: E731
    # A start outside the box (the arm parked upright above it) is allowed while the TCP gets no more than 5 mm further
    # outside than where it started (a joint-space move off a stop can rise a little first), and it must end inside.
    entering, d0 = None, None
    ticks = list(range(0, len(traj), stride))
    if ticks[-1] != len(traj) - 1:
        ticks.append(len(traj) - 1)          # always check the last tick: a trajectory must END inside the box
    box_bad = False
    for k in ticks:
        p = tcp_of(traj[k, :5])
        dist = box_dist(np.asarray(p, float))
        if k == 0:
            entering, d0 = dist > 0, dist
        if dist > 0 and not box_bad:
            if not (entering and dist <= d0 + 0.005):
                bad.append(f"TCP {np.round(p, 3).tolist()} outside the workspace box at tick {k}"
                           + (" (moving away from it)" if entering else ""))
                box_bad = True
            elif k == len(traj) - 1:
                bad.append(f"TCP {np.round(p, 3).tolist()} outside the workspace box at the end of the trajectory")
                box_bad = True
        elif dist == 0:
            entering = False
        zf = floor_at(lim, p)
        if zf is not None and p[2] < zf - 1e-4:
            bad.append(f"hover mode: TCP z {p[2]*1000:.0f} mm below the floor {zf*1000:.0f} mm at tick {k}")
            break
    return bad


class EStop:
    """Polled every tick. Triggers: `trip()`, SIGINT (Ctrl-C), a file named ESTOP, or space/Esc/q on a tty."""

    def __init__(self, flag_file: str | Path = "ESTOP", use_keyboard: bool = True, use_signal: bool = True):
        self.flag_file, self._ev = Path(flag_file), threading.Event()
        self._old = None
        self._tty = None
        self._kb = use_keyboard
        if use_signal and threading.current_thread() is threading.main_thread():
            self._old = signal.signal(signal.SIGINT, lambda *_: self._ev.set())

    def arm(self):
        """Start listening to the keyboard (cbreak) - only while the arm is moving, so input() prompts stay normal."""
        if self._kb and self._tty is None and sys.stdin.isatty():
            try:
                import termios
                import tty
                self._tty = termios.tcgetattr(sys.stdin)
                tty.setcbreak(sys.stdin.fileno())
            except Exception:
                self._tty = None

    def disarm(self):
        if self._tty is not None:
            import termios
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._tty)
            self._tty = None

    def reset(self):
        self._ev.clear()

    def trip(self):
        self._ev.set()

    def tripped(self) -> bool:
        if self._ev.is_set() or self.flag_file.exists():
            return True
        if self._tty is not None and select.select([sys.stdin], [], [], 0)[0]:
            if sys.stdin.read(1) in (" ", "\x1b", "q", "Q"):
                self._ev.set()
                return True
        return False

    def check(self):
        if self.tripped():
            raise SafetyAbort("E-STOP")

    def close(self):
        self.disarm()
        if self._old is not None:
            signal.signal(signal.SIGINT, self._old)


class Deadline:
    def __init__(self, seconds: float, what: str):
        self.t_end, self.what = time.monotonic() + seconds, what

    def check(self):
        if time.monotonic() > self.t_end:
            raise SafetyAbort(f"timeout: {self.what}")


def retime(plan, lim: Limits, time_scale: float):
    """Make a plan satisfy the speed and per-tick step caps WITHOUT changing its path: slow it down if its peak joint speed
    exceeds `lim.max_speed` (time dilation), and subdivide ticks (linear interpolation, checkpoint indices remapped) if a
    per-tick step exceeds `lim.max_step`. Returns (plan2, effective_time_scale)."""
    from dataclasses import replace
    traj = np.asarray(plan.traj, float)
    if len(traj) < 2:
        return plan, time_scale
    d = np.abs(np.diff(traj[:, :5], axis=0)).max(1)
    v = d.max() / plan.dt
    scale = min(time_scale, lim.max_speed / v) if v > 0 else time_scale
    if lim.joint_speed is not None:                  # per-joint caps: the whole plan slows together (the path is unchanged), so no joint outruns its measured limit
        vj = np.abs(np.diff(traj[:, :5], axis=0)).max(0) / plan.dt
        for j in range(5):
            if lim.joint_speed[j] > 0 and vj[j] > 0:
                scale = min(scale, lim.joint_speed[j] / vj[j])
    k = max(1, int(np.ceil(d.max() / lim.max_step - 1e-9)))
    if k > 1:
        t = np.arange(len(traj))
        tt = np.arange((len(traj) - 1) * k + 1) / k
        traj = np.stack([np.interp(tt, t, traj[:, j]) for j in range(6)], 1)
        idx = np.minimum((tt + 0.5).astype(int), len(plan.traj) - 1)          # each subdivided tick keeps the nearest original tick's clearance / segment kind
        plan = replace(plan, traj=traj, dt=plan.dt / k, checkpoints=[(i * k, h, lb) for i, h, lb in plan.checkpoints],
                       clear_m=None if getattr(plan, "clear_m", None) is None else np.asarray(plan.clear_m)[idx],
                       kinds=None if getattr(plan, "kinds", None) is None else [plan.kinds[j] for j in idx])
    return plan, scale


def preflight(driver, expected_torque_limit: dict | None = None):
    """Refuse to move unless every servo reports Status 0 AND its Torque_Limit is at the configured value. A servo whose overload protection has tripped runs on Protective_Torque (20 %) and may stay
    there (latched) until a power cycle (#141): moving then looks like a stall. Call before every session, every move and after any abort. Raises SafetyAbort naming the servos; returns the readings."""
    h = driver.read_health()
    exp = expected_torque_limit or {}
    bad = []
    for j, st in h["Status"].items():
        if st:
            bad.append(f"{j}: Status {st:#x} (error flag set)")
    for j, v in h["Torque_Limit"].items():
        e = exp.get(j)
        if e is not None and v != e:
            bad.append(f"{j}: Torque_Limit {v} is not the configured {e} (protection tripped / latched?)")
    if bad:
        raise SafetyAbort("pre-flight refused, nothing moved: " + "; ".join(bad) + ". Check the load, then power-cycle the arm if a Torque_Limit stays low.")
    return h


def command_ok(q6, lim: Limits, tcp_of) -> bool:
    """One commanded pose (a trimmed hold command) against the same limits the plan was validated with: joint limits, the workspace box, the hover floor / board plane."""
    q6 = np.asarray(q6, float)
    if (q6[:6] < lim.lo - 1e-9).any() or (q6[:6] > lim.hi + 1e-9).any():
        return False
    p = np.asarray(tcp_of(q6[:5]), float)
    if not (lim.ws_xy[0] <= p[0] <= lim.ws_xy[1] and lim.ws_xy[2] <= p[1] <= lim.ws_xy[3] and lim.ws_z[0] <= p[2] <= lim.ws_z[1]):
        return False
    if lim.z_floor is not None:
        zf = floor_at(lim, p)
        if p[2] < zf - 1e-4:
            return False
    return True


def retime_per_segment(plan, lim: Limits, window=6):
    """Per-segment time scaling under the per-joint speed caps: each tick runs at the fastest rate (<= 1) at which no joint exceeds its cap, so ONE fast stretch no longer slows the WHOLE plan (the team's first game: every robot move ran at
    x0.24 because one stretch was over the 0.8 rad/s cap). The path is unchanged; the ticks are re-spaced along it (rate smoothed by a min filter of +-window ticks, so the slowdown starts before the fast stretch and ends after it).
    -> (new_plan, uniform_duration_s, segmented_duration_s)."""
    from dataclasses import replace
    traj = np.asarray(plan.traj, float)
    n = len(traj)
    if n < 3:
        return plan, n * plan.dt, n * plan.dt
    v = np.abs(np.diff(traj[:, :5], axis=0)) / plan.dt                          # rad/s per joint between ticks
    cap = np.full(5, lim.max_speed)
    if lim.joint_speed is not None:
        cap = np.where(lim.joint_speed > 0, np.minimum(cap, lim.joint_speed), cap)
    step_cap = lim.max_step / plan.dt
    with np.errstate(divide="ignore", invalid="ignore"):
        r = np.min(np.where(v > 1e-9, cap[None, :] / v, 1.0), axis=1)
    r = np.clip(r, 0.02, 1.0)
    r = np.r_[r, r[-1]]                                                           # one rate per tick
    r = np.array([r[max(0, i - window):i + window + 1].min() for i in range(n)])
    uniform = n * plan.dt / max(float(r.min()), 1e-3)
    u, us = 0.0, [0.0]
    while u < n - 1 - 1e-9 and len(us) < 60 * n:
        u = min(n - 1.0, u + float(np.interp(u, np.arange(n), r)))
        us.append(u)
    us = np.array(us)
    new_traj = np.stack([np.interp(us, np.arange(n), traj[:, j]) for j in range(traj.shape[1])], 1)
    idx = np.minimum(np.round(us).astype(int), n - 1)
    new = replace(plan, traj=new_traj, checkpoints=[(int(np.argmin(np.abs(us - i))), h, lb) for i, h, lb in plan.checkpoints],
                  clear_m=None if getattr(plan, "clear_m", None) is None else np.asarray(plan.clear_m)[idx],
                  kinds=None if getattr(plan, "kinds", None) is None else [plan.kinds[j] for j in idx])
    return new, float(uniform), len(us) * plan.dt
