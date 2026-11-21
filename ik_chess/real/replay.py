"""Stream a validated twin trajectory to a driver, one command per tick, with e-stop, timeouts, tracking-error abort
and a real-jaw check at every grasp checkpoint."""
from __future__ import annotations

import time

import numpy as np

from .safety import Deadline, EStop, Limits, SafetyAbort, validate_trajectory


class Replayer:
    def __init__(self, driver, lim: Limits, tcp_of, estop: EStop | None = None, time_scale=1.0, track_tol=np.deg2rad(10),
                 track_time=0.6, segment_timeout=90.0, grip_margin=0.025, hooks=(), sleep=time.sleep, clock=time.monotonic,
                 log=print, pace_lead=0.0, pace_hold=3.0):
        self.d, self.lim, self.tcp_of = driver, lim, tcp_of
        self.pace_lead, self.pace_hold = float(pace_lead), float(pace_hold)       # rad; 0 = off (the command index never waits)
        self.paced_s = 0.0
        self.estop = estop or EStop(use_keyboard=False, use_signal=False)
        self.scale, self.track_tol, self.track_time = time_scale, track_tol, track_time
        self.seg_timeout, self.grip_margin = segment_timeout, grip_margin
        self.hooks, self.sleep, self.clock, self.log = list(hooks), sleep, clock, log
        self.commanded = 0

    def abort(self, why: str):
        """Hold position (goal := present), never cut torque, then raise."""
        try:
            self.d.hold()
        finally:
            for h in self.hooks:
                h("abort", why)
        raise SafetyAbort(why)

    def run(self, plan, check_only=False):
        """Validate the whole plan first, then replay. Returns the list of grasp checks [(label, ok, measured_jaw)]."""
        q_now = self.d.read_q()
        bad = validate_trajectory(plan.traj, plan.dt, self.lim, self.tcp_of, self.scale, start_q=q_now)
        if bad:
            raise SafetyAbort("trajectory rejected, nothing was moved: " + "; ".join(bad))
        if check_only:
            return []
        self.estop.arm()
        try:
            return self._stream(plan)
        finally:
            self.estop.disarm()

    def _stream(self, plan):
        dl = Deadline(self.seg_timeout / max(self.scale, 1e-3) if self.scale < 1 else self.seg_timeout, plan.name)
        dt = plan.dt / self.scale
        ck = {c[0]: c for c in plan.checkpoints}
        checks = []
        t_next, bad_since = self.clock(), None
        base = None
        if self.pace_lead > 0:
            q_first = np.asarray(plan.traj[0], float)
            base = q_first[:5] - self.d.read_q()[:5]          # the standing offset of each joint (gravity against P control) at rest: not a lag
        held = 0.0
        for i, q in enumerate(plan.traj):
            try:
                self.estop.check()
                dl.check()
            except SafetyAbort as e:
                self.abort(str(e))
            if base is not None and i > 0:
                # synchronised slowdown: while any joint is more than pace_lead behind (beyond its standing offset) the schedule WAITS (the arm keeps its last command): every joint slows together
                # and the arm stays on the collision-checked path (the failed elbow run: one joint 21 deg behind while the others kept to schedule).
                while held < self.pace_hold and np.abs((q[:5] - base) - self.d.read_q()[:5]).max() > self.pace_lead:
                    self.d.send_q(plan.traj[i - 1])
                    self.commanded += 1
                    t_next += dt
                    self.sleep(max(0.0, t_next - self.clock()))
                    held += dt
                    self.paced_s += dt
                    try:
                        self.estop.check()
                    except SafetyAbort as e:
                        self.abort(str(e))
            self.d.send_q(q)
            self.commanded += 1
            t_next += dt
            self.sleep(max(0.0, t_next - self.clock()))
            qm = self.d.read_q()
            for h in self.hooks:
                h("tick", (i, q, qm))
            err = np.abs(qm[:5] - q[:5]).max()
            if err > self.track_tol:
                bad_since = bad_since or self.clock()
                if self.clock() - bad_since > self.track_time:
                    self.abort(f"tracking error {np.degrees(err):.1f} deg for {self.track_time}s "
                               f"(blocked, collision or lost torque?)")
            else:
                bad_since = None
            if i in ck:
                _, hold, label = ck[i]
                self.sleep(0.4)
                jaw = float(self.d.read_q()[5])
                ok = jaw > hold + self.grip_margin
                checks.append((label, ok, jaw))
                self.log(f"  {label}: jaw {np.degrees(jaw):.1f} deg, planned squeeze {np.degrees(hold):.1f} deg -> "
                         f"{'holding a piece' if ok else 'CLOSED ON NOTHING'}")
                if not ok:
                    self.abort(f"{label}: the jaw closed on nothing (miss). Re-seat the piece and retry.")
        return checks
