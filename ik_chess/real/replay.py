"""Stream a validated twin trajectory to a driver, one command per tick, with e-stop, timeouts, tracking-error abort
and a real-jaw check at every grasp checkpoint."""
from __future__ import annotations

import time

import numpy as np

from .safety import Deadline, EStop, Limits, SafetyAbort, validate_trajectory


class Replayer:
    def __init__(self, driver, lim: Limits, tcp_of, estop: EStop | None = None, time_scale=1.0, track_tol=np.deg2rad(10),
                 track_time=0.6, segment_timeout=90.0, grip_margin=0.025, hooks=(), sleep=time.sleep, clock=time.monotonic,
                 log=print, hold_correction=0.0, hold_gain=0.05):
        self.d, self.lim, self.tcp_of = driver, lim, tcp_of
        self.estop = estop or EStop(use_keyboard=False, use_signal=False)
        self.scale, self.track_tol, self.track_time = time_scale, track_tol, track_time
        self.seg_timeout, self.grip_margin = segment_timeout, grip_margin
        self.hooks, self.sleep, self.clock, self.log = list(hooks), sleep, clock, log
        self.commanded = 0
        # droop correction while the plan HOLDS a pose: the servos (P=16) settle short under gravity, 2.3-2.4 deg on the
        # elbow / shoulder at full reach (2026-11-21 hover check: TCP 13 mm low and short at a1 and g2). During a hold the
        # arm command gets an integral term (gain per tick, at most `hold_correction` rad per joint) so the MEASURED pose
        # reaches the planned, validated one; when the plan moves again the term fades out (x0.9 per tick).
        self.hold_correction, self.hold_gain = hold_correction, hold_gain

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
        corr, prev, qm = np.zeros(6), None, None
        for i, q in enumerate(plan.traj):
            try:
                self.estop.check()
                dl.check()
            except SafetyAbort as e:
                self.abort(str(e))
            q_send = q
            if self.hold_correction > 0:
                holding = prev is not None and np.abs(q[:5] - prev[:5]).max() < 1e-6
                if holding and qm is not None:
                    corr[:5] = np.clip(corr[:5] + self.hold_gain * (q[:5] - qm[:5]), -self.hold_correction, self.hold_correction)
                elif not holding:
                    corr *= 0.9
                q_send = np.clip(q + corr, self.lim.lo, self.lim.hi)
            prev = q
            self.d.send_q(q_send)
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
