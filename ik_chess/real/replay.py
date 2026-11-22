"""Stream a validated twin trajectory to a driver, one command per tick, with e-stop, timeouts, tracking-error abort
and a real-jaw check at every grasp checkpoint."""
from __future__ import annotations

import time

import numpy as np

from .safety import Deadline, EStop, Limits, SafetyAbort, validate_trajectory

EMPTY_STOP = np.radians(0.5)      # an empty jaw stops this far short of its closing command (4 real misses: -9.25 at -9.74)
EMPTY_TOL = np.radians(1.5)       # a jaw stopped more than STOP + TOL short of the command holds something


class Replayer:
    def __init__(self, driver, lim: Limits, tcp_of, estop: EStop | None = None, time_scale=1.0, track_tol=np.deg2rad(10),
                 track_time=0.6, segment_timeout=90.0, grip_margin=0.025, hooks=(), sleep=time.sleep, clock=time.monotonic,
                 log=print, hold_correction=0.0, hold_gain=0.05, grip_squeeze=None):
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
        # gentle grip: the plan closes the jaw towards fully shut (-9.7 deg) and then carries at the TWIN's stall angle.
        # On the real gripper that squeezed 6.4 deg past contact (15:32: the queen squirted out after 0.5 s) and then
        # carried 0.7 deg looser than the real contact. Once the closing jaw meets the piece (it falls behind the
        # command), the jaw command is held at contact - grip_squeeze for the whole carry, until the plan opens it.
        self.grip_squeeze = grip_squeeze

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
        jaw_cap, jaw_hist, contact, close_from, close_cmd = None, [], None, None, None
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
            if qm is not None and prev is not None:
                if q[5] < prev[5] - 1e-6 and close_from is None:
                    close_from = float(qm[5])                        # where the jaw was when the plan began to close
                elif q[5] > prev[5] + 1e-6 and jaw_cap is None:
                    close_from, close_cmd = None, None               # the plan opens the jaw again
                if close_from is not None:
                    close_cmd = float(q[5]) if close_cmd is None else min(close_cmd, float(q[5]))   # most-closed command
            if self.grip_squeeze is not None and qm is not None:
                jaw_hist = (jaw_hist + [(float(q[5]), float(qm[5]))])[-3:]
                # only after the jaw has really moved (>= 1.5 deg): 15:36 the servo's start-up lag at the open jaw
                # (5.8 deg) looked like contact and the jaw was held open
                moved = close_from is not None and close_from - float(qm[5]) >= np.radians(1.5)
                if jaw_cap is None and moved and len(jaw_hist) == 3:
                    dc = [jaw_hist[k + 1][0] - jaw_hist[k][0] for k in range(2)]     # commanded jaw steps
                    dm = [jaw_hist[k + 1][1] - jaw_hist[k][1] for k in range(2)]     # measured jaw steps
                    # contact: the plan is closing but the jaw follows at < 40 % of the commanded speed for 2 ticks
                    # (15:32: it met the queen at -1.4 deg and then crept 0.2 deg/tick as the pads compressed, so a
                    # "jaw is still" test never fired)
                    if all(c < -np.radians(0.05) and m > 0.4 * c for c, m in zip(dc, dm)) \
                            and q[5] < qm[5] - np.radians(0.5):
                        contact = jaw_hist[0][1]
                        jaw_cap = contact - self.grip_squeeze
                        self.log(f"  jaw met the piece at {np.degrees(contact):.1f} deg: holding it at "
                                 f"{np.degrees(jaw_cap):.1f} deg (plan: {np.degrees(q[5]):.1f} and closing)")
                elif jaw_cap is not None and q[5] > contact + np.radians(2.5):
                    jaw_cap = None                                   # the plan opens the jaw: release
                if jaw_cap is not None:                              # hold the piece gently, tighter or looser than plan
                    q_send = np.array(q_send, float)
                    q_send[5] = jaw_cap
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
                # holding = the jaw stalled clearly short of where it was told to close. The twin's stall angle `hold`
                # alone is not a reliable reference: on 2026-11-21 15:24 the real jaw held the queen at -3.1 deg, 0.8 deg
                # PAST the twin's -2.3 (pads, percent gripper mapping), and "hold + margin" called it a miss. Misses
                # closed to -9.4 (the command). Threshold: halfway between the twin's stall and the closing command.
                thr = hold + self.grip_margin
                if hold - float(q[5]) > 2 * self.grip_margin:          # the plan squeezes well past the stall
                    thr = min(thr, 0.5 * (hold + float(q[5])))
                # ...or measured against where an EMPTY jaw ends: every real miss on 2026-11-21 stopped at -9.25 deg with
                # the plan closing to -9.74 (14:18, 15:17, 16:06, 16:20), every real hold at -1.9 .. -4.9. The midpoint
                # above called the 18:48 knight a miss: gripped across its thin head (turned sideways by the earlier g6)
                # it stopped at -6.4, under the midpoint of the twin's -0.8 (a round knight) and -9.7.
                if close_cmd is not None:
                    thr = min(thr, close_cmd + EMPTY_STOP + EMPTY_TOL)
                # ...and never "holding" a jaw that barely closed: it must have closed >= 2 deg from where it was when the
                # plan began to close (15:36: a false contact held it at 4.8 deg, 1 deg from open, and that passed;
                # real grasps of the queen closed 7-9 deg)
                ok = bool(jaw > thr and (close_from is None or close_from - jaw >= np.radians(2.0)))
                checks.append((label, ok, jaw))
                self.log(f"  {label}: jaw {np.degrees(jaw):.1f} deg, planned squeeze {np.degrees(hold):.1f} deg -> "
                         f"{'holding a piece' if ok else 'CLOSED ON NOTHING'}")
                if not ok:
                    self.abort(f"{label}: the jaw closed on nothing (miss). Re-seat the piece and retry.")
        return checks
