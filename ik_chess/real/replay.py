"""Stream a validated twin trajectory to a driver, one command per tick, with e-stop, timeouts, tracking-error abort
and a real-jaw check at every grasp checkpoint."""
from __future__ import annotations

import time

import numpy as np

from .safety import Deadline, EStop, Limits, SafetyAbort, command_ok, validate_trajectory


PRE_RELEASE_DEG = 0.25    # the pre-release hold ends once the arm is this close to the place pose...
PRE_RELEASE_TICKS = 30    # ...or after this many ticks (was 75: up to 1.5 s at every place, 12-05 tour: place phases 1.5-2.9 s)
PAN_ROLL = (0, 4)         # shoulder pan, wrist roll: no gravity torque, and a jaw resting on the board or a piece does not load them (trim_pan_roll)
PR_STILL = 2e-4           # rad per tick: a pan / roll command this still is holding (a vertical grasp column keeps both constant; its IK wobbles by < 1e-4)
PR_DEADBAND = np.deg2rad(0.15)   # the pan / roll trim stops integrating this close to the plan, or once the joint has moved past it, and keeps its correction:
                                 # an integral pushing a joint out of stiction overshoots, and pushing it back would hunt (stuck -> past -> stuck)
HOVER_SETTLE_DEG = 0.5   # the hover gate (hover_settle_ticks): every joint this close to the plan before the column descent starts
GRASP_CHECK_S = 0.25      # the jaw's settle before the grasp check reads it (was 0.4 s)


class Replayer:
    def __init__(self, driver, lim: Limits, tcp_of, estop: EStop | None = None, time_scale=1.0, track_tol=np.deg2rad(10),
                 track_time=0.6, segment_timeout=90.0, grip_margin=0.025, hooks=(), sleep=time.sleep, clock=time.monotonic,
                 log=print, control_hz=0.0, points_of=None, pace_mm=3.0, pace_floor_mm=1.0, pace_min_rate=0.1, pace_giveup=3.0, cross_track_mm=10.0, preflight=None, comp=None, hold_correction=0.0, hold_gain=0.05, hold_load_margin=15.0, hold_down_cap=0.003, load_of=None, grip_squeeze=None, grip_contact_max=None, grasp_trim=False, grip_stall_ticks=0, preclose_hook=None, place_trim=False, place_down_cap=0.006, expected_lag=None, stall_guard_mm=0.0, stall_t=1.0, near_floor_mm=0.0, drift_warn_mm=0.0, drift_warn_s=0.5, drift_model=None):
        self.d, self.lim, self.tcp_of = driver, lim, tcp_of
        self.control_hz = float(control_hz)             # > 0: send at this fixed rate, interpolating the plan between ticks (0: one command per plan tick)
        self.points_of = points_of                    # q5 -> (K, 3) m: the TCP and the distal geoms; None (or pace_mm 0) = pacing off
        self.pace_mm, self.pace_floor_mm, self.pace_min_rate, self.pace_giveup = float(pace_mm), float(pace_floor_mm), float(pace_min_rate), float(pace_giveup)
        self.cross_track_mm = float(cross_track_mm)  # cross-track backstop: further than this off the plan (TCP or any distal geom) = hold and abort, whatever the planned clearance
        self.comp = comp                              # q6 -> q6: sag pre-compensation of the command (the plan, the tracking checks and the pacing stay in planned coordinates)
        self.grip_squeeze = grip_squeeze
        self.grip_contact_max = grip_contact_max      # rad: a 'contact' wider than the plan's hold + this is a lagging / sticking jaw, not the piece (None = no bound)
        self.grasp_trim = grasp_trim                  # the droop trim also runs at the bottom of the descent (the pre-close hold) and its correction is held through the close
        self.place_trim, self.place_down_cap = place_trim, place_down_cap   # the pre-release hold: the trim brings the arm onto the planned place pose before the jaw opens (below)
        self.preclose_hook = preclose_hook            # callable(q_meas) -> dq (5) | None: at the pre-close hold the schedule waits, the hook looks (wrist camera) and the grasp trim
                                                      # drives the arm onto plan + dq before the jaw closes (2026-12-03: the long arm's model error put the jaws beside the piece)
        self.grip_stall_ticks = int(grip_stall_ticks) # > 0: contact = the jaw STALLED (moved < 0.3 deg over this many ticks, pushed >= 1 deg the whole time); holding = stalled
                                                      # > 2 deg short of the plan's deepest close (2026-12-03, long arm: the 2-tick rule fired on repeated readings)
        self.near_floor_mm = float(near_floor_mm)      # near-piece phases (kinds other than move / park): abort when the high-passed deviation exceeds max(this, half the planned clearance there); 0 = OFF. OFF by default: on the 33 logged real runs the high-passed deviation in the near-board / jaw-active windows is 12-17 mm on every clean full run (5 mm trips them all), see scripts/nov21_replay_check.py
        self.stall_guard_mm, self.stall_t = float(stall_guard_mm), float(stall_t)      # stall guard: |high-passed joint error| (EMA time constant stall_t) mapped to mm above this = hold and abort (0 = off). Calibrated on the team's logs: clean runs <= 25 mm, the 130855 elbow stall 56 mm+
        # LOG-ONLY drift warning (#189, user decision 2026-11-23: "I prefer watching it fail rather than get killed"): when the MEASURED high-passed deviation exceeds the servo model's PREDICTED one by drift_warn_mm for drift_warn_s,
        # log it and record an event; it never holds, slows or aborts (the 40 mm stall guard and the tracking abort are the protection). drift_model: () -> servo_model.LagPredictor (tracking form). 0 = off.
        self.drift_warn_mm, self.drift_warn_s, self.drift_model = float(drift_warn_mm), float(drift_warn_s), drift_model
        self.drift_events, self.max_drift_mm = [], 0.0
        self.expected_lag = expected_lag               # () -> callable(q5) -> expected standing lag (rad) of the 5 arm joints at the PLANNED pose (servo model), or None: the pacing / cross-track reference is the EXPECTED measured pose
        self.hold_correction, self.hold_gain, self.hold_load_margin, self.hold_down_cap, self.load_of = hold_correction, hold_gain, hold_load_margin, hold_down_cap, load_of
        self.trim_log = []
        self.preflight = preflight                    # callable: raises SafetyAbort unless every servo's Status is 0 and Torque_Limit is as configured
        self.paced_s = 0.0                            # seconds of schedule delay added by pacing
        self.last_dev_mm = self.max_dev_mm = self.max_hp_mm = 0.0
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
        if self.preflight is not None:
            self.preflight()
        self.estop.arm()
        try:
            return self._stream(plan)
        finally:
            self.estop.disarm()

    def _trim(self, q, q_send, prev_q, qm, corr, kinds, i, err_hist, phase=None, target_off=None, place_mode=None):
        """The integral droop trim (the team's, e0117c78) on top of the sag feed-forward, with contact guards. Free-space holds ONLY: the plan's segment kind must be a free move / parking (not the final descent, close, release,
        retreat or press), the gripper must not be moving. Frozen (and bled off) when the measured load exceeds the gravity-predicted load by more than the margin (contact), or when the error has stopped shrinking.
        The correction never moves the TCP more than `hold_down_cap` DOWN, and the corrected command must be inside the joint limits and the safety layer's workspace."""
        if self.hold_correction <= 0 or kinds is None:
            return q_send
        if np.any(q_send[:5] < self.lim.lo[:5]) or np.any(q_send[:5] > self.lim.hi[:5]):
            return q_send            # a plan that STARTS outside the limits and climbs back in (validate_trajectory allows it): clipping it here sent a jump to the limit at t=0 (2026-12-03, long arm, lift 15 deg below its floor)
        holding = prev_q is not None and np.abs(q[:5] - prev_q[:5]).max() < 1e-6
        jaw_still = prev_q is None or abs(q[5] - prev_q[5]) < 1e-6
        free = kinds[min(i, len(kinds) - 1)] in ("move", "park") and jaw_still
        # 2026-12-03 (long arm, table picks): at the bottom of the descent the arm stood 5-9 mm short of the planned grasp (shoulder 0.6-1.3 deg,
        # elbow 0.7-1.25 deg of steady droop at table level), so the fixed pad never reached the piece and one jaw pushed it away. With grasp_trim
        # the trim also runs in the pre-close hold (same guards: load, convergence, 3 mm downward cap) and holds its correction through the close.
        at_grasp = getattr(self, "grasp_trim", False) and phase in ("descent", "close") and kinds[min(i, len(kinds) - 1)] == "approach"
        # 2026-12-07, queen d1 (long arm, rank 1): the pan stood 1.7 deg short from the hover on (a 1.5 deg pan move never broke its stiction): 18 mm
        # sideways at 570 mm reach, along the jaw axis, so the moving jaw came down onto the piece. The pre-close hold could not fix it: the load guard
        # (the roll's own effort, then the wrist flex on the piece) froze every joint. With trim_pan_roll the pan and the roll trim through the whole
        # grasp descent, wherever their own command is still, and the lift / elbow / flex load guard does not stop them.
        pr = bool(getattr(self, "trim_pan_roll", False)) and at_grasp and qm is not None and prev_q is not None and jaw_still
        if not at_grasp:
            self._pr_state = {}                                 # per grasp: which of pan / roll is still being trimmed (the sign of its first error)
        if at_grasp and not (holding and jaw_still):
            if pr:
                self._trim_pan_roll(q, prev_q, qm, corr, target_off)
            return self._apply_corr(q_send, corr)              # the jaw is closing or the arm still moving: keep the correction, do not integrate or bleed it
        # 2026-12-03 (long arm): every place stood 4-6 mm ABOVE its plan (runs 220351, 222217, 225338: no trim runs at a place), so the piece dropped
        # that far when the jaw opened. place_mode "hold": the replayer holds the schedule at the last place tick and the trim integrates (the same
        # load / convergence guards: a piece already standing on the board freezes it; at most place_down_cap down); "keep": through the release.
        if place_mode == "keep" or (place_mode == "hold" and not (holding and jaw_still)):
            return self._apply_corr(q_send, corr, self.place_down_cap)
        at_grasp = at_grasp or place_mode == "hold"
        free = free or (at_grasp and holding and jaw_still)
        frozen = not free
        if holding and qm is not None and free:
            e = q[:5] - qm[:5] + (target_off if (at_grasp and target_off is not None) else 0.0)
            err_hist.append(float(np.abs(e).max()))
            win = 60 if at_grasp else getattr(self, "free_hold_window", 12)   # at the grasp a joint held by stiction moves only once the correction exceeds it (run 221645: frozen after 12 ticks, nothing moved); 12-07 b1: the same froze a free-space hold with the elbow 1.66 deg off (free_hold_window)
            stalled = False
            if len(err_hist) > win and err_hist[-1] > 0.95 * err_hist[-win - 1] and err_hist[-1] > np.deg2rad(0.3):
                # 12-07 b1 (long arm, full reach): the elbow came from 1.66 to 0.36 deg off and stalled on stiction; bleeding the correction off
                # let it slide back to 1.41 deg (~8 mm at the tip). With trim_keep_close a stall that close to the plan only stops integrating.
                if getattr(self, "trim_keep_close", False) and err_hist[-1] < max(np.deg2rad(0.5), 0.5 * err_hist[0]):   # f1: 1.63 -> 0.75 deg, then stalled
                    stalled = True
                else:
                    frozen = True                                      # not converging: something is in the way (or the model is wrong); stop pushing
            if self.load_of is not None and hasattr(self.d, "read_load"):
                allow = self.hold_load_margin + getattr(self, "trim_load_per_deg", 0.0) * np.degrees(np.abs(q[:5] - qm[:5]))   # #597: the servo's own P-term on the error it is trying to close is not contact
                over = np.abs(np.asarray(self.d.read_load(), float)[:5]) - np.abs(self.load_of(q[:5])) > allow
                if pr:
                    over[list(PAN_ROLL)] = False                   # their load is their own push on their own error, not contact
                if over.any():
                    frozen = True
            if not frozen and not stalled:
                upd = np.clip(corr[:5] + self.hold_gain * e, -self.hold_correction, self.hold_correction)
                if pr:
                    upd[list(PAN_ROLL)] = corr[list(PAN_ROLL)]    # the pan / roll go by _trim_pan_roll's rule
                corr[:5] = upd
            if pr:
                self._trim_pan_roll(q, prev_q, qm, corr, target_off)
        else:
            err_hist.clear()
        keep = corr[list(PAN_ROLL)].copy() if pr else None
        if frozen:
            corr *= 0.9
        elif not holding:
            corr *= 0.9
        if keep is not None:
            corr[list(PAN_ROLL)] = keep                            # a lift / elbow / flex guard never bleeds the pan / roll correction
        return self._apply_corr(q_send, corr, self.place_down_cap if place_mode == "hold" else None)

    def _trim_pan_roll(self, q, prev_q, qm, corr, target_off=None):
        """The integral trim on the pan and the wrist roll alone, each while its own command is still (PR_STILL), within hold_correction: until the joint
        is within PR_DEADBAND of the plan or has moved past it (its error changed sign); then that joint keeps its correction for the rest of the grasp. Only a joint
        that stands still (measured) is pushed: one still arriving gets no integral."""
        st = self.__dict__.setdefault("_pr_state", {})
        qm_prev, st["qm"] = st.get("qm"), np.asarray(qm, float).copy()
        for j in PAN_ROLL:
            if abs(q[j] - prev_q[j]) > PR_STILL or st.get(j) == 0.0:
                continue
            if qm_prev is None or abs(qm[j] - qm_prev[j]) > PR_STILL:
                continue                                        # the joint is still catching up by itself: an integral now would only make it overshoot
            e = q[j] - qm[j] + (float(target_off[j]) if target_off is not None else 0.0)
            s0 = st.setdefault(j, float(np.sign(e)) if abs(e) > PR_DEADBAND else 0.0)
            if s0 == 0.0 or np.sign(e) != s0 or abs(e) <= PR_DEADBAND:
                st[j] = 0.0
                continue
            corr[j] = float(np.clip(corr[j] + self.hold_gain * e, -self.hold_correction, self.hold_correction))

    def _apply_corr(self, q_send, corr, cap=None):
        out = np.clip(q_send + corr, self.lim.lo, self.lim.hi)
        # at most hold_down_cap (a place: place_down_cap) of DOWNWARD tip motion from the trim
        cap = self.hold_down_cap if cap is None else cap
        dz = float(self.tcp_of(out[:5])[2] - self.tcp_of(q_send[:5])[2])
        if dz < -cap:
            corr *= cap / -dz
            out = np.clip(q_send + corr, self.lim.lo, self.lim.hi)
        if np.abs(corr[:5]).max() > 0 and not command_ok(out, self.lim, self.tcp_of):
            corr[:] = 0.0                                              # the safety layer refuses the trimmed command: no trim
            out = q_send
        return out

    def _clear_mm(self, plan, s):
        c = getattr(plan, "clear_m", None)
        if c is None:
            return 0.0
        i = int(s)
        w = np.asarray(c)[max(0, i - 10):i + 11]
        w = w[np.isfinite(w)]
        return 1000.0 * float(w.min()) if len(w) else 0.0

    def _bound_mm(self, plan, s):
        """Allowed deviation (mm) off the planned configuration at schedule time s: min(pace_mm, half the PLANNED clearance there), never below pace_floor_mm
        (a grasp is planned at ~0 clearance to the piece it takes; the floor keeps the pacing from stalling the arm there)."""
        c = getattr(plan, "clear_m", None)
        if c is None:
            return self.pace_mm
        i = int(s)
        w = c[max(0, i - 10):i + 11]                  # the tightest planned clearance within +-0.2 s of this point of the schedule
        w = w[np.isfinite(w)]
        if not len(w):
            return self.pace_mm
        return float(max(self.pace_floor_mm, min(self.pace_mm, 0.5 * 1000.0 * w.min())))

    def _stream(self, plan):
        dl = Deadline(self.seg_timeout / max(self.scale, 1e-3) if self.scale < 1 else self.seg_timeout, plan.name)
        dt = plan.dt / self.scale                     # wall time per plan tick
        adv = 1.0                                     # plan ticks per loop iteration
        if self.control_hz > 0:                       # fixed command rate: at x0.2 the plan's 20 ms ticks last 100 ms, i.e. 10 Hz steps; interpolate instead
            adv = min(1.0, (1.0 / self.control_hz) / dt)
            dt *= adv
        ck = {c[0]: c for c in plan.checkpoints}
        checks = []
        t_next, bad_since = self.clock(), None
        traj = np.asarray(plan.traj, float)
        n = len(traj)
        pace = self.points_of is not None and (self.pace_mm > 0 or self.stall_guard_mm > 0 or (self.drift_warn_mm > 0 and self.drift_model is not None))
        base = (traj[0][:5] - self.d.read_q()[:5]) if pace else None     # the standing offset of each joint (gravity against P control) at rest: not lag
        s, rate, at_min = 0.0, 1.0, 0.0
        pending = sorted(ck)
        from .phases import plan_phases
        phases = plan_phases(plan, lambda q5: float(self.tcp_of(q5)[2]))             # phase tag of every tick, written into the log on every tick (no flag)
        corr, prev_q, qm = np.zeros(6), None, None
        # the pre-release holds: the last 'place' tick before each 'release' (the jaw opens) of a near-piece carry
        kinds_ = getattr(plan, "kinds", None)
        rel_ticks = [k for k in range(n - 1) if phases[k] == "place" and phases[k + 1] == "release" and kinds_ is not None and len(kinds_) == n
                     and kinds_[k] == "carry"] if self.place_trim else []
        rel_state, rel_hold = 0, 0                       # 0 before the hold, 1 holding, 2 released (keep the correction until the retreat)
        ema = None
        lagp = None if self.expected_lag is None else self.expected_lag()
        dlp = None if (self.drift_warn_mm <= 0 or self.drift_model is None) else self.drift_model()
        ema_p, lag0, drift_run, drift_on = None, None, 0.0, False
        jaw_cap, jaw_hist, contact, close_from = None, [], None, None
        rel_off, releasing = 0.0, False                  # 2026-12-03: the real jaw met the queen 11.9 deg wider than the plan's hold: the release opens that much wider
        rejected = False
        jaw_win, min_close, g_close_from, min_meas = [], None, None, None   # stall mode: last (command, measured); the plan's deepest command; where the close began; the tightest jaw
        vis_dq, vis_state, vis_ticks = np.zeros(5), 0, 0   # pre-close look: 0 idle, 1 settling, 2 settling onto the correction, 3 done (this grasp)
        hov_ticks = [] if kinds_ is None or len(kinds_) != n or int(getattr(self, "hover_settle_ticks", 0)) <= 0 else \
            [k for k in range(n - 1) if kinds_[k] == "move" and kinds_[k + 1] == "approach"]   # #597: the last tick before each column descent
        hv_n, hv_best, hv_best_t = 0, None, 0
        pc_state, pc_ticks, pc_best, pc_best_t = 0, 0, None, 0   # the camera-less pre-close settle (preclose_settle_ticks): 0 idle, 1 settling, 2 done (this grasp)
        kinds = getattr(plan, "kinds", None)
        # 2026-12-03 (long arm, first table pick): the jaw narrowing to the approach opening at the HOVER stalled 2.5 deg short (P 16 + friction) and was
        # taken for contact: the jaw was held there through the whole pick and the grasp check passed on an empty jaw. With segment kinds the contact
        # test (and where the close is measured from) runs only at the grasp: the descent / close phases.
        grasp_gate = kinds is not None and len(kinds) == n
        err_hist = []
        while True:
            try:
                self.estop.check()
                dl.check()
            except SafetyAbort as e:
                self.abort(str(e))
            i = int(s)
            q = traj[i] if i >= n - 1 else traj[i] + (s - i) * (traj[i + 1] - traj[i])
            q_send = q if self.comp is None else self.comp(q)        # the sag feed-forward: part of the plan, validated with it
            place_mode, rel_wait = None, False
            if rel_ticks or rel_state:
                ph_i = phases[min(i, len(phases) - 1)]
                if rel_state == 0 and s == float(rel_ticks[0]):
                    rel_state, rel_hold = 1, 0
                if rel_state == 1:
                    rel_hold += 1
                    err_ = float(np.abs(q[:5] - qm[:5]).max()) if qm is not None else 1.0
                    if rel_hold > 2 and (err_ < np.radians(PRE_RELEASE_DEG) or rel_hold > PRE_RELEASE_TICKS):
                        self.trim_log.append({"tick": i, "event": "pre_release", "hold_ticks": rel_hold, "err_deg": round(float(np.degrees(err_)), 2),
                                              "corr_deg": [round(float(v), 2) for v in np.degrees(corr[:5])]})
                        rel_state = 2
                        rel_ticks.pop(0)
                    else:
                        place_mode, rel_wait = "hold", True
                if rel_state == 2:
                    if ph_i == "retreat" or ph_i in ("transit", "approach"):
                        rel_state = 0
                    else:
                        place_mode = "keep"
            q_send = self._trim(q, q_send, prev_q, qm, corr, kinds, i, err_hist, phases[min(i, len(phases) - 1)], vis_dq, place_mode)
            at_grasp = (not grasp_gate) or phases[min(i, len(phases) - 1)] in ("descent", "close")
            hold_sched = rel_wait
            if hov_ticks and s == float(hov_ticks[0]) and qm is not None:
                # #597: the column descent starts only once the arm stands at the hover on the PLAN (12-08 e7e5: the elbow came to the hover
                # up to 20 deg behind and the descent ran along an arm-lagged path the clearance check never saw). Measured state, not a constant:
                # until every joint is within HOVER_SETTLE_DEG, or 60 ticks without improvement, or hover_settle_ticks; then it goes on and logs it.
                hv_n += 1
                err_ = float(np.abs(q[:5] - qm[:5]).max())
                if hv_best is None or err_ < hv_best - np.radians(0.02):
                    hv_best, hv_best_t = err_, hv_n
                done_ = err_ < np.radians(HOVER_SETTLE_DEG)
                if done_ or hv_n - hv_best_t > 60 or hv_n > int(self.hover_settle_ticks):
                    ev_ = {"tick": i, "event": "hover_gate", "hold_ticks": hv_n, "err_deg": round(float(np.degrees(err_)), 2), "settled": bool(done_)}
                    self.trim_log.append(ev_)
                    if not done_:
                        self.log(f"  hover gate: going on with the arm {np.degrees(err_):.2f} deg off the plan after {hv_n} ticks (log only)")
                    hov_ticks.pop(0)
                    hv_n, hv_best, hv_best_t = 0, None, 0
                else:
                    hold_sched = True
            if self.preclose_hook is not None and grasp_gate and qm is not None and prev_q is not None:
                if not at_grasp:
                    vis_state, vis_ticks = 0, 0
                    vis_dq[:] = 0.0
                elif (phases[min(i, len(phases) - 1)] == "descent" and vis_state < 3 and kinds[min(i, len(kinds) - 1)] == "approach"
                      and np.abs(q[:5] - prev_q[:5]).max() < 1e-6 and abs(q[5] - prev_q[5]) < 1e-6 and jaw_cap is None):
                    hold_sched = True                                   # the schedule waits here: the look and the correction take what they take
                    vis_ticks += 1
                    err_ = float(np.abs(q[:5] + vis_dq - qm[:5]).max())
                    if vis_state == 0:
                        vis_state, vis_ticks = 1, 0
                    elif vis_state == 1 and (err_ < np.radians(0.3) or vis_ticks > 60):
                        try:
                            d_ = self.preclose_hook(np.array(qm, float))
                        except Exception as ex_:                        # noqa: BLE001  (a failed look never stops the grasp: it goes on uncorrected)
                            self.log(f"  pre-close look failed: {type(ex_).__name__}: {ex_}")
                            d_ = None
                        if d_ is not None:
                            vis_dq[:] = np.asarray(d_, float)[:5]
                        vis_state, vis_ticks = 2, 0
                    elif vis_state == 2 and (err_ < np.radians(0.3) or vis_ticks > 90 or not vis_dq.any()):
                        vis_state = 3
            pcs = int(getattr(self, "preclose_settle_ticks", 0))
            if pcs > 0 and self.preclose_hook is None and grasp_gate and qm is not None and prev_q is not None:
                ph_ = phases[min(i, len(phases) - 1)]
                if not at_grasp:
                    pc_state, pc_ticks = 0, 0
                elif (ph_ == "descent" and pc_state < 2 and kinds[min(i, len(kinds) - 1)] == "approach"
                      and np.abs(q[:5] - prev_q[:5]).max() < 1e-6 and abs(q[5] - prev_q[5]) < 1e-6 and jaw_cap is None):
                    # 2026-12-07, knight b1c3 (long arm, full reach): the plan's own pre-close hold ended with the elbow still 0.87 deg off (the trim had
                    # not broken its stiction yet) and the jaw closed ~10 mm low, onto the board. Without a camera look the schedule waits here for the
                    # trim as well: until the arm is within 0.3 deg, or has stopped improving for 60 ticks, or after preclose_settle_ticks.
                    hold_sched = True
                    err_ = float(np.abs(q[:5] - qm[:5]).max())
                    if pc_state == 0:
                        pc_state, pc_ticks, pc_best, pc_best_t = 1, 0, err_, 0
                    pc_ticks += 1
                    if err_ < pc_best - np.radians(0.02):
                        pc_best, pc_best_t = err_, pc_ticks
                    if err_ < np.radians(0.3) or pc_ticks - pc_best_t > 60 or pc_ticks > pcs:
                        self.trim_log.append({"tick": i, "event": "pre_close", "hold_ticks": pc_ticks, "err_deg": round(float(np.degrees(err_)), 2),
                                              "corr_deg": [round(float(v), 2) for v in np.degrees(corr[:5])]})
                        pc_state, hold_sched = 2, rel_wait
            if qm is not None and prev_q is not None:
                if not at_grasp and jaw_cap is None:
                    close_from = None                                # a jaw that narrows away from the grasp is not closing on a piece
                elif q[5] < prev_q[5] - 1e-6 and close_from is None:
                    close_from = float(qm[5])                        # where the jaw was when the plan began to close
                elif q[5] > prev_q[5] + 1e-6 and jaw_cap is None:
                    close_from = None                                # the plan opens the jaw again
            if self.grip_stall_ticks > 0 and self.grip_squeeze is not None and qm is not None:
                jaw_win = (jaw_win + [(float(q[5]), float(qm[5]))])[-(self.grip_stall_ticks + 1):]
                # the grasp's own bookkeeping, kept through the plan's relax from its deep close back to the hold (that relax reset close_from
                # and the check compared the jaw with the hold angle: two 'misses' with the rook between the pads, 2026-12-03)
                if at_grasp:
                    if prev_q is not None and q[5] < prev_q[5] - 1e-6 and g_close_from is None:
                        g_close_from = float(qm[5])
                    if g_close_from is not None:
                        min_close = float(q[5]) if min_close is None else min(min_close, float(q[5]))
                        min_meas = float(qm[5]) if min_meas is None else min(min_meas, float(qm[5]))
                elif jaw_cap is None:
                    min_close, g_close_from, min_meas = None, None, None
                if jaw_cap is None and at_grasp and close_from is not None and len(jaw_win) == self.grip_stall_ticks + 1 \
                        and close_from - float(qm[5]) >= np.radians(1.5):
                    moved = jaw_win[-1][1] - jaw_win[0][1]
                    pushed = all(c < m - np.radians(1.0) for c, m in jaw_win) and jaw_win[-1][0] < jaw_win[-1][1] - np.radians(1.5)
                    nxt = [k_ for k_ in sorted(ck) if k_ >= i]
                    hold_plan = float(ck[nxt[0]][1]) if nxt else None
                    if moved > -np.radians(0.3) and pushed and hold_plan is not None and float(qm[5]) > hold_plan + np.radians(6.0):
                        # 2026-12-03: stalls 17-23 deg wider than the twin's pinch were a jaw resting on a base flange, a crown or a neighbour (the
                        # real pinches read 1.5-4 deg wider): not contact; the jaw keeps closing, and if it stays blocked the check calls a miss
                        if not rejected:
                            self.log(f"  jaw stopped at {np.degrees(qm[5]):.1f} deg, {np.degrees(qm[5] - hold_plan):.1f} wider than the twin's pinch: not the piece")
                            rejected = True
                    elif moved > -np.radians(0.3) and pushed:
                        contact = float(qm[5])
                        jaw_cap = contact - self.grip_squeeze
                        rel_off = float(np.clip(contact - hold_plan, 0.0, np.radians(15.0))) if hold_plan is not None else 0.0
                        self.log(f"  jaw stalled on the piece at {np.degrees(contact):.1f} deg: holding it at {np.degrees(jaw_cap):.1f} deg "
                                 f"(plan: {np.degrees(q[5]):.1f} and closing{'' if hold_plan is None else f'; twin hold {np.degrees(hold_plan):.1f}'})")
                elif jaw_cap is not None and ((grasp_gate and phases[min(i, len(phases) - 1)] == "release") or q[5] > contact + np.radians(2.5)):
                    jaw_cap = None
                    releasing = True
                if releasing:
                    ph_ = phases[min(i, len(phases) - 1)]
                    if q[5] < prev_q[5] - 1e-6 or (grasp_gate and ph_ in ("transit", "approach", "descent", "close")):
                        releasing, rel_off = False, 0.0
                    elif rel_off > 0.0:
                        q_send = np.array(q_send, float)
                        q_send[5] = max(float(q_send[5]), float(q[5]) + rel_off)
                if jaw_cap is not None:
                    q_send = np.array(q_send, float)
                    q_send[5] = jaw_cap
            elif self.grip_squeeze is not None and qm is not None:
                jaw_hist = (jaw_hist + [(float(q[5]), float(qm[5]))])[-3:]
                # only after the jaw has really moved (>= 1.5 deg): 15:36 the servo's start-up lag at the open jaw
                # (5.8 deg) looked like contact and the jaw was held open
                moved = close_from is not None and close_from - float(qm[5]) >= np.radians(1.5)
                if jaw_cap is None and moved and len(jaw_hist) == 3 and at_grasp:
                    dc = [jaw_hist[k + 1][0] - jaw_hist[k][0] for k in range(2)]     # commanded jaw steps
                    dm = [jaw_hist[k + 1][1] - jaw_hist[k][1] for k in range(2)]     # measured jaw steps
                    # contact: the plan is closing but the jaw follows at < 40 % of the commanded speed for 2 ticks
                    # (15:32: it met the queen at -1.4 deg and then crept 0.2 deg/tick as the pads compressed, so a
                    # "jaw is still" test never fired)
                    nxt = [k_ for k_ in sorted(ck) if k_ >= i]
                    hold_plan = float(ck[nxt[0]][1]) if nxt else None
                    gap_min = np.radians(0.5) if self.grip_contact_max is None else np.radians(1.0)
                    if all(c < -np.radians(0.05) and m > 0.4 * c for c, m in zip(dc, dm)) and q[5] < qm[5] - gap_min \
                            and self.grip_contact_max is not None and hold_plan is not None and jaw_hist[0][1] > hold_plan + self.grip_contact_max:
                        # 2026-12-03 (long arm, 60 Hz): every 'contact' of the first four table picks was 9-15 deg wider than the planned hold (the jaw
                        # lagging 0.7 deg and a repeated reading for 2 ticks, a neighbour's head); capped there it never closed on the piece and the
                        # check called it holding. Far from the planned hold: not the piece; the jaw keeps closing (onto the piece, or to a miss).
                        if not rejected:
                            self.log(f"  jaw slowed at {np.degrees(jaw_hist[0][1]):.1f} deg, {np.degrees(jaw_hist[0][1] - hold_plan):.1f} deg wider than the planned "
                                     f"hold: not taken for contact, closing on")
                            rejected = True
                    elif all(c < -np.radians(0.05) and m > 0.4 * c for c, m in zip(dc, dm)) \
                            and q[5] < qm[5] - gap_min:
                        contact = jaw_hist[0][1]
                        jaw_cap = contact - self.grip_squeeze
                        if self.grip_contact_max is not None and hold_plan is not None:
                            # never stop the jaw short of the twin's pinch: run 222217's 'contact' (-1.3 deg, a reading repeated for 2 ticks) capped the
                            # jaw at -4.3; the bishop is pinched near -4.7 (twin -5.1): the jaw stopped beside it and the lift left it on the table
                            jaw_cap = min(jaw_cap, hold_plan - np.radians(1.0))
                        # the plan's release opens its jaw a planned amount past ITS hold angle; the real jaw holds the piece wider (run 215327: the queen
                        # at 6.1 deg, planned -5.2, release planned 5.8: it never opened and carried the queen home). Open as far past the REAL contact.
                        rel_off = float(np.clip(contact - hold_plan, 0.0, np.radians(15.0))) if hold_plan is not None else 0.0
                        self.log(f"  jaw met the piece at {np.degrees(contact):.1f} deg: holding it at "
                                 f"{np.degrees(jaw_cap):.1f} deg (plan: {np.degrees(q[5]):.1f} and closing"
                                 + (f"; planned hold {np.degrees(hold_plan):.1f} deg: the release opens {np.degrees(rel_off):.1f} deg wider)" if hold_plan is not None else ")"))
                elif jaw_cap is not None and ((grasp_gate and phases[min(i, len(phases) - 1)] == "release") or q[5] > contact + np.radians(2.5)):
                    jaw_cap = None                                   # the plan opens the jaw: release
                    releasing = True
                if releasing:
                    ph_ = phases[min(i, len(phases) - 1)]
                    if q[5] < prev_q[5] - 1e-6 or (grasp_gate and ph_ in ("transit", "approach", "descent", "close")):
                        releasing, rel_off = False, 0.0              # the plan closes the jaw again / moves on: its own commands
                    elif rel_off > 0.0:
                        q_send = np.array(q_send, float)
                        q_send[5] = max(float(q_send[5]), float(q[5]) + rel_off)
                if jaw_cap is not None:                              # hold the piece gently, tighter or looser than plan
                    q_send = np.array(q_send, float)
                    q_send[5] = jaw_cap
            prev_q = q
            self.d.send_q(q_send)
            self.commanded += 1
            t_next += dt
            self.sleep(max(0.0, t_next - self.clock()))
            if self.clock() - t_next > dt:                # behind the schedule (a blocking check, a slow bus): resync, never burst through the backlog
                t_next = self.clock()
            qm = self.d.read_q()
            for h in self.hooks:
                h("tick", (i, q, qm, phases[min(i, len(phases) - 1)], q_send))
            err = np.abs(qm[:5] - q[:5]).max()
            if err > self.track_tol:
                bad_since = bad_since or self.clock()
                if self.clock() - bad_since > self.track_time:
                    self.abort(f"tracking error {np.degrees(err):.1f} deg for {self.track_time}s "
                               f"(blocked, collision or lost torque?)")
            else:
                bad_since = None
            if pending and s >= pending[0]:
                _, hold, label = ck[pending.pop(0)]
                self.sleep(GRASP_CHECK_S)
                jaw = float(self.d.read_q()[5])
                # holding = the jaw stopped MORE THAN 2 deg SHORT of the closing command. Real data (game 1, 2026-11-21): every miss ended at -9.25 deg with the command at -9.74; every hold ended between -1.9 and -4.9. The older
                # midpoint-between-stall-and-command rule called a round knight a miss, and the twin's own stall angle is no reference (the real jaw held the queen 0.8 deg PAST it, pads and percent gripper mapping).
                thr = float(q[5]) + np.radians(2.0)
                # ...and never "holding" a jaw that barely closed: it must have closed >= 2 deg from where it was when the plan began to close (15:36: a false contact held it at 4.8 deg)
                ok = bool(jaw > thr and (close_from is None or close_from - jaw >= np.radians(2.0)))
                if self.grip_stall_ticks > 0:
                    # stall mode: the jaw stopped well short of the plan's deepest close command (an empty jaw follows it to ~1 deg) and not far wider
                    # than the twin's pinch (a jaw resting on a flange or a neighbour). Whether the stall detector fired is not required: on run
                    # 2343xx the rook stopped the jaw at -4.9 (twin -4.4) while the plan was already relaxing its command, so no 'stall' was seen
                    # judged at the jaw's TIGHTEST point of this close: after the plan relaxes to its hold an empty jaw follows it back up and looks
                    # like a pinch there; at the deepest command it had followed the plan down, a piece had stopped it
                    deep = min_close if min_close is not None else float(q[5])
                    tight = min_meas if min_meas is not None else jaw
                    ok = bool(tight > deep + np.radians(2.0) and (g_close_from is None or g_close_from - tight >= np.radians(2.0))
                              and (hold is None or tight <= float(hold) + np.radians(6.0)))
                if self.grip_contact_max is not None and jaw_cap is not None and contact is not None:
                    # 2026-12-03 (long arm): the jaw is commanded to its cap (at least 1 deg past the twin's pinch): an empty jaw runs up to it, a piece
                    # stops it short. Holding = stopped >= 0.8 deg short of the cap after closing >= 2 deg (the 2-deg-past-the-plan rule called the
                    # bishop of run 221930, held at -4.0 with the twin at -5.1, a miss; the old cap at the first touch let an empty jaw look held)
                    ok = bool(jaw > jaw_cap + np.radians(0.8) and (close_from is None or close_from - jaw >= np.radians(2.0)))
                checks.append((label, ok, jaw))
                self.log(f"  {label}: jaw {np.degrees(jaw):.1f} deg, planned squeeze {np.degrees(hold):.1f} deg -> "
                         f"{'holding a piece' if ok else 'CLOSED ON NOTHING'}")
                if not ok:
                    self.abort(f"{label}: the jaw closed on nothing (miss). Re-seat the piece and retry.")
                t_next = self.clock()     # 2026-12-05: the 0.4 s grasp check left the clock behind; the backlog was then streamed at the bus rate
                                          # (~4 ms a tick): the fast mover's lift went out at 2-4x speed, 4-7 deg of lag, a 42 mm stall abort
            if s >= n - 1 and not pace:
                break
            target = 1.0
            if pace:
                # continuous time-scaling: the deviation (mm) of the TCP and every distal geom off the planned configuration AT THIS SCHEDULE TIME (standing offset removed), against
                # min(pace_mm, half the planned clearance here). Over the bound, the schedule slows in proportion (rate = bound / deviation), so every joint slows together and the arm
                # stays on the collision-checked path; the commanded stream is still the planned path, only later. The tracking abort above stays the backstop.
                ref = q[:5] - base if self.expected_lag is None else q[:5] - (0.0 if lagp is None else lagp.lag(q[:5]) * (0.0 if self.comp is not None else 1.0))      # compensated command: the plan IS the expected measured pose; otherwise plan minus the model's lag
                dev = 1000.0 * float(np.linalg.norm(self.points_of(qm[:5]) - self.points_of(ref), axis=1).max())
                bound = self._bound_mm(plan, s)
                if self.cross_track_mm > 0 and dev > self.cross_track_mm:
                    self.abort(f"cross-track: {dev:.1f} mm off the planned configuration (limit {self.cross_track_mm:.0f} mm, pacing bound {bound:.1f} mm): the arm is off the collision-checked path")
                dev_eff = dev + 3.0 * max(0.0, dev - self.last_dev_mm)         # look 3 ticks ahead along the growth of the deviation: a lagging joint keeps falling behind for a few ticks after the rate drops
                if self.pace_mm > 0 and dev_eff > bound:
                    target = max(self.pace_min_rate, (bound / dev_eff) ** 2)       # quadratic: twice the bound runs the schedule at a quarter rate
                if self.stall_guard_mm > 0 or dlp is not None:
                    e_ = qm[:5] - ref
                    a_ = dt / (self.stall_t + dt)
                    ema = e_.copy() if ema is None else ema + a_ * (e_ - ema)
                    hp_mm = 1000.0 * float(np.linalg.norm(self.points_of(ref + (e_ - ema)) - self.points_of(ref), axis=1).max())
                    self.max_hp_mm = max(self.max_hp_mm, hp_mm)
                    if dlp is not None:                          # log-only drift warning: measured minus the model-predicted high-passed deviation, sustained
                        dlp.dt = dt
                        lag_ = dlp.lag(q[:5])
                        lag0 = lag_.copy() if lag0 is None else lag0
                        ref_p = q[:5] - lag0
                        e_p = (q[:5] - lag_) - ref_p
                        ema_p = e_p.copy() if ema_p is None else ema_p + a_ * (e_p - ema_p)
                        hp_p = 1000.0 * float(np.linalg.norm(self.points_of(ref_p + (e_p - ema_p)) - self.points_of(ref_p), axis=1).max())
                        drift = hp_mm - hp_p
                        self.max_drift_mm = max(self.max_drift_mm, drift)
                        drift_run = drift_run + dt if drift > self.drift_warn_mm else 0.0
                        if drift_run == 0.0:
                            drift_on = False
                        elif drift_run >= self.drift_warn_s and not drift_on:
                            drift_on = True
                            ev = dict(plan=plan.name, tick=int(i), drift_mm=round(drift, 1), measured_hp_mm=round(hp_mm, 1), predicted_hp_mm=round(hp_p, 1), limit_mm=self.drift_warn_mm, window_s=self.drift_warn_s)
                            self.drift_events.append(ev)
                            self.log(f"  WARNING (log only, nothing stopped): the arm is {drift:.1f} mm further off than the servo model predicts (measured {hp_mm:.1f} mm, predicted {hp_p:.1f} mm; {self.drift_warn_mm:g} mm for {self.drift_warn_s:g} s)")
                            for h in self.hooks:
                                h("drift_warn", ev)
                if self.stall_guard_mm > 0:
                    near = kinds is not None and kinds[min(i, len(kinds) - 1)] not in ("move", "park")
                    lim_mm = self.stall_guard_mm
                    if near and self.near_floor_mm > 0:         # tighter near pieces (only when enabled): a real block during a descent or release must not be pushed through for 40 mm of command
                        lim_mm = min(lim_mm, max(self.near_floor_mm, 0.5 * self._clear_mm(plan, s)))
                    self.last_hp_limit_mm = lim_mm
                    if hp_mm > lim_mm:
                        self.abort(f"stall: the arm is {hp_mm:.0f} mm off its expected pose beyond the slow droop (limit {lim_mm:.0f} mm{' near a piece' if near else ''}): a joint is not following (blocked, protection, overload)")
                self.last_dev_mm, self.max_dev_mm = dev, max(self.max_dev_mm, dev)
                rate = min(target, rate + 0.1)          # slow at once, recover gradually
                if rate < 1.0:
                    self.paced_s += dt * (1.0 - rate)
                at_min = at_min + dt if (self.pace_mm > 0 and dev > bound and (rate <= self.pace_min_rate + 1e-9 or s >= n - 1)) else 0.0
                if s >= n - 1 and (self.pace_mm <= 0 or dev <= bound):
                    break                          # the plan is over AND the arm has arrived (within the bound) at its end: the next step starts from the planned pose
                if at_min > self.pace_giveup:
                    self.abort(f"the arm does not follow even at {self.pace_min_rate:.0%} speed: {dev:.1f} mm off the plan for {at_min:.1f} s (bound {bound:.1f} mm)")
            nxt = s if hold_sched else s + rate * adv
            for c_ in pending[:1]:
                nxt = min(nxt, float(c_))         # land exactly on a grasp checkpoint
            if hov_ticks:
                nxt = min(nxt, float(hov_ticks[0]))      # land exactly on the tick before the column
            if rel_ticks and rel_state == 0:
                nxt = min(nxt, float(rel_ticks[0]))   # and exactly on the pre-release tick (the jaw must not begin to open in a fractional step)
            s = min(nxt, n - 1.0)
        return checks
