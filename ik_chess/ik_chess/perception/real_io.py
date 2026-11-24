"""Real-rig adapter of the capture loop (capture.capture_board's `io`), on top of the runner's own Session.

Everything the arm does goes through `Session.execute(plan)`: the twin plans, the safety layer validates the WHOLE plan, the replayer streams it with its guards (limits, tracking,
pacing, e-stop). In a DRY Session nothing is connected and `execute` only advances the pretend pose, and the adapter additionally runs the same retime + validate_trajectory the other
dry-run verbs run.

No simulator truth in any decision path:
  * the twin is planned in the STASHED state (`_begin(..., stash=True)`: every piece bodies parked far away), so it never believes a position; unknown pieces are covered by
    transit.TransitPlanner's worst-case king-height cylinder on every square plus the housing explicit distances;
  * poses come from the measured joints (Session.q_now) through twin FK and the hand-eye mount, never from a simulated state;
  * frames are the cameras' RAW frames (`latest(raw=True)`: the reader undistorts itself with calib/camera_intrinsics_<camera>.json).
Real motion needs `allow_motion=True` AND a non-DRY Session; both are the caller's explicit act (the CLI's --real needs --i-am-at-the-robot). This repo's tests only ever use DRY sessions
or stubs."""
from __future__ import annotations

import time

import chess
import numpy as np

from .rig import Rig
from .transit import TransitPlanner
from .wrist_library import cam_pose_real


class RealIOError(RuntimeError):
    pass


class LegBlocked(RealIOError):
    pass


class RealCaptureIO:
    FIXED = ("overhead", "diagonal")

    def __init__(self, session, rig: Rig, allow_motion=False, dwell_s=0.7, sleep=time.sleep, tp: TransitPlanner | None = None):
        if session.mode != "dry-run" and not allow_motion:
            raise RealIOError("real motion not enabled: pass allow_motion=True explicitly (after the arm smoke test) with a non-DRY session")
        self.s, self.rig, self.dwell, self.sleep = session, rig, dwell_s, sleep
        self.tw = session.twin
        self.tp = tp or TransitPlanner(self.tw)
        self.dry = session.mode == "dry-run"
        self.validated = []                       # (plan name, 'OK' | reason) of every dry-run safety validation

    # -- cameras ----------------------------------------------------------------------------------------------------------------------
    _t = 0.0

    def clock(self):
        """Seconds: wall clock on the arm; in a dry run the summed duration of the validated plans plus settles (what the arm would take)."""
        return self._t if self.dry else time.monotonic()

    def fixed_T_mm(self, cam):
        return self.rig.cams[cam].cam.T_rc

    def grab_fixed(self):
        out = {}
        for name in self.FIXED:
            cam = self.s.rig.get(name)
            if cam is None:
                continue
            out[name] = cam.latest(raw=True)
        if not out:
            raise RealIOError("no fixed camera in the session's rig")
        return out

    def grab_wrist(self):
        cam = self.s.rig.get("wrist")
        if cam is None:
            raise RealIOError("no wrist camera in the session's rig")
        q = np.asarray(self.s.q_now(), float)
        rgb = cam.latest(raw=True)
        return rgb, cam_pose_real(self.tw, self.rig.mount, q[:5]), q

    def settle(self):
        if not self.dry:
            self.sleep(self.dwell)
        self._t += self.dwell

    # -- planning in the stashed twin + execution through the Session ----------------------------------------------------------------
    def _plan(self, name, fn):
        tw, mo = self.tw, self.tw.mo
        with tw._own_jaw_mu():
            q0 = np.asarray(self.s.q_now(), float)
            tw._begin(q0, chess.Board(), stash=True)
            t0 = time.time()
            fn(q0)
            return tw._finish(name, t0)

    def _run(self, plan):
        if not plan.ok:
            raise RealIOError(f"{plan.name}: {plan.why}")
        if self.dry:
            from real.safety import retime, validate_trajectory
            q = np.asarray(self.s.q_now(), float)
            r, sc = retime(plan, self.s.base_lim, self.s.scale)
            bad = validate_trajectory(r.traj, r.dt, self.s.base_lim, self.tw.tcp_of, sc, start_q=q)
            self.validated.append((plan.name, "OK" if not bad else str(bad)))
            if bad:
                raise RealIOError(f"dry run: {plan.name} fails the safety check: {bad}")
            self._t += r.duration_s
        self.s.execute(plan)
        if not self.dry:
            self._t = 0.0

    def leave_home(self):
        if not self.s.at_home():
            return

        def fn(q0):
            self.tw.mo.at_home = True
            self.tw.mo.leave_home()
            self.tw.mo.flush()
            self.tw.srv.wait(0.2)
        self._run(self._plan("capture: leave home", fn))

    def go_view(self, q):
        q = np.asarray(q, float)[:5]

        def fn(q0):
            path = self.tp.leg(q0[:5], q)
            if path is None:
                raise LegBlocked("no collision-checked leg to this wrist view from here (re-plan the coverage set)")
            self.tw.mo._go(path)
        self._run(self._plan("capture: wrist view", fn))

    def go_home(self):
        def fn(q0):
            self.tw.mo.go_home()
        self._run(self._plan("capture: go home", fn))
