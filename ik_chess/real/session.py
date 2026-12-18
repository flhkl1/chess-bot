"""One run: wires config + board model + twin + safety + driver + cameras + recorder, and implements the verbs
(play one move, hover test, whole game). Dependencies are injected so everything runs against mocks."""
from __future__ import annotations

import copy
from pathlib import Path
import time
from dataclasses import dataclass

import chess
import chess.engine  # noqa: F401
import numpy as np

from . import perception as P
from .replay import Replayer
from .safety import EStop, Limits, SafetyAbort, preflight, retime
from .twin import Plan, Twin

DRY, HOVER, FULL = "dry-run", "hover", "full"
SLOW_SCALE = 0.25


class PlanFailed(RuntimeError):
    pass


@dataclass
class MoveReport:
    uci: str
    mode: str
    plan: Plan | None
    executed: bool = False
    verified: bool | None = None
    note: str = ""


class Session:
    def __init__(self, cfg, board_model, mode=DRY, slow=False, driver=None, rig=None, recorder=None, estop=None,
                 input_fn=input, out=print, sleep=time.sleep, overhead_cam_model=None, wrist_mount=None, hw_limits=None, wrist_K=None, recogniser=None, board_corners_px=None):
        if mode != DRY and driver is None:
            raise ValueError("a real mode needs a driver; dry-run needs none")
        if mode == DRY and driver is not None:
            raise ValueError("dry-run must not be given a driver (it never touches hardware)")
        self.cfg, self.bm, self.mode = cfg, board_model, mode
        self.out, self.input, self.driver, self.rig, self.rec = out, input_fn, driver, rig or {}, recorder
        self.scale = min(cfg.time_scale, SLOW_SCALE) if slow else cfg.time_scale
        self.twin = Twin(cfg, board_model, hw_limits=hw_limits)
        from ik_chess.arm import HOME_Q as _H
        self.base_lim = Limits.from_config(cfg, self.twin.jlo, self.twin.jhi, keep_inside=_H)    # twin already merged the arm's range
        self.estop = estop or EStop()
        self.replayer = None
        if driver is not None:
            self.replayer = Replayer(driver, self.base_lim, self.twin.tcp_of, self.estop, self.scale,
                                     np.deg2rad(cfg.track_tol_deg), cfg.track_time_s, cfg.segment_timeout_s,
                                     cfg.grip_stall_margin_rad, log=out, sleep=sleep, control_hz=getattr(cfg, "control_hz", 0.0), points_of=self.twin.points_of, pace_mm=cfg.pace_mm, pace_floor_mm=cfg.pace_floor_mm,
                                     pace_min_rate=cfg.pace_min_rate, pace_giveup=cfg.pace_giveup_s, cross_track_mm=cfg.cross_track_mm, preflight=(lambda: preflight(driver, cfg.torque_limit_expected)),
                                     comp=((lambda q: self.twin.sag.compensate(q, self.base_lim.lo, self.base_lim.hi, cfg.sag_mode)) if cfg.sag_compensation and len(cfg.sag_gain_rad_per_nm) == 5 and any(cfg.sag_gain_rad_per_nm) else None),
                                     hold_correction=np.deg2rad(cfg.hold_correction_deg), hold_load_margin=cfg.hold_load_margin_pct, hold_down_cap=cfg.hold_down_cap_mm / 1000.0,
                                     load_of=(lambda q5: cfg.load_pct_per_nm * self.twin.sag.gravity_torque(q5)),
                                     grip_squeeze=np.deg2rad(cfg.grip_squeeze_deg), grip_contact_max=(np.deg2rad(cfg.grip_contact_max_deg) if cfg.grip_contact_max_deg > 0 else None), grasp_trim=bool(cfg.grasp_trim), place_trim=bool(getattr(cfg, 'place_trim', False)), grip_stall_ticks=int(cfg.grip_stall_ticks), stall_guard_mm=cfg.stall_guard_mm, near_floor_mm=cfg.near_piece_floor_mm,
                                     expected_lag=((lambda: __import__("real.servo_model", fromlist=["LagPredictor"]).LagPredictor(self.twin.sag.gravity_torque, 0.02, tracking=__import__("real.servo_model", fromlist=["tracking_params"]).tracking_params(cfg.servo_model))) if cfg.expect_servo_lag else None),
                                     drift_warn_mm=cfg.drift_warn_mm, drift_warn_s=cfg.drift_warn_s,
                                     drift_model=((lambda: __import__("real.servo_model", fromlist=["LagPredictor"]).LagPredictor(self.twin.sag.gravity_torque, 0.02, tracking=__import__("real.servo_model", fromlist=["tracking_params"]).tracking_params(cfg.servo_model))) if cfg.drift_warn_mm > 0 else None),
                                     hooks=([recorder.on_replay] + self._lift_hooks(recorder, cfg)) if recorder else [])
            st_ = cfg.setup or {}                # 12-07 (#542, long rig, b1/f1 at full reach): the hold trim against stiction
            self.replayer.free_hold_window = int(st_.get("free_hold_window", 12))       # free-space holds: ticks without progress before the trim freezes
            self.replayer.trim_keep_close = bool(st_.get("trim_keep_close", False))     # a stall within 0.5 deg keeps the correction (no bleed-off)
            self.replayer.preclose_settle_ticks = int(st_.get("preclose_settle_ticks", 0))   # no camera look: the schedule still waits for the trim before a close
            self.replayer.trim_pan_roll = bool(st_.get("trim_pan_roll", False))       # 12-07 queen d1: the pan and roll trim through the grasp descent (replay.Replayer._trim)
        if driver is not None and mode == FULL:
            preflight(driver, cfg.torque_limit_expected)         # the session does not start on a servo with a tripped protection
        self.out("  " + self.twin.grasp_heights_line)
        self.event("grasp_heights", **{t: round(1000 * r["height_m"], 1) for t, r in self.twin.grasp_report.items()})
        self.ready = self.twin.ready_q()
        from ik_chess.arm import HOME_Q
        self.home = HOME_Q.copy()
        self._sim_q = self.home.copy()      # the arm starts parked at the planner's HOME_Q (folded over its base)
        self.view = None
        self.views, self.cam_models = {}, {}                  # every fixed camera the move check uses (add_view): the overhead one first
        if overhead_cam_model is not None:
            self.view = P.SquareView(overhead_cam_model, board_model)
            self.views["overhead"], self.cam_models["overhead"] = self.view, overhead_cam_model
        self.mount = wrist_mount
        self._move_deadline = None
        self._sim_move_s = 0.0
        self.wrist_K = wrist_K
        self.recogniser = recogniser
        self.corners_px = board_corners_px if board_corners_px is not None else (
            P.board_corners_px(overhead_cam_model, board_model) if overhead_cam_model is not None else None)
        self.event("session", mode=mode, scale=self.scale, color=cfg.robot_color)

    # ---- plumbing --------------------------------------------------------------------------------
    def add_view(self, name, cam_model, board_model):
        """Another fixed camera for the move check (verify): its square footprints."""
        self.views[name], self.cam_models[name] = P.SquareView(cam_model, board_model), cam_model

    def _lift_hooks(self, recorder, cfg):
        """The log-only after-lift wrist check (lift_check.py): one hook, only with a wrist camera and the config switch on. Never raises."""
        try:
            cam = (self.rig or {}).get("wrist")
            if cam is None or not getattr(cfg, "lift_check", True):
                return []
            from .lift_check import LiftCheckHook
            return [LiftCheckHook(lambda: cam.latest(raw=True), recorder.event)]
        except Exception:      # noqa: BLE001
            return []

    def event(self, kind, **kw):
        if self.rec:
            self.rec.event(kind, **kw)

    def q_now(self):
        return self.driver.read_q() if self.driver is not None else self._sim_q.copy()

    def _start_move_deadline(self, what):
        """The per-move time limit (cfg.move_timeout_s). HOVER and FULL: wall clock, it protects the real arm. DRY (#310): SIMULATED time, the seconds the move's plans would take at the session's speed,
        so a slow or loaded machine can never abort a dry move, while a simulated move that really is too long still does."""
        from .safety import Deadline
        if self.mode == DRY:
            self._sim_move_s = 0.0
            self._move_deadline = Deadline(self.cfg.move_timeout_s, what, clock=lambda: self._sim_move_s)
        else:
            self._move_deadline = Deadline(self.cfg.move_timeout_s, what)

    def execute(self, plan: Plan, floor=None, lock=None):
        """Dry-run: pretend. Otherwise: validate the WHOLE plan, then stream it."""
        self.out("  " + plan.summary())
        self.event("plan", name=plan.name, ok=plan.ok, ticks=len(plan.traj), why=plan.why)
        from .twin import clearance_lines
        for ln in clearance_lines(plan):              # #232: per-move planned clearance and a WARNING under 5 mm (log only)
            self.out(ln)
        if getattr(plan, "clearance", None):
            c_ = plan.clearance
            self.event("clearance", move=plan.name, min_mm=c_["min_mm"], worst_path=c_["kind"], by_path=c_["by_kind"], target_mm=c_["target_mm"], searched=c_["alternatives"])
        self.estop.check()          # an e-stop pressed while planning must not be forgotten (re-arm explicitly)
        if self.mode == DRY and plan.ok:
            self._sim_move_s += len(plan.traj) * plan.dt / max(self.scale, 1e-3)       # the dry run "plays" the plan: its duration is the move's simulated time (#310)
        if self._move_deadline is not None:
            self._move_deadline.check()
        if not plan.ok:
            raise PlanFailed(plan.why)
        if self.mode == DRY:
            self._sim_q = plan.traj[-1].copy()
            return []
        lim = copy.copy(self.base_lim)
        lim.z_floor, lim.lock_gripper = floor, lock
        lim.plane = self.twin.plane_slope()
        lim.floor_extra = self.twin.floor_extra()
        self.replayer.lim = lim
        if self.cfg.timing == "topp":              # the ONE timing law (real/timing.py): per-segment TOPP under the real limits, closed loop on the predicted guards; the retime() below stays as the cap / step safety net
            plan, rep_ = self.timed(plan, lim)
            self.out(f"  timing (topp, real limits): {sum(r['T_old'] for r in rep_):.1f} s planned -> {sum(r['T_new'] for r in rep_):.1f} s over {len(rep_)} segments")
        plan, scale = retime(plan, lim, self.scale)
        if scale < self.scale - 1e-9:
            self.out(f"  planner speed is above the {lim.max_speed:g} rad/s cap: running this segment at x{scale:.2f}")
        scale = self.reach_capped(plan, scale)
        self.replayer.scale = scale
        try:
            return self.replayer.run(plan)
        finally:
            self.replayer.scale = self.scale

    def reach_capped(self, plan, scale):
        """#538: the replay scale for `plan`, slowed (never sped up) until the stall metric the replayer will measure is PREDICTED to stay under cfg.stall_margin x the stall limit under the fitted servo lag model.
        The joint speed caps are in rad/s, but the guard counts millimetres at the tip: at a far square 5.5 deg of pan lag is 40 mm. The limit itself is unchanged."""
        cfg = self.cfg
        if cfg.stall_margin <= 0 or cfg.stall_guard_mm <= 0 or len(plan.traj) < 3:
            return scale
        from .servo_model import stall_servo_params
        from .timing import stall_scale
        floor = min(1.0, 0.25 / scale)          # the cap never takes the TOTAL replay scale below 0.25 (--slow is already 0.25: no compounding); log-only past it
        f, info = stall_scale(plan.traj, plan.dt / scale, self.twin, stall_servo_params(cfg.arm), stall_mm=cfg.stall_guard_mm, margin=cfg.stall_margin, floor=floor)
        if f < 1.0:
            self.out(f"  reach cap: the predicted stall metric is {info['peak_1']:.0f} mm (limit {cfg.stall_guard_mm:.0f}, planned under {info['limit']:.0f}): running this plan at x{f:.2f} of its speed ({info['peak']:.0f} mm predicted)")
        if not info["ok"]:
            self.out(f"  WARNING (log only, nothing stopped): the predicted stall metric is still {info['peak']:.0f} mm (limit {cfg.stall_guard_mm:.0f}) at the slowest replay scale the cap allows (x0.25 in total): the stall guard may trip")
        self.event("reach_cap", plan=plan.name, peak_1_mm=round(info["peak_1"], 1), peak_mm=round(info["peak"], 1), limit_mm=round(info["limit"], 1), factor=round(f, 3), ok=info["ok"])
        return scale * f

    def timed(self, plan, lim=None):
        """The plan re-timed per segment under the real limits (real/timing.py). -> (plan2, report)."""
        from .servo_model import tracking_params
        from .timing import TimingParams, retime_plan
        lim = lim or self.base_lim
        vmax = np.zeros(5) if lim.joint_speed is None else np.asarray(lim.joint_speed, float)
        prm = TimingParams(vmax=vmax, max_speed=lim.max_speed, acc_max=(self.cfg.timing_acc_rad_s2,) * 5, stall_mm=(self.cfg.stall_guard_mm or 40.0), near_floor_mm=(self.cfg.near_piece_floor_mm or 5.0),
                           uncertainty_mm=self.cfg.timing_uncertainty_mm, jaw_scale=self.cfg.timing_jaw_scale, servo=tracking_params(self.cfg.servo_model))
        return retime_plan(plan, self.twin, prm)

    def at_home(self, q=None):
        q = self.q_now() if q is None else q
        return bool(np.abs(q[:5] - self.home[:5]).max() < 0.06)

    def plan_to_rest(self, board=None, q=None):
        """The checked plan that brings the arm onto its exact parking pose first, or None if it is already there.
          * near the rest but not on it (the base turned a few degrees when the arm was put back by hand: 2026-11-21,
            pan 4.4 / 3.2 deg off; the planner counts only < 2.9 deg as parked and found no path): a small joint move;
          * far from it (an earlier run aborted and left the arm holding where it stopped: 16:20, at the grasp next to
            the pawn; with no end-of-run prompt nothing brought it home): the planner's go-home path, straight up first.
        Planned, not executed: the caller plans its own move from the end of this one and moves nothing if that fails.
        q: plan from this pose instead of where the arm stands (plan_lead_in: from the end of a lift it planned first)."""
        q = self._into_range(self.q_now()) if q is None else np.asarray(q, float)
        off = np.abs(q[:5] - self.home[:5]).max()
        if off >= np.radians(12):
            self.out(f"  the arm is {np.degrees(off):.0f} deg from its rest (an earlier run stopped there): going home first")
            return self.twin.plan_go_home(q, board)
        if off > 0.02:
            return self.twin.plan_joint_move(np.r_[self.home[:5], q[5]], q, board, "onto the parking pose", speed=0.3)
        return None

    def _into_range(self, q):
        """A start pose outside the model's joint range makes every plan from it refused at its first waypoint (2026-12-04: the arm put to rest
        by hand stood at wrist flex -1.71 rad, range +-1.66). Moves just those joints 0.03 rad inside the range, slowly, the others held where
        they are. -> the pose after (q unchanged when nothing is outside, or in a dry run)."""
        if self.driver is None or self.mode == DRY:
            return q
        lo, hi = self.twin.srv._joint_limits()
        q = np.asarray(q, float)
        bad = (q[:5] < lo) | (q[:5] > hi)
        if not bad.any():
            return q
        goal = q.copy()
        goal[:5][bad] = np.clip(q[:5], lo + 0.03, hi - 0.03)[bad]
        self.out(f"  joints {np.flatnonzero(bad).tolist()} stand outside the model's range ({np.round(np.degrees(q[:5][bad]), 1).tolist()} deg): "
                 f"moving them {np.round(np.degrees((goal - q)[:5][bad]), 1).tolist()} deg inside first")
        n = 60
        for k in range(1, n + 1):
            self.estop.check()
            self.driver.send_q(q + (goal - q) * k / n)
            time.sleep(2.0 / n)
        time.sleep(0.5)
        self.event("into_range", joints=np.flatnonzero(bad).tolist(), from_deg=np.round(np.degrees(q[:5]), 2).tolist(), to_deg=np.round(np.degrees(goal[:5]), 2).tolist())
        return self.q_now()

    def snap_home(self, board=None):
        rest = self.plan_to_rest(board)
        if rest is not None and not rest.ok:          # e.g. stopped 1.5 mm above a touched corner: no collision-free path home from down there
            q = self.q_now()
            up = self.twin.plan_tcp_jog(q, np.asarray(self.twin.tcp_of(q[:5]), float) + np.array([0.0, 0.0, 0.05]))
            if up.ok:
                self.out("  no direct path home from here: lifting 50 mm straight up first")
                self.execute(up, lock=q[5] if self.mode == HOVER else None)
                rest = self.plan_to_rest(board)
        if rest is not None:
            q = self.q_now()
            self.execute(rest, lock=q[5] if self.mode == HOVER else None)

    def plan_lead_in(self, board=None):
        """#336, FULL mode: the arm's way from where it stands to where a move starts, PLANNED and not executed, so robot_move plans the move itself
        from where this ends and sends no command at all when any of it fails. The same way snap_home + go_ready drive: onto the rest first (the
        before-frames are taken there; a 50 mm lift first when there is no direct path home), then out to the ready pose.
        -> (to_rest, out, q_end): the plans to the rest ([] when parked), the plans from there to the ready pose ([] when already near it), and
        where the last of them ends. A plan in them may have failed: the caller checks every one before it moves."""
        q = self._into_range(self.q_now())
        to_rest = []
        rest = self.plan_to_rest(board, q)
        if rest is not None and not rest.ok:          # e.g. stopped 1.5 mm above a touched corner: no collision-free path home from down there (snap_home)
            up = self.twin.plan_tcp_jog(q, np.asarray(self.twin.tcp_of(q[:5]), float) + np.array([0.0, 0.0, 0.05]))
            if up.ok:
                self.out("  no direct path home from here: lifting 50 mm straight up first")
                to_rest.append(up)
                rest = self.plan_to_rest(board, np.asarray(up.traj[-1], float))
        if rest is not None:
            to_rest.append(rest)
            if not rest.ok:
                return to_rest, [], np.asarray(q, float)     # no way home: the caller raises PlanFailed on it before anything moves
        qe = np.asarray(to_rest[-1].traj[-1], float) if to_rest else np.asarray(q, float)
        out = []
        if np.abs(qe[:4] - self.ready[:4]).max() > 0.2:              # go_ready's own tests, on the pose the rest plan ends at
            if self.at_home(qe):
                out.append(self.twin.plan_leave_home(qe, board))
            elif np.abs(qe[:5] - self.ready[:5]).max() > 0.2:
                goal = self.ready.copy()
                goal[5] = qe[5]
                out.append(self.twin.plan_joint_move(goal, qe, board, "to ready pose"))
        q_end = np.asarray(out[-1].traj[-1], float) if out and out[-1].ok else qe
        return to_rest, out, q_end

    def _plan_first(self, board, mv, offsets):
        """#336, plan before moving (user 2026-12-14, "fix everything"; the PR #610 follow-up): the way home (the before-frames are taken there), out to
        the ready pose and the move from where that ends are all planned before anything moves, so a move the twin cannot plan sends no command at all
        (it used to drive home and out to ready first: 390 commands, then the failed plan). -> (plan, before frames)."""
        to_rest, out, q0 = self.plan_lead_in(board)
        for p in [*to_rest, *out]:
            if not p.ok:
                self.execute(p)                    # logs the failed plan and raises PlanFailed: not one command has been sent
        plan = self.twin.plan_move(board, mv, q0, offsets)
        if not plan.ok:
            self.execute(plan)                     # the same: the move the twin cannot make never starts
        for p in to_rest:
            self.execute(p)
        before = {c: self._frame(c) for c in self.views}      # the arm parked where the move will end it (2026-12-04)
        for p in out:
            self.execute(p)
        q = self.q_now()
        off = float(np.abs(np.asarray(plan.traj[0][:5], float) - np.asarray(q[:5], float)).max())
        if off > 0.08:                             # the arm stopped short of where the move was planned to start (fast_move's test): plan it again from where it stands
            self.out(f"  the arm stands {np.degrees(off):.0f} deg from where the move was planned to start: planning it again from here")
            plan = self.twin.plan_move(board, mv, q, offsets)
        return plan, before

    def go_ready(self, board=None):
        """Parked (HOME_Q) -> the planner's ready pose, as a checked joint path. No-op if already off the home pose."""
        if np.abs(self.q_now()[:4] - self.ready[:4]).max() <= 0.2:      # pan, lift, elbow, wrist flex: leave-home keeps the roll, the stored ready pose may not
            return           # already at the ready pose: snap_home would drive it all the way back to park first (2026-12-03, long arm parked sideways: a 167 deg round trip before every hover)
        self.snap_home(board)
        q = self.q_now()
        lock = q[5] if self.mode == HOVER else None
        if self.at_home(q):
            self.execute(self.twin.plan_leave_home(q, board), lock=lock)
        elif np.abs(q[:5] - self.ready[:5]).max() > 0.2:
            goal = self.ready.copy()
            goal[5] = q[5]
            self.execute(self.twin.plan_joint_move(goal, q, board, "to ready pose"), lock=lock)

    def go_home(self, board=None):
        q = self.q_now()
        if not self.at_home(q):
            self.execute(self.twin.plan_go_home(q, board), lock=q[5] if self.mode == HOVER else None)

    # ---- verbs -----------------------------------------------------------------------------------
    def hover_squares(self, board, squares, height=None, empty=False, xy=None, from_here=False):
        if not from_here:            # from_here: a hover next to the one the arm holds (a second wrist look): go_ready would drive it home first
            self.go_ready(board)     # no-op unless parked at HOME_Q
        q = self.q_now()
        plan = self.twin.plan_hover(board, squares, q, height, empty, xy=xy)
        h = height or self.cfg.hover_height_m
        king_clear = self.twin.L.piece_height("king") + 0.006 + 0.004      # king height + jaw tip below the TCP + 4 mm
        floor = self.twin.L.top_max + min(h, king_clear + 0.015) - 0.015   # the transit between squares may dip below `h`
        self.execute(plan, floor=floor, lock=q[5])

    def hover_piece(self, board, sq, xy, piece_type, height=None, wrist=True, max_looks=2, settle_mm=1.0, plane_z=None, colour=None):
        """Hover the closed jaw over a piece standing at `xy` (m, robot frame; e.g. from yolo_pieces), then re-centre on
        it with the wrist camera (refine.locate_piece, up to `max_looks` looks, stopping once a look moves < settle_mm).
        The arm is left HOLDING over the piece: the start pose of the learned grasp (src/policy/act_grasp).
        plane_z: the height (m) the piece stands on, when it is not the board (a piece on the table: Session.table_z).
        Returns (xy, info) with info["looks"] = one dict per wrist look."""
        from . import refine as R
        xy = np.asarray(xy, float)
        info = {"square": sq, "xy0": xy.tolist(), "looks": []}
        self.hover_squares(board, [sq], height, xy={sq: xy})
        cam = self.rig.get("wrist")
        K = self.wrist_K if self.wrist_K is not None else getattr(getattr(cam, "undistort", None), "newK", None)
        if wrist and self.mode == FULL and (cam is None or self.mount is None or K is None):
            self.out("  wrist re-centring skipped: no wrist camera, hand-eye or intrinsics")
        elif wrist and self.mode == FULL:
            for _ in range(max_looks):
                self.estop.check()
                time.sleep(0.4)                                # still arm: the frame must show where the arm IS
                q = self.q_now()
                img = cam.latest()
                if colour is not None:                         # a piece on the table: its own colour against wood / mat / tape (refine.locate_piece_colour)
                    try:
                        pr = max(self._profile(piece_type)["r"]) / 1000.0      # the widest slice of the measured profile (mm): the blob-size check
                    except Exception:                                       # noqa: BLE001  (no profile: no size check)
                        pr = None
                    new, li = R.locate_piece_colour(img, self.cam_pose(q[:5]), K, xy,
                                                    self.twin.L.board_top if plane_z is None else plane_z, self._piece_h(piece_type), colour == "white", piece_r=pr)
                else:
                    new, li = R.locate_piece(img, self.cam_pose(q[:5]), K, xy,
                                             self.twin.L.square, self.twin.L.board_top if plane_z is None else plane_z, self._piece_h(piece_type))
                if self.rec is not None:                       # every look is kept for a human to check (2026-12-03)
                    import cv2
                    self._look_n = getattr(self, "_look_n", 0) + 1       # numbered per run: a second piece's looks no longer overwrite the first's
                    cv2.imwrite(str(self.rec.dir / f"wrist_piece_{sq}_{self._look_n:03d}.jpg"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
                look = {k: v for k, v in li.items() if isinstance(v, (int, float, str, bool))}
                look["accepted"] = new is not None
                if new is not None:
                    look["xy"] = [float(v) for v in np.asarray(new, float)[:2]]
                info["looks"].append(look)
                if new is None:
                    break
                moved = float(np.linalg.norm(np.asarray(new, float) - xy))
                look["moved_mm"] = moved * 1000.0
                xy = np.asarray(new, float)
                if moved * 1000.0 < settle_mm:
                    break
                self.hover_squares(board, [sq], height, xy={sq: xy}, from_here=True)    # 2026-12-03: a re-look from the first hover went home and back (go_ready)
        info["xy"] = xy.tolist()
        self.event("hover_piece", **{k: v for k, v in info.items() if k != "looks"}, looks=len(info["looks"]))
        return xy, info

    def squares_of_move(self, board, mv):
        return [chess.square_name(s) for s in sorted(P.expected_changed(board, mv))]

    def wrist_recenter(self, board, sq, xy_guess, typ):
        """Hover over `sq`, look with the wrist camera and measure where the piece really stands (wrist_look.py), so
        the grasp closes around the piece and not around the fixed cameras' estimate. -> xy (m), or None: then the
        caller keeps xy_guess. Leaves the arm hovering (plan the move with robot_move(..., from_here=True))."""
        import time
        from pathlib import Path
        cam = self.rig.get("wrist")
        if self.mode != FULL or cam is None or not Path(self.cfg.hand_eye).exists():
            self.out("  wrist recentring skipped (needs the real arm, the wrist camera and the hand-eye calibration)")
            return None
        from .wrist_look import WristLocator
        if getattr(self, "_wloc", None) is None:
            self._wloc = WristLocator(self.twin, self.cfg)
        self.out(f"  wrist look: hovering over {sq}")
        self.hover_squares(board, [sq], self.cfg.wrist_look_height_m)
        time.sleep(0.6)                                    # still arm: the frame must show where the arm IS
        q = np.median(np.array([self.q_now() for _ in range(3)]), 0)
        xy, info = self._wloc.locate(cam.latest(), q[:5], typ, xy_guess)
        if self.rec is not None and info.get("vis") is not None:
            import cv2
            cv2.imwrite(str(self.rec.dir / f"wrist_look_{sq}.jpg"), info["vis"])
        self.event("wrist_look", square=sq, accepted=xy is not None, **{k: v for k, v in info.items() if k != "vis"})
        if xy is None:
            self.out(f"  wrist look: {info.get('why')}: keeping the fixed cameras' position")
        else:
            self.out(f"  wrist look: the {typ} stands {info['shift_mm']:.1f} mm from the fixed cameras' estimate "
                     f"(box fit {info['fit_rms_mm']:.1f} mm): grasping there")
        return xy

    def robot_move(self, board: chess.Board, mv: chess.Move, offsets=None, from_here=False, verify=True, scan_offsets=None) -> MoveReport:
        """Plan + (dry | hover | full) one robot move. `board` is BEFORE the move and is not modified.
        from_here: the arm is deliberately away from its rest (a wrist look): plan from where it is, no trip home.
        scan_offsets: {square: (x, y) m}, the fixed cameras' measured position of every off-centre piece (play.py reads them at the start of its own turn): the twin plans with them (grasp at the
        measured centre, neighbours where they really are); a wrist look at the pick square overrides that square's entry. `offsets` (explicit) replaces both, as before.
        verify=False: the caller checks the board itself (play.py reads it with YOLO; the image-difference check here
        flagged the parked arm's squares e8 / f8 at 18:17)."""
        self._start_move_deadline(f"move {mv.uci()}")
        name = board.san(mv) if board.is_legal(mv) else f"relocate {board.piece_at(mv.from_square)}"
        self.out(f"robot move {name} ({mv.uci()}) mode={self.mode} speed x{self.scale:g}")
        if self.mode == HOVER:
            sqs = self.squares_of_move(board, mv)
            self.go_ready(board)
            self.hover_squares(board, sqs)
            self.go_home(board)
            return MoveReport(mv.uci(), self.mode, None, True, note=f"hovered over {sqs}")
        if self.mode == FULL and not from_here and not (offsets is None and self.cfg.wrist_refine):
            # #336: everything planned before the arm moves (the wrist look below still moves first: the move is planned from what it sees)
            plan, before = self._plan_first(board, mv, offsets if offsets is not None else ({**scan_offsets} if scan_offsets else None))
            return self._run_move(board, mv, plan, before, verify)
        # the frames the move is checked against: taken with the arm parked where the move will end it (2026-12-04: taken after the trip to the
        # ready pose, the arm itself was the biggest change in the picture; a run that starts away from the rest goes home first, then looks)
        before = None
        if not from_here:
            if self.mode == FULL and not self.at_home(self.q_now()):
                self.snap_home(board)
            before = {c: self._frame(c) for c in self.views}
        if offsets is None:
            wo = None
            if self.cfg.wrist_refine and self.mode == FULL:
                self.go_ready(board)
                wo = self.wrist_offsets(board, mv)               # the wrist look at the pick square beats the fixed cameras' estimate for the same square
            offsets = {**(scan_offsets or {}), **(wo or {})} or None
        if self.mode == FULL and not from_here:
            # 2026-12-04 (long arm): planned from the folded parking pose, the approach swung the wrist roll up to +160 deg on its way to a -120 deg
            # grasp (a 280 deg range: the camera cable guard refused f2f1); from the ready pose the same move turns 100 deg (as table moves do)
            self.go_ready(board)
            rest = None
        else:
            rest = None if from_here else self.plan_to_rest(board)     # plan the move from where that ends, then move:
        q0 = self.q_now() if rest is None else np.asarray(rest.traj[-1], float)
        plan = self.twin.plan_move(board, mv, q0, offsets)
        if rest is not None and plan.ok:                    # an impossible move moves nothing, not even home
            self.execute(rest)
        if before is None:
            before = {c: self._frame(c) for c in self.views}
        return self._run_move(board, mv, plan, before, verify)

    def _run_move(self, board, mv, plan, before, verify):
        try:
            self.execute(plan)
        except SafetyAbort:
            self.event("abort", move=mv.uci())
            raise
        rep = MoveReport(mv.uci(), self.mode, plan, self.mode == FULL)
        if self.mode == FULL and verify:     # the planner ends every move parked at HOME_Q, out of the camera's way
            rep.verified, rep.note = self.verify(board, mv, before)
        return rep

    def fast_move(self, board: chess.Board, mv: chess.Move, plan=None) -> MoveReport:
        """One board move by the fast path (fastmove.py, 2026-12-04: a 10 s hard cap, smooth): planned from where the arm stands (the ready pose
        first when it is parked), run through the same Replayer and safety layers; no trip home, no camera check (the grasp check stays).
        Raises fastmove.FastPlanError when it cannot plan the move inside the cap. -> MoveReport."""
        from . import fastmove as FM
        if self.at_home(self.q_now()):
            self.go_ready(board)
        q0 = self.q_now()
        t0 = time.time()
        if plan is not None and np.abs(np.asarray(plan.traj[0][:5]) - np.asarray(q0[:5])).max() > 0.08:
            self.out(f"  the arm is {np.degrees(np.abs(np.asarray(plan.traj[0][:5]) - np.asarray(q0[:5])).max()):.0f} deg from where the prepared plan starts: planning again")
            plan = None
        if plan is None:
            plan = FM.plan(self.twin, board, mv, q0, self.cfg)
        else:                                                       # it starts exactly where the arm is (within 0.08 rad of the prepared start):
            n = min(len(plan.traj), 25)                             # the offset fades out over the first half second, smoothly
            w = 0.5 * (1.0 + np.cos(np.linspace(0.0, np.pi, n)))
            plan.traj[:n] += w[:, None] * (np.asarray(q0, float) - np.asarray(plan.traj[0], float))[None, :]
        t1 = time.time()
        self.execute(plan)
        t2 = time.time()
        rep = MoveReport(mv.uci(), self.mode, plan, self.mode == FULL)
        rep.note = f"fast: planned {t1 - t0:.2f} s, moved {t2 - t1:.1f} s (planned motion {plan.duration_s:.1f} s); total {t2 - t0:.1f} s"
        self.out("  " + rep.note)
        self.event("fast_move", move=mv.uci(), plan_s=round(t1 - t0, 3), move_s=round(t2 - t1, 2), planned_s=round(plan.duration_s, 2), total_s=round(t2 - t0, 2))
        return rep

    def open_jaw_here(self, deg=12.0, seconds=1.0):
        """Open the gripper to `deg` where the arm stands (the arm joints are re-sent as they are): after a run stopped at a grasp, so a piece in the
        jaws stays where it is instead of riding home (2026-12-03). No-op in dry runs or when the jaw is already that open."""
        if self.driver is None or self.mode == DRY:
            return
        q = np.asarray(self.q_now(), float)
        goal = np.radians(deg)
        if q[5] >= goal - np.radians(0.5):
            return
        self.out(f"  opening the jaw in place ({np.degrees(q[5]):.1f} -> {deg:.0f} deg) before moving on")
        n = max(2, int(seconds * 30))
        for k in range(1, n + 1):
            cmd = q.copy()
            cmd[5] = q[5] + (goal - q[5]) * k / n
            self.driver.send_q(cmd)
            time.sleep(seconds / n)
        time.sleep(0.3)
        self.event("open_jaw_here", from_deg=round(float(np.degrees(q[5])), 1), to_deg=deg)

    def board_look(self, board, sq, typ, xy=None, h_low=None, rise=0.035, first=True):
        """Where a piece really stands on its square, from two wrist looks (refine.locate_piece_two_view, 2026-12-04): one rise m above the low
        hover, then the low one (piece height + 25 mm), which is also the start of the pick. -> (xy m or None, info). Both frames, and the
        difference image with the blob it chose, go to the run folder (board_look_<sq>_*.jpg)."""
        from . import refine as R
        cam = self.rig.get("wrist")
        K = self.wrist_K if self.wrist_K is not None else getattr(getattr(cam, "undistort", None), "newK", None)
        if self.mode != FULL or cam is None or self.mount is None or K is None:
            return None, {"why": "needs the real arm, the wrist camera, its hand-eye and intrinsics"}
        tw = self.twin
        c = np.asarray(tw.L.square_xy(sq) if xy is None else xy, float)
        h_low = h_low if h_low is not None else float(np.clip(self._piece_h(typ) + self.cfg.table_look_clear_m, 0.02, self.cfg.wrist_look_height_m))
        shots = []
        for k, h in enumerate((h_low + rise, h_low)):
            self.hover_squares(board, [sq], h, xy={sq: c}, from_here=(k > 0 or not first))
            time.sleep(0.5)                                     # still arm: the frame must show where the arm IS
            q = np.median(np.array([self.q_now() for _ in range(3)]), 0)
            shots.append((cam.latest(), self.cam_pose(q[:5])))
        L = tw.L
        plane_pt = tw.from_scene(np.r_[c, L.top_at(c)])
        plane_n = (np.asarray(L.scene_tilt, float).reshape(3, 3).T @ np.array([0.0, 0.0, 1.0])) if L.scene_tilt else np.array([0.0, 0.0, 1.0])
        try:
            pr = max(self._profile(typ)["r"]) / 1000.0
        except Exception:                                       # noqa: BLE001
            pr = 0.010
        vis = None
        if self.rec is not None:
            import cv2
            self._look_n = getattr(self, "_look_n", 0) + 1
            from .refine import project_points
            for tag, (img, T) in zip(("hi", "lo"), shots):
                cv2.imwrite(str(self.rec.dir / f"board_look_{sq}_{self._look_n:03d}_{tag}.jpg"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
                # where the twin puts this square (its outline and centre on the board, and the centre 20 mm up) in the same frame: the reach
                # error at this square, seen through the arm's own kinematics (2026-12-04: the g1 knight missed at every probe within 9 mm)
                ov = cv2.cvtColor(img, cv2.COLOR_RGB2BGR).copy()
                hs = 0.5 * L.square
                ring = [tw.from_scene(np.r_[c + d, L.top_at(c + d)]) for d in (np.array([-hs, -hs]), np.array([hs, -hs]), np.array([hs, hs]), np.array([-hs, hs]))]
                uv, _ = project_points(T, K, np.array(ring))
                cv2.polylines(ov, [uv.astype(np.int32)], True, (0, 0, 255), 2)
                for z, col in ((0.0, (0, 0, 255)), (0.02, (0, 255, 255))):
                    u, _ = project_points(T, K, np.array([tw.from_scene(np.r_[c, L.top_at(c) + z])]))
                    cv2.drawMarker(ov, (int(u[0][0]), int(u[0][1])), col, cv2.MARKER_CROSS, 30, 2)
                cv2.imwrite(str(self.rec.dir / f"board_look_{sq}_{self._look_n:03d}_{tag}_model.jpg"), ov)
            vis = self.rec.dir / f"board_look_{sq}_{self._look_n:03d}_diff.jpg"
        (ia, ta), (ib, tb) = shots
        new, info = R.locate_piece_two_view(ia, ta, ib, tb, K, c, plane_pt, plane_n, self._piece_h(typ), pr, info_img=vis)
        info["square"] = sq
        if new is not None:
            info["xy_mm"] = [round(float(v) * 1000, 1) for v in new]
            self.out(f"  board look {sq}: the {typ} stands {np.linalg.norm(np.asarray(new) - c) * 1000:.1f} mm from where it was expected "
                     f"(blob {info.get('blob_px')} px, parallax {info.get('parallax_px')} px)")
        else:
            self.out(f"  board look {sq}: {info.get('why')}")
        self.event("board_look", **{k: v for k, v in info.items() if isinstance(v, (int, float, str, list))})
        return new, info

    def set_jaw_here(self, deg, seconds=1.0):
        """Move the gripper to `deg` where the arm stands (the arm joints re-sent as measured), opening or closing. No-op in dry runs."""
        if self.driver is None or self.mode == DRY:
            return
        q = np.asarray(self.q_now(), float)
        goal = np.radians(deg)
        n = max(2, int(seconds * 30))
        for k in range(1, n + 1):
            cmd = q.copy()
            cmd[5] = q[5] + (goal - q[5]) * k / n
            self.driver.send_q(cmd)
            time.sleep(seconds / n)
        time.sleep(0.3)
        self.event("set_jaw_here", from_deg=round(float(np.degrees(q[5])), 1), to_deg=deg)

    def to_scene(self, p):
        """Real frame -> the twin's (board-tilted) scene frame: the inverse of Twin.from_scene."""
        L = self.twin.L
        if not L.scene_tilt:
            return np.asarray(p, float)
        R = np.asarray(L.scene_tilt, float).reshape(3, 3)
        C = np.asarray(L.tilt_center, float)
        return C + R @ (np.asarray(p, float) - C)

    def probe_surface(self, board, xy, z_hi, z_lo, above_mm=14.0, below_mm=12.0, step_mm=1.0, settle=0.45, first=True, tilt_deg=0.0):
        """Touch-off (2026-12-03/04): lower the closed jaw straight down at xy (m, real frame) until it meets the surface, expected between z_lo
        and z_hi (m, real frame). The TCP starts above_mm over z_hi and steps down step_mm at a time (absolute targets, planned from the previous
        COMMAND, the sag feed-forward on: one step = ~1 mm at the tip; the droop trim off) to below_mm under z_lo. Contact: two steps in a row
        the measured TCP moves less than 40 % of a step; the reading is the TCP at the first of them (the lightest push). `tilt_deg` (0 =
        vertical jaws, so the tip's offset is purely vertical) unless the IK cannot reach it there. -> dict: z_tcp (m, real frame, the TCP when
        the jaw met the surface; None when nothing was met), the steps (measured TCP, loads)."""
        tw = self.twin
        xy = np.asarray(xy, float)[:2]
        res = {"xy_mm": [round(float(v) * 1000, 1) for v in xy], "z_hi_mm": round(z_hi * 1000, 2), "z_lo_mm": round(z_lo * 1000, 2), "steps": [], "z_tcp": None}
        rp = self.replayer
        hold = rp.hold_correction if rp is not None else 0.0
        if rp is not None:
            rp.hold_correction = 0.0
        try:
            if first:
                self.go_ready(board)
            top = tw.L.top_at(xy)
            q = self.q_now()
            hov = tw.plan_hover(board, ["probe"], q, 0.08, xy={"probe": xy})     # the planner's own (collision-checked) hover; not hover_squares, whose
            self.execute(hov, lock=q[5])                                         # board-hover floor refuses a table spot and a start below it
            q = self.q_now() if self.mode != DRY else hov.traj[-1]
            t0, yaw = tw.kin.tilt_yaw_deg(q[:5])
            tilt = tilt_deg if tilt_deg is not None else t0
            z_cmd = z_hi + above_mm / 1000.0
            jog = tw.plan_tcp_jog(q, self.to_scene(np.r_[xy, z_cmd]), tilt=tilt, yaw=yaw)
            if not jog.ok and tilt_deg is not None:
                tilt = t0
                jog = tw.plan_tcp_jog(q, self.to_scene(np.r_[xy, z_cmd]), tilt=tilt, yaw=yaw)
            res["tilt_deg"] = round(float(tilt), 1)
            self.execute(jog, lock=q[5])
            if self.mode == DRY:
                q = jog.traj[-1]
                self.execute(tw.plan_tcp_jog(q, self.to_scene(np.r_[xy, top + 0.08]), tilt=tilt, yaw=yaw), lock=q[5])
                res["why"] = "dry run: the hover and the start of the descent are planned, nothing touched"
                self.out(f"  probe ({res['xy_mm'][0]:.0f}, {res['xy_mm'][1]:.0f}) mm, tilt {res['tilt_deg']} deg: {res['why']}")
                return res
            q_cmd = jog.traj[-1].copy()
            time.sleep(settle)
            z_prev = float(tw.tcp_of(np.median(np.array([self.q_now() for _ in range(3)]), 0)[:5])[2])
            res["steps"].append({"k": 0, "z_cmd_mm": round(z_cmd * 1000, 2), "z_meas_mm": round(z_prev * 1000, 2)})
            errs = [z_prev - z_cmd]
            while True:
                self.estop.check()
                z_cmd -= step_mm / 1000.0
                if z_cmd < max(z_lo - below_mm / 1000.0, 0.004):                 # never below 4 mm (the workspace floor is 2 mm)
                    res["why"] = f"no contact down to TCP {(z_cmd + step_mm / 1000.0) * 1000:.1f} mm"
                    break
                st = tw.plan_tcp_jog(q_cmd, self.to_scene(np.r_[xy, z_cmd]), tilt=tilt, yaw=yaw)
                self.execute(st, lock=q_cmd[5])
                q_cmd = st.traj[-1].copy()
                time.sleep(settle)
                z = float(tw.tcp_of(np.median(np.array([self.q_now() for _ in range(3)]), 0)[:5])[2])
                dz = z_prev - z
                tel = self.driver.read_telemetry() if hasattr(self.driver, "read_telemetry") else {}
                res["steps"].append({"k": len(res["steps"]), "z_cmd_mm": round(z_cmd * 1000, 2), "z_meas_mm": round(z * 1000, 2), "dz_mm": round(dz * 1000, 2),
                                     "load": tel.get("load")})
                # contact (2026-12-04, probe run 010517): in free air the arm follows in stick-slip (it sits out 1-2 steps, then jumps 2-4 mm), so
                # a still step is not contact; a jaw on the surface makes the command-minus-measured gap grow by ~1 mm EVERY step (and the lift load
                # goes negative). Contact: the gap 1.8 mm over its free-air median (the first 6 steps) and 1.0 mm on the step before; the reading
                # is the TCP just before the gap began to grow (0.8 mm over the median).
                errs.append(z - z_cmd)
                if len(errs) > 7:
                    base = float(np.median(errs[1:7]))
                    if (errs[-1] - base) * 1000 >= 1.8 and (errs[-2] - base) * 1000 >= 1.0:
                        j = len(errs) - 1
                        while j > 1 and (errs[j - 1] - base) * 1000 > 0.8:
                            j -= 1
                        res["z_tcp"] = round(res["steps"][j - 1]["z_meas_mm"] / 1000.0, 5)
                        res["gap_base_mm"] = round(base * 1000, 2)
                        break
                z_prev = z
            if self.rec is not None and "wrist" in self.rig:
                import cv2
                cv2.imwrite(str(self.rec.dir / f"probe_{res['xy_mm'][0]:.0f}_{res['xy_mm'][1]:.0f}_wrist.jpg"), cv2.cvtColor(self.rig["wrist"].latest(), cv2.COLOR_RGB2BGR))
            q = self.q_now()
            self.execute(tw.plan_tcp_jog(q, self.to_scene(np.r_[xy, top + 0.08]), tilt=tilt, yaw=yaw), lock=q[5])   # well clear before the next hover
        finally:
            if rp is not None:
                rp.hold_correction = hold
        z_t = res["z_tcp"]
        self.out(f"  probe ({res['xy_mm'][0]:.0f}, {res['xy_mm'][1]:.0f}) mm, tilt {res.get('tilt_deg')} deg: " + (f"the jaw met the surface with the TCP at {z_t * 1000:.1f} mm "
                 f"(surface expected {z_lo * 1000:.1f} .. {z_hi * 1000:.1f}) after {len(res['steps']) - 1} steps" if z_t is not None else res.get("why", "?")))
        self.event("probe", **res)
        return res

    def _preclose_look(self, qm, xy_plan, typ, white, plane_z, tag):
        """The pre-close hook of a table pick: at the bottom of the descent, the wrist camera measures the piece relative to where the plan put it
        (refine.piece_offset_relative) and returns the joint correction that moves the TCP by that much at the same height and jaw orientation
        (5 x 5 finite-difference Jacobian of TCP xyz, tilt, heading). None below 1.5 mm or above cfg.preclose_max_mm."""
        import json
        import time as _t
        from . import refine as R
        cam = self.rig.get("wrist")
        K = self.wrist_K if self.wrist_K is not None else getattr(getattr(cam, "undistort", None), "newK", None)
        if cam is None or self.mount is None or K is None:
            return None
        for _ in range(2):                                    # a fresh frame: the arm has just settled
            cam.latest()
            _t.sleep(0.05)
        img = cam.latest()
        T = self.cam_pose(np.asarray(qm[:5], float))
        prof = self._profile(typ)
        dxy, info = R.piece_offset_relative(img, T, K, np.asarray(xy_plan, float), plane_z, prof["r"], prof["h"], white)
        if self.rec is not None:
            import cv2
            cv2.imwrite(str(self.rec.dir / f"preclose_{tag}.jpg"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        self.event("preclose_look", tag=tag, **{k: v for k, v in info.items() if isinstance(v, (int, float, str, list))})
        if dxy is None:
            self.out(f"  pre-close look: {info.get('why')}: grasping as planned")
            return None
        mm = float(np.linalg.norm(dxy) * 1000)
        if mm < 1.5:
            self.out(f"  pre-close look: the piece is {mm:.1f} mm from the plan: grasping as planned")
            return None
        if mm > self.cfg.preclose_max_mm:
            self.out(f"  pre-close look: the piece reads {mm:.1f} mm from the plan (over {self.cfg.preclose_max_mm:.0f}): not trusted, grasping as planned")
            return None
        q = np.asarray(qm[:5], float)

        def feat(q5):
            p_ = np.asarray(self.twin.tcp_of(q5), float)
            tilt, head = self.twin.kin.tilt_yaw_deg(q5)
            return np.r_[p_, np.radians(tilt), head]
        f0 = feat(q)
        J = np.zeros((5, 5))
        for j in range(5):
            e = np.zeros(5)
            e[j] = 1e-4
            J[:, j] = (feat(q + e) - f0) / 1e-4
        dq = np.linalg.lstsq(J, np.r_[dxy, 0.0, 0.0, 0.0], rcond=None)[0]
        self.out(f"  pre-close look: the piece is {mm:.1f} mm off the plan ({info['dxy_mm'][0]:+.1f}, {info['dxy_mm'][1]:+.1f}): moving the jaws onto it "
                 f"(joints {np.round(np.degrees(dq), 2).tolist()} deg)")
        return dq

    def _profile(self, typ):
        import json
        from .paths import ROOT
        p = self.cfg.setup.get("piece_profiles") or "calib/piece_profiles.json"
        p = Path(p) if Path(p).is_absolute() else ROOT / p
        d = json.loads(p.read_text())["measured"][typ]
        return {"r": d["r"], "h": float(d["h"])}

    def cam_pose(self, q5):
        """T_real<-wrist camera at joints q5: the twin's FK lives in the board-tilted scene frame, so map it back to the real frame before the
        mount (as wrist_board.WristBoard.cam_pose; refine.camera_pose_base alone gave scene-frame poses, ~3 mm off in height at the table)."""
        from . import handeye as H
        Tg = H.gripper_pose(self.twin.kin, np.asarray(q5, float)[:5])
        L = self.twin.L
        if L.scene_tilt:
            Rt = np.asarray(L.scene_tilt, float).reshape(3, 3)
            C = np.asarray(L.tilt_center, float)
            T = np.eye(4)
            T[:3, :3] = Rt.T @ Tg[:3, :3]
            T[:3, 3] = C + Rt.T @ (Tg[:3, 3] - C)
            Tg = T
        return Tg @ self.mount

    def table_z(self, xy):
        """Real-frame height (m) of the table at xy: Layout.table_top, level in the real frame with `table_level`; else carried along the board plane's tilt."""
        L = self.twin.L
        if getattr(L, "table_level", False):
            return float(L.table_top)
        sl = self.twin.plane_slope()
        return float(L.table_top + (0.0 if sl is None else sl[0] * (xy[0] - sl[2]) + sl[1] * (xy[1] - sl[3])))

    def place_from_table(self, board: chess.Board, letter: str, xy, to_sq: str, table=(), offsets=None, wrist=True):
        """2026-12-03 (long arm, setting the board up): pick `letter` (FEN: P = white pawn, p = black pawn) standing on the table at xy (m) and put it
        on the centre of the empty square `to_sq`; `table` = [(letter, (x, y))] every other piece on the table (obstacles). With the wrist camera
        (real runs) the arm first hovers over xy and re-centres on the piece (hover_piece on the table plane), then plans the pick from there.
        Plan first, move only if the whole plan is valid; the plan ends parked. -> the Plan."""
        self.out(f"table -> board: {letter} at ({xy[0] * 1000:.0f}, {xy[1] * 1000:.0f}) mm -> {to_sq} mode={self.mode} speed x{self.scale:g}")
        typ = {"p": "pawn", "n": "knight", "b": "bishop", "r": "rook", "q": "queen", "k": "king"}[letter.lower()]
        rest = None
        if wrist and self.mode == FULL and self.rig.get("wrist") is not None and self.mount is not None:
            xy0 = np.asarray(xy, float)
            # look from close to the grasp: the long arm's model error differs between a hover 110 mm over the table and the grasp at 20 mm, so a
            # look from the high hover put the jaws beside the bishop 5 times (2026-12-03); 25 mm over the tallest piece within 45 mm keeps the
            # look pose near the grasp pose
            tall = max([self._piece_h(typ)] + [self._piece_h({"p": "pawn", "n": "knight", "b": "bishop", "r": "rook", "q": "queen", "k": "king"}[lt.lower()])
                                               for lt, oxy in table if np.linalg.norm(np.asarray(oxy, float) - xy0) < 0.045])
            look_h = self.table_z(xy0) + tall + self.cfg.table_look_clear_m - self.twin.L.board_top
            look_h = float(np.clip(look_h, 0.02, self.cfg.wrist_look_height_m))
            xy, info = self.hover_piece(board, "table", xy0, typ, height=look_h, plane_z=self.table_z(xy0), max_looks=3,
                                        colour="white" if letter.isupper() else "black")
            xy = np.asarray(xy, float)
            acc = [np.asarray(lk["xy"], float) for lk in info["looks"] if lk.get("xy") is not None]
            if len(acc) >= 2:                                  # successive looks scatter ~2.5 mm (run 215327): the mean of the last two
                xy = np.mean(acc[-2:], axis=0)
            for lk in info["looks"]:
                self.out(f"  wrist look: {'moved %.1f mm' % lk['moved_mm'] if 'moved_mm' in lk else lk.get('why', 'not accepted')}")
            shift = xy - xy0
            self.out(f"  wrist camera puts the {typ} {np.linalg.norm(shift) * 1000:.1f} mm from the fixed cameras' estimate")
            # the fixed cameras' error is shared by a whole group of pieces (2026-12-03: one shift of (-2.5, +8.7) mm put every piece of the group on its
            # wrist image; the jaw met an unshifted neighbour 8 mm closer than planned): carry the shift to the neighbours within `group_m`
            if len(info["looks"]) and np.linalg.norm(shift) < 0.02:
                table = [(lt, tuple(np.asarray(oxy, float) + shift) if np.linalg.norm(np.asarray(oxy, float) - xy0) < self.cfg.table_group_m else oxy)
                         for lt, oxy in table]
                self.last_table_shift = shift
            q0 = self.q_now()
        else:
            rest = self.plan_to_rest(board)
            q0 = self.q_now() if rest is None else np.asarray(rest.traj[-1], float)
        plan = self.twin.plan_from_table(board, letter, xy, to_sq, q0, table, offsets)
        if rest is not None and plan.ok:
            self.execute(rest)
        if self.replayer is not None and self.cfg.preclose_look and self.mode == FULL:
            xy_ = np.asarray(xy, float)
            self.replayer.preclose_hook = lambda qm: self._preclose_look(qm, xy_, typ, letter.isupper(), self.table_z(xy_), f"{letter}_{to_sq}")
        try:
            self.execute(plan)
        except SafetyAbort:
            self.event("abort", move=f"table {letter} {to_sq}")
            raise
        finally:
            if self.replayer is not None:
                self.replayer.preclose_hook = None
        self.event("table_place", piece=letter, xy_mm=[round(float(v) * 1000, 1) for v in xy[:2]], to=to_sq, ok=plan.ok)
        return plan

    def place_on_table(self, board: chess.Board, from_sq: str, xy, table=(), offsets=None):
        """2026-12-03 (long arm): pick the piece on `from_sq` and set it on the table at xy (Twin.plan_to_table). Plans from the rest pose, moves
        only if the whole plan is valid, ends parked. -> the Plan."""
        self.out(f"board -> table: {from_sq} -> ({xy[0] * 1000:.0f}, {xy[1] * 1000:.0f}) mm mode={self.mode} speed x{self.scale:g}")
        # leave the folded parking pose first (its own plan): planned from home, the wrist's reorientation out of the fold swung the roll 250 deg
        # inside the pick plan and the cable guard refused it (2026-12-03); from the ready pose the roll stays put
        rest = None
        if self.mode == DRY:
            q0 = self.twin.ready_q(self.q_now())
        else:
            self.go_ready(board)
            q0 = self.q_now()
            pc = board.piece_at(chess.parse_square(from_sq))
            if self.rig.get("wrist") is not None and self.mount is not None and pc is not None:
                # where the piece really stands on its square (2026-12-03: the bishop placed on f1 earlier was not between the pads of a
                # square-centre grasp); from 25 mm over its top, near the grasp pose, after the lattice-sweep calibration (~1 mm over the board)
                typ = chess.piece_name(pc.piece_type)
                c = np.asarray(self.twin.L.square_xy(from_sq), float)
                look_h = float(np.clip(self._piece_h(typ) + self.cfg.table_look_clear_m, 0.02, self.cfg.wrist_look_height_m))
                xy_m, info = self.hover_piece(board, from_sq, c, typ, height=look_h, max_looks=3)
                acc = [np.asarray(lk["xy"], float) for lk in info["looks"] if lk.get("xy") is not None]
                if acc:
                    xy_m = np.mean(acc[-2:], axis=0)
                    self.out(f"  wrist look: the {typ} stands {np.linalg.norm(xy_m - c) * 1000:.1f} mm from the {from_sq} centre")
                    offsets = {**(offsets or {}), from_sq: tuple(float(v) for v in xy_m)}
                q0 = self.q_now()
        plan = self.twin.plan_to_table(board, from_sq, np.asarray(xy, float), q0, table, offsets)
        if rest is not None and plan.ok:
            self.execute(rest)
        try:
            self.execute(plan)
        except SafetyAbort:
            self.event("abort", move=f"{from_sq} -> table")
            raise
        self.event("to_table", square=from_sq, xy_mm=[round(float(v) * 1000, 1) for v in xy[:2]], ok=plan.ok)
        return plan

    def _frame(self, cam="overhead"):
        c = self.rig.get(cam)
        return c.latest(raw=True) if c is not None else None   # raw: the Camera model carries the distortion

    def verify(self, board_before, mv, before_img):
        """The fixed cameras' check of a robot move: `before_img` = {camera: frame} taken with the arm parked (or one overhead frame)."""
        if not isinstance(before_img, dict):
            before_img = {"overhead": before_img}
        scores = {}
        for c, b in before_img.items():
            a = self._frame(c)
            if c not in self.views or b is None or a is None:
                continue
            scores[c] = P.square_change_scores(b, a, self.views[c])
            if self.rec is not None:
                import cv2
                self._verify_n = getattr(self, "_verify_n", 0) + 1
                cv2.imwrite(str(self.rec.dir / f"verify_{self._verify_n:03d}_{mv.uci()}_{c}.jpg"), cv2.cvtColor(a, cv2.COLOR_RGB2BGR))
        if not scores:
            ans = self.input("Camera verification unavailable. Is the board correct (y/n)? ")
            return ans.strip().lower().startswith("y"), "operator-confirmed"
        ok, unexp, miss, unseen = P.verify_views(board_before, mv, scores, {})
        note = (f"cameras ({', '.join(scores)}): board matches" if ok else f"MISMATCH: unexpected changes {unexp}, expected-but-unchanged {miss}") \
            + (f"; not seen by any camera: {unseen}" if unseen else "")
        self.out("  " + note)
        if not ok and self.mode == FULL:
            # the fixed cameras do not confirm it (2026-12-04: the parked arm hides much of the board from the overhead camera, white on the
            # light squares barely shows from the diagonal one): the gripper's camera looks at each square in doubt, from above
            after_b = board_before.copy()
            after_b.push(mv)
            need = sorted(set(miss) | set(unexp))
            look = self.wrist_occupancy(after_b, need)
            want = {sq: after_b.piece_at(chess.parse_square(sq)) is not None for sq in need}
            bad = [sq for sq in need if look.get(sq) is None or look[sq] != want[sq]]
            ok = not bad
            note += f"; wrist camera: {look} -> " + ("board matches" if ok else f"does not confirm {bad} (expected occupied: {want})")
            self.out("  " + note.split("; wrist camera: ")[-1])
        exp = [P.SQ_NAMES[i] for i in sorted(P.expected_changed(board_before, mv))]
        self.event("verify", ok=ok, unexpected=unexp, missing=miss, unseen=unseen,
                   scores={c: {n: round(float(s[P.SQ_NAMES.index(n)]), 1) for n in exp} for c, s in scores.items()},
                   top={c: sorted(((round(float(v), 1), P.SQ_NAMES[i]) for i, v in enumerate(s)), reverse=True)[:6] for c, s in scores.items()})
        return ok, note

    def read_human_move(self, board: chess.Board, before_img=None, confirm=True):
        """After the human moved: wait until the board is still, read the move with the piece recogniser + rules layer
        (fallback: image differencing), look at uncertain squares with the wrist camera, confirm at the keyboard."""
        kb = P.KeyboardMoves(self.input, self.out)
        guess = None
        cam = self.rig.get("overhead")
        if cam is not None and (self.recogniser is not None and self.corners_px is not None
                                or (self.view is not None and before_img is not None)):
            self.input("Make your move, take your hand away, then press Enter... ")
            frame = P.wait_still(lambda: cam.latest(raw=True))
            ok = False
            if self.recogniser is not None and self.corners_px is not None:
                rd = P.RecogniserMoveReader(self.recogniser, self.corners_px, thr=self.cfg.uncertain_thr,
                                            limit=self.cfg.max_wrist_looks)
                r = rd.read(board, frame)
                self.out(f"  recogniser ({getattr(self.recogniser, 'last_seconds', 0):.1f} s) reads: "
                         f"{board.san(r['move']) if r['move'] else '?'} (margin {r['margin']:.1f}); "
                         f"uncertain squares {r['uncertain']}")
                self.event("read_move", move=r["move"].uci() if r["move"] else None, margin=float(r["margin"]),
                           uncertain=r["uncertain"])
                if r["uncertain"] and self.mode != DRY and self.cfg.wrist_refine:
                    occ = self.wrist_occupancy(board, r["uncertain"])
                    if occ:
                        r = rd.read(board, frame, P.apply_occupancy(r["post"], occ))
                        self.out(f"  after wrist looks: {board.san(r['move']) if r['move'] else '?'} (margin {r['margin']:.1f})")
                guess, ok = r["move"], r["ok"] and not r["uncertain"]
            elif before_img is not None:
                mv, margin, ok = P.DiffMoveReader(self.view, before_img).read(board, frame)
                self.out(f"  camera reads: {board.san(mv) if mv else '?'} (margin {margin:.1f}{'' if ok else ', UNSURE'})")
                guess = mv
            if ok and not confirm:
                return guess
        return kb.ask(board, suggestion=guess)

    def wrist_occupancy(self, board, squares):
        """Hover over each uncertain square and look: occupied / empty / None. Needs hand-eye + wrist camera."""
        from . import refine as R
        from .twin import PROFILES
        cam = self.rig.get("wrist")
        if cam is None or self.mount is None or (self.wrist_K is None and getattr(cam, "undistort", None) is None):
            self.out("  wrist looks unavailable (wrist camera / hand-eye missing): the operator confirms instead")
            return {}
        K = self.wrist_K if self.wrist_K is not None else cam.undistort.newK
        self.go_ready(board)
        out = {}
        for sq in squares:
            self.hover_squares(board, [sq])
            self.estop.check()
            q = self.q_now()
            out[sq] = R.look_occupancy(cam.latest(), self.cam_pose(q[:5]), K,
                                       self.twin.L.square_xy(sq), self.twin.L.square, self.twin.L.board_top,
                                       self._piece_h("pawn"))
            self.out(f"  wrist look {sq}: {out[sq]}")
            self.event("wrist_look", square=sq, occupied=out[sq])
        self.go_home(board)
        return out

    def pick_robot_move(self, board, engine=None):
        if engine is not None:
            return engine.play(board, chess.engine.Limit(time=0.3)).move
        return P.KeyboardMoves(self.input, self.out).ask(board, "Robot's move (SAN/UCI): ")

    def play_game(self, board=None, engine=None, max_moves=200, confirm_human=True, offsets_fn=None):
        board = board or chess.Board()
        robot = chess.BLACK if self.cfg.robot_color == "black" else chess.WHITE
        reports = []
        for _ in range(max_moves):
            if board.is_game_over():
                break
            if board.turn == robot:
                mv = self.pick_robot_move(board, engine)
                if mv is None:
                    break
                rep = self.robot_move(board, mv, offsets_fn(board, mv) if offsets_fn else None)
                reports.append(rep)
                if self.mode == FULL and rep.verified is False:
                    self.out("STOP: the board does not match the plan. Fix the pieces by hand, then restart.")
                    break
                board.push(mv)
            else:
                before = self._frame("overhead")
                mv = self.read_human_move(board, before, confirm_human)
                if mv is None:
                    break
                board.push(mv)
        return board, reports

    # ---- wrist-guided grasp refinement -------------------------------------------------------------
    def pickup_squares(self, board, mv):
        out = []
        if board.is_capture(mv) and not board.is_en_passant(mv):
            out.append(chess.square_name(mv.to_square))
        if board.is_en_passant(mv):
            out.append(chess.square_name(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))))
        out.append(chess.square_name(mv.from_square))
        if board.is_castling(mv):
            rf, _ = self.twin.player._rook_squares(board, mv)
            out.append(rf)
        return out

    def _piece_h(self, typ):
        """Piece height (m) from the layout's own piece set: the camera-measured one on this rig, not the default."""
        from ik_chess.geometry import PIECE_SETS
        L = self.twin.L
        return PIECE_SETS[L.piece_set][typ]["h"] * L.piece_scale

    def wrist_offsets(self, board, mv):
        """Hover over every square we will pick from, look with the wrist camera and locate the piece. Returns
        {square: (x, y)} for the squares where the locator was confident; others fall back to the model centre.
        Placement is NOT refined (it relies on the board model)."""
        from . import refine as R
        from .twin import PROFILES
        cam = self.rig.get("wrist")
        if cam is None or self.mount is None or self.wrist_K is None and getattr(cam, "undistort", None) is None:
            self.out("  wrist refinement requested but the wrist camera, hand-eye or K is missing: using the board model")
            return None
        K = self.wrist_K if self.wrist_K is not None else cam.undistort.newK
        offsets = {}
        for sq in self.pickup_squares(board, mv):
            pc = board.piece_at(chess.parse_square(sq))
            if pc is None:
                continue
            self.hover_squares(board, [sq])
            self.estop.check()
            q = self.q_now()
            xy, info = R.locate_piece(cam.latest(), self.cam_pose(q[:5]), K,
                                      self.twin.L.square_xy(sq), self.twin.L.square, self.twin.L.board_top,
                                      self._piece_h(chess.piece_name(pc.piece_type)))
            self.out(f"  wrist refine {sq}: {'offset %.1f mm' % info.get('offset_mm', 0) if xy is not None else 'rejected: ' + info.get('why', '?')}")
            self.event("wrist_refine", square=sq, accepted=xy is not None, **{k: v for k, v in info.items() if k != "why"})
            if xy is not None:
                offsets[sq] = xy
        return offsets or None

    # ---- end of session ----------------------------------------------------------------------------
    def finish(self, board=None):
        """Normal end: validated move back to the ready pose, then ask before releasing torque (the arm falls)."""
        if self.driver is None:
            return
        try:
            self.go_home(board)
        except Exception as e:           # never release after a problem
            self.out(f"could not return to the ready pose ({e}); torque stays ON")
            return
        if not self.cfg.confirm_real:
            self.out("done; torque stays ON (the arm holds its rest pose)")
            return
        if self.input("Support the arm with your hand. Release torque now (arm goes limp)? [y/N] ").strip().lower().startswith("y"):
            self.driver.torque_off()
            self.out("torque released")

    def close(self):
        """Disconnect. NEVER cuts torque (an aborted arm keeps holding its pose); see finish()."""
        self.estop.close()
        if self.driver is not None:
            self.driver.close()
        for c in self.rig.values():
            c.close()
        if self.rec:
            self.rec.close()
