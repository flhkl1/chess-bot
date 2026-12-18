"""The twin: the unmodified sim planner (ik_chess.player.Player / motion.Skills on a MuJoCo SimWorld) used as a
trajectory generator. Nothing here touches hardware. Each `plan_*` returns a `Plan`: the joint command at every
20 ms tick, plus checkpoints where the replay must look at the real jaw before going on."""
from __future__ import annotations

import copy
import os
import time
from dataclasses import dataclass, field

import chess
import numpy as np

from . import paths  # noqa: F401
from .boardlayout import layout_from_board_model
from ik_chess import arm as _arm  # noqa: E402
from ik_chess.geometry import PROFILES  # noqa: E402,F401
from ik_chess.motion import MIN_CLEAR, TRAVEL_LADDER, YAWS, Fail, Skills  # noqa: E402
from ik_chess.player import MoveResult, Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402

G_CLOSED = -0.17
PRE_CLOSE_S = 0.5            # s of plan time the arm holds still at the grasp pose before the jaw closes
RELEASE_SLIDE = 0.003        # m the fixed pad slides away from a released piece before the arm goes up
_ORIG_LO, _ORIG_HI = _arm.PRISTINE_LO, _arm.PRISTINE_HI      # the import-time range (not whatever an earlier build left in LO / HI): narrowing is idempotent (#335)


def narrow_planner_limits(lo5, hi5, margin_rad, base=None):
    """The planner's IK clips to ik_chess.arm.LO/HI (shared arrays). Narrow them IN PLACE so planned poses stay inside
    the arm's real range minus a margin (the safety layer would otherwise reject any plan that touches the stops).
    `base` = (lo, hi): the ARM-SPECIFIC planning range that the world build just set (scene.apply_joint_limits: the long arm's powered lift range -55..+75 deg); the default, the import-time
    range, silently threw that away (#407: planner floor -55.9 instead of -55, ceiling 100 instead of 75 unless the config repeated it)."""
    blo, bhi = (_ORIG_LO, _ORIG_HI) if base is None else base
    _arm.LO[:] = np.maximum(blo, lo5) + margin_rad
    _arm.HI[:] = np.minimum(bhi, hi5) - margin_rad


@dataclass
class Plan:
    name: str
    traj: np.ndarray                       # (N, 6) rad, one row per tick (dt seconds)
    dt: float
    checkpoints: list = field(default_factory=list)    # (tick index, planned squeezed jaw angle, label)
    ok: bool = True
    why: str = ""
    result: MoveResult | None = None
    plan_s: float = 0.0
    refined: dict = field(default_factory=dict)
    clear_m: np.ndarray | None = None      # planned clearance (m, floor included) at every tick; NaN where the planner did not check (grasp closes, settles)
    clear_pred_m: np.ndarray | None = None  # planned clearance of the servo-model-PREDICTED path (droop + lag), per tick; None unless cfg.predicted_clearance
    clearance: dict | None = None         # #232: the planner's closest approach to a piece not in the move, per path kind, and the clearance-search alternatives tried (clearance_report)
    kinds: list | None = None             # planner segment kind per tick (move / park = free space; approach, carry, retreat, press = near pieces): the hold trim runs in free space only

    @property
    def duration_s(self):
        return len(self.traj) * self.dt

    def summary(self) -> str:
        n = len(self.traj)
        s = f"{self.name}: {'OK' if self.ok else 'FAILED (' + self.why + ')'}; {n} ticks = {self.duration_s:.1f} s planned"
        if n:
            s += f", {len(self.checkpoints)} grasp checkpoint(s), planned in {self.plan_s:.1f} s"
        return s


CLEARANCE_TARGET_MM = 5.0        # motion.PREF_CLEAR: the real arm's tracking error is millimetres (SERVO_FIT.md)


def clearance_report(mo, result=None):
    """#232: per move, the planner's closest approach (mm) to a piece that is not the one being handled, per path kind (approach / carry / retreat ...; Motion.clear_log), and the alternatives the
    clearance search tried on grasps and put-downs that kept less than the target to their neighbours (Motion.clear_alts)."""
    kinds = {}
    for k, mm in mo.clear_log:
        kinds[k] = min(mm, kinds.get(k, 1e9))
    worst = min(kinds.items(), key=lambda kv: kv[1], default=(None, float("nan")))
    return dict(target_mm=CLEARANCE_TARGET_MM, min_mm=worst[1], kind=worst[0], by_kind=kinds, alternatives=[dict(a) for a in mo.clear_alts])


def clearance_lines(plan):
    """Log lines for plan.clearance: the closest approach, what the search tried, and a WARNING (log only, never a stop: the user prefers watching it fail) under the target."""
    c = getattr(plan, "clearance", None)
    if not c or c.get("min_mm") is None or c["min_mm"] != c["min_mm"]:
        return []
    out = [f"  clearance: closest approach to a neighbour {c['min_mm']:.2f} mm in the {c['kind']} (per kind: " + ", ".join(f"{k} {v:.1f}" for k, v in c["by_kind"].items()) + f"; target {c['target_mm']:g} mm)"]
    for a in c["alternatives"]:
        out.append(f"  clearance search {a['kind']} {a['piece']}: default {a['tried'][0]['nb_mm']} mm -> {a['nb_mm']} mm with '{a['chosen']}' (tried: " + "; ".join(f"{t['name']} {t['nb_mm']}" for t in a["tried"][1:]) + ")")
    v = c.get("verified")
    if v:
        out.append(f"  clearance search verified on the executed stream: kept the {v['kept']} plan ({v['why']}); searched {v['searched_mm']} mm, plain {v['plain_mm']} mm")
    if c["min_mm"] < c["target_mm"]:
        out.append(f"  WARNING clearance {c['min_mm']:.2f} mm < {c['target_mm']:g} mm in the {c['kind']}: planned anyway (log only); the arm's tracking error is millimetres")
    return out


def choose_not_worse(searched, plain, measure_fn, target_mm=CLEARANCE_TARGET_MM, slack_mm=0.05):
    """#232: the clearance search improves a grasp or put-down locally; the rest of the move (carry, release, retreat) follows from it and can come out closer to a piece than the plain plan
    (game 1 O-O: 3.91 mm to 0.74 mm at the release). Keep the searched plan only if, measured planner-independently on every tick of the executed stream, its closest approach is not smaller than
    the plain plan's overall AND in every phase it does not fall below min(the plain plan's closest approach in that phase, target). Otherwise keep the plain plan. A searched plan that does not plan
    at all never replaces a plain one that does. `measure_fn(plan) -> dict(non_min_mm, non_by_phase)`; the choice is recorded in plan.clearance['verified']."""
    if not searched.ok or not len(searched.traj):
        chosen, why, m0, m1 = plain, "the searched plan did not plan", None, None
    elif not plain.ok or not len(plain.traj):
        chosen, why, m0, m1 = searched, "the plain plan did not plan", None, None
    else:
        m1, m0 = measure_fn(searched), measure_fn(plain)
        worse = [ph for ph, v in m0["non_by_phase"].items() if m1["non_by_phase"].get(ph, 1e9) < min(v, target_mm) - slack_mm]
        if m1["non_min_mm"] >= m0["non_min_mm"] - slack_mm and not worse:
            chosen, why = searched, "not worse in any phase"
        else:
            chosen, why = plain, f"the search made {'phase ' + ', '.join(worse) if worse else 'the closest approach'} worse"
    c = dict(chosen.clearance or {})
    c["verified"] = dict(kept="searched" if chosen is searched else "plain", why=why, searched_mm=None if m1 is None else m1["non_min_mm"], plain_mm=None if m0 is None else m0["non_min_mm"],
                         searched_by_phase=None if m1 is None else m1["non_by_phase"], plain_by_phase=None if m0 is None else m0["non_by_phase"])
    if chosen is plain:
        c["alternatives"] = []                   # nothing the search found is in the plan that runs
        c["rejected_alternatives"] = (searched.clearance or {}).get("alternatives", [])
    chosen.clearance = c
    return chosen


class RecSkills(Skills):
    """Skills that logs the jaw-closing checkpoint (the twin's stall angle) into the plan."""
    rec: list
    ckpts: list

    def _close(self, g_open, rate=0.6):
        # hold still before closing: the real servos trail the plan (2-3 mm at x0.25 on 2026-11-21, more at full
        # speed), and the planner itself waits only 50 ms; the jaw must close where the arm IS, not where it is going
        self.srv.wait(PRE_CLOSE_S)
        hold = super()._close(g_open, rate)
        if hold is not None:
            self.ckpts.append((len(self.rec) - 1, float(hold), f"grasp {self.held or ''}".strip()))
        return hold

    grasp_frac: dict = {}

    def spec(self, n):
        """As the simulator's, except the grasp (TCP) height of the types in `grasp_frac`: a fraction of the piece's
        (measured) height. The simulator's table was tuned on its own pieces; on the real ones it closed the pads on
        the queen's rounded crown (0.80; slipped out and fell, 15:17) and on the pawn's head with the tapered finger
        tips (0.83; squeezed out, 16:20). Rig values: queen 0.6, pawn 0.7 (the lowest that still places in the twin)."""
        typ, gh, rg, hh = super().spec(n)
        f = self.grasp_frac.get(typ)
        if f is None:
            return typ, gh, rg, hh
        from ik_chess.pieces import radius_at
        L = self.w.L
        gh = f * hh + self.gh_bump
        return typ, gh, radius_at(typ, gh, L.piece_scale, L.piece_set), hh

    def place(self, target_xy, where=None, target_label=None):
        """Set the piece down as the simulator's skill does, but leave it differently. The base skill queues the
        retreat (the place column reversed, re-tilting on the way up) DEFERRED, blended into the next transport; on
        the real arm that blend dipped the TCP 7 mm right after the release and gravity added 10 mm (P=16 servos
        overshoot downward), so the jaw swept back through the piece and dragged it off centre (2026-11-21 15:47 and
        16:01). Here: slide the fixed pad RELEASE_SLIDE straight away from the piece at the release height, then go
        straight up at a constant tilt to the column top, as its own segment."""
        plan = super().place(target_xy, where, target_label)
        if os.environ.get("IK_RELEASE", "slide") == "ours":            # diagnosis switch: keep the base skill's own (deferred, blended) retreat
            self.release_retreat = "base skill (IK_RELEASE=ours)"
            return plan
        self._pq.clear()                                     # drop the deferred, blended retreat
        self._pc.clear()
        qs, g = plan["qs"], plan["g_open"]
        # start from where the arm IS (after the release) with ITS tilt and heading: re-solving the place pose with
        # the plan's nominal tilt (8 deg vs the actual 16 at a2) picked another arm configuration and the move between
        # them swung the arm halfway home and back (wrist flex 131 deg; the safety check refused it)
        q_bot = np.asarray(self.q_now()[:5], float)
        p_bot = self.kin.fk(q_bot)[0].copy()
        tilt, yaw = self.kin.tilt_yaw_deg(q_bot)
        z_top = float(self.kin.fk(np.asarray(qs[0], float))[0][2])
        j = np.array([np.cos(yaw), np.sin(yaw), 0.0])        # TCP = piece + (r + margin) j: +j moves the pad away
        p_side = p_bot + RELEASE_SLIDE * j
        side = self.ik_path(self.line(p_bot, p_side, 4), [yaw] * 4, [tilt] * 4, q_bot)
        up = None
        if side is not None:
            pts = self.line(p_side, np.array([p_side[0], p_side[1], max(z_top, p_side[2] + 0.04)]))
            up = self.ik_path(pts, [yaw] * len(pts), [tilt] * len(pts), side[-1], adapt=True)
        # same arm configuration as at the release (first step tiny), and no jumps on the way up (a configuration flip
        # is tens of degrees; at full reach one 8 mm waypoint step is ~7 deg, normal)
        steps = np.abs(np.diff(np.array([q_bot] + (side or []) + (up or [])), axis=0)).max(1) if up is not None else None
        smooth = steps is not None and steps[0] < 0.05 and steps.max() < 0.25
        if smooth and self.check_leaving(self.with_g(side + up, g)) >= MIN_CLEAR:
            self._go(self.with_g(side, g))               # TWO segments, each rest-to-rest: one blended trajectory rounded the corner between the slide and the lift and dipped the TCP (0.5 mm in the sim, amplified ~3x on the real arm by gravity)
            self._go(self.with_g(up, g))
            self.release_retreat = "slide + straight up"
        else:
            self._go(self.with_g(qs[::-1], g))               # fallback: the place column reversed, not blended
            self.release_retreat = "column (fallback)"
        self.srv.wait(0.15)
        return plan


class Twin:
    def __init__(self, cfg, board_model, robot_color=None, seed=0, hw_limits=None):
        # the parking pose is shared by planner, session and safety: set it in place, first. A config without home_q_deg gets the planner's own pristine HOME_Q (scene.apply_joint_limits then sets it per arm), never the previous Twin's
        # parking pose (#335: a rig with wrist flex -1.744 left behind made every go-home of the next Twin leave its +-1.66 range)
        if cfg.home_q_deg is not None:
            _arm.HOME_Q[:] = np.radians(np.asarray(cfg.home_q_deg, float))
            _arm.HOME_FIXED = True               # the rig names its own resting pose: scene.apply_joint_limits must not replace it
        else:
            _arm.HOME_Q[:] = _arm.PRISTINE_HOME_Q
            _arm.HOME_FIXED = False
        self.cfg = cfg
        self.bm = board_model

        self.color = robot_color or cfg.robot_color
        # this rig's jaw pads (rubber band over the printed pads since 2026-11-21 16:00): the simulator reads its pad
        # friction (scene geoms AND the time law's slip limits) from IK_JAW_MU at build time; the default 0.3 is for bare
        # printed pads, and at 0.3 the twin lost the pawn during the lift while the real rubber pads hold it
        mu = (cfg.setup or {}).get("jaw_mu")
        self._jaw_mu = None if mu is None else str(float(mu))
        with self._own_jaw_mu():                     # scoped: another twin (a test, another rig) keeps its own value
            self._build(cfg, board_model, robot_color, seed, hw_limits)

    def _own_jaw_mu(self):
        """This twin's pad friction in IK_JAW_MU while it builds its scene or plans (the time law reads it at call
        time), and the previous value back afterwards: the setting must not leak into other twins in the process."""
        import contextlib

        @contextlib.contextmanager
        def ctx():
            if self._jaw_mu is None:
                yield
                return
            prev = os.environ.get("IK_JAW_MU")
            os.environ["IK_JAW_MU"] = self._jaw_mu
            try:
                yield
            finally:
                if prev is None:
                    os.environ.pop("IK_JAW_MU", None)
                else:
                    os.environ["IK_JAW_MU"] = prev
        return ctx()

    def _build(self, cfg, board_model, robot_color, seed, hw_limits):
        setup = dict(cfg.setup or {})
        wh = setup.pop("wrist_housing", None)
        if wh:                      # the wrist camera's housing + bracket, placed by the measured hand-eye (wrist_housing.py)
            from .wrist_housing import contact_geoms, housing_geoms, housing_mass
            setup["wrist_geoms"] = housing_geoms(cfg.hand_eye, wh)
            setup["wrist_contacts"] = contact_geoms(cfg.hand_eye, wh)      # the real plate + lens as physics solids; the envelope above stays planner-only
            setup["wrist_mass"] = housing_mass(cfg.hand_eye, wh)
        self.L = layout_from_board_model(board_model, self.color, setup, cfg.arm)
        self.grasp_report, self._gh_override = self._choose_grasp_heights(cfg)
        self.grasp_heights_line = "grasp heights (mm; source): " + ", ".join(f"{t} {1000 * r['height_m']:.1f} ({r['source']}{'' if r['ok'] else ', steep contact!'}{'' if 'profile_choice_m' not in r else ', profile band says %.1f' % (1000 * r['profile_choice_m'])})" for t, r in self.grasp_report.items()) if self.grasp_report else "grasp heights: the planner's table"
        self._rng0 = None
        self.w = SimWorld(self.L, seed=seed, offset_frac=0.0, arm=cfg.arm, jaw_mu=(None if self._jaw_mu is None else float(self._jaw_mu)))      # per-world friction: the jaw geoms and the time law read THIS value
        self._widen_ranges_to_parking()
        if cfg.arm == "stock":
            # real stock servos: overload (80 % of stall for 200 ms) switches that joint's torque OFF (Unloading_Condition includes overload), so the time law plans to at most 0.6 of stall, never at the 0.8 threshold
            self.w.srv._tm = _arm.TorqueModel(self.w.m, self.w.meta, 0, frac=min(_arm.TORQUE_FRAC, 0.6))
        # the real runner parks at HOME_Q on EVERY rig (the team's home_q_deg when the config names one, else the planner's HOME_Q): Session.home, at_home, plan_to_rest, the parking band, the joint limits and the
        # workspace box are all built around it. The world's own park_q / home_q default to a precomputed IMAGING pose (arm out of the overhead camera's view; for the 30.9 mm long-arm layout the TCP sits at
        # 0.50 m, above the 0.40 m box), which made every go-home / park leg of a long-arm session climb out of the box and be refused (#191: 10 of 16 test_session tests red). The sim's own games still use the imaging pose.
        self.w._park_q = [_arm.HOME_Q.copy() for _ in range(self.w.nrob)]
        self.w._home_q = None
        self.srv, self.kin = self.w.srv, self.w.kin
        if getattr(cfg, "predicted_clearance", False):
            from .servo_model import predicted_measured
            from .servo_model import tracking_params
            trk = tracking_params(getattr(cfg, "servo_model", "dir_gain"))
            self.srv.pred_stream_fn = lambda Q: predicted_measured(Q, self.srv.dt, self.sag.gravity_torque, tracking=trk)
        self.rec: list = []
        self.mo = RecSkills(self.w, 0, speed=1.0, grasp_heights=(self._gh_override if (self._gh_override or self.cfg.setup.get("grasp_height") == "table" or self.grasp_report) else "auto"))      # no profile chooser result and no table request: the core chooser's own "auto" (real-size sets); an empty dict would silently mean the table
        self.mo.pad_centre = bool((self.cfg.setup or {}).get("pad_centre", False))          # #555: the along-pad slide predicted from the twin's servo model; real-arm plans do not get it unless the config opts in
        hf = (self.cfg.setup or {}).get("home_floor") or {}          # go_home's floor, this rig's expected sag over the board model (#542): sag0 + sag x (reach / 0.436 m)^2
        if "sag_mm" in hf:
            self.mo.home_floor_sag = float(hf["sag_mm"]) / 1000.0
        if "sag0_mm" in hf:
            self.mo.home_floor_sag0 = float(hf["sag0_mm"]) / 1000.0
        z_box = float(self.cfg.workspace_z_m[1]) - 0.010                # go_home keeps the TCP 10 mm under the workspace box's top (the safety layer refuses a plan above it)
        self.mo.tcp_under_ceiling = lambda qs: max(float(self.tcp_of(np.asarray(q, float)[:5])[2]) for q in qs) <= z_box
        if "place_top_relative" in (self.cfg.setup or {}):              # the place column's top over the board, not over z = 0 (#542: the corrected board model sits 57.5 mm up)
            self.mo.place_top_rel = bool(self.cfg.setup["place_top_relative"])
        self.mo.grasp_frac = {t: float(f) for t, f in ((cfg.setup or {}).get("grasp_h_frac") or {}).items()}
        self.mo.rec, self.mo.ckpts = self.rec, []
        self.mo.single_attempt = True          # #336 (a): a miss ends the offline plan; a retry re-slid onto the pawn the first close had pushed (stale camera position) and moved it 16-19 mm. The real Session re-looks and re-plans after an abort.
        self.rec_clr: list = [np.nan]
        self.rec_clr_pred: list = [np.nan]
        self.rec_kind: list = ["move"]
        self.srv.hooks.append(lambda s: (self.rec.append(s.q_cmd.copy()), self.rec_clr.append(getattr(s, "cur_clr", np.nan)), self.rec_kind.append(getattr(self.mo, "_kind", "move")), self.rec_clr_pred.append(getattr(s, "cur_clr_pred", np.nan))))
        self.player = Player(self.w, self.mo, mode="wrist", refiner=self._refiner)
        self._offsets: dict = {}
        m = self.w.m
        jn = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
        def jnt(j):
            try:
                return m.joint(f"r0_{j}")           # the planner's model prefixes joints with the robot index
            except KeyError:
                return m.joint(j)
        plan_lo, plan_hi = _arm.LO.copy(), _arm.HI.copy()      # THIS arm's planning range as the world build just set it (long arm: lift -55..+75 deg, scene.apply_joint_limits)
        self.jlo, self.jhi = (np.array(a, float) for a in self.w.srv.strict_range)      # the model's own range, NOT the band widened for the parking pose (the planner and the safety limits must not use the band)
        if hw_limits is not None:
            self.jlo, self.jhi = np.maximum(self.jlo, hw_limits[0]), np.minimum(self.jhi, hw_limits[1])
            out = [f"{n} {np.degrees(h):+.1f} (servo range {np.degrees(lo_):+.1f}..{np.degrees(hi_):+.1f})" for n, h, lo_, hi_ in zip(jn, _arm.HOME_Q[:5], hw_limits[0], hw_limits[1])
                   if h < lo_ - np.radians(1.0) or h > hi_ + np.radians(1.0)]
            if out:      # the limits are widened to keep the parking pose legal (below): a pose the servos cannot reach would be commanded anyway (2026-12-03, long arm: elbow 85 vs its 78.2 stop, cross-track abort)
                raise ValueError("home_q_deg is outside the arm's calibrated range, the servos cannot reach it: " + ", ".join(out) + " (planner frame, deg; joint residuals applied)")
        if cfg.wrist_roll_max_deg is not None:     # game 1 (2026-11-21): roll +1.4..+2.1 near rank 8 put the wrist camera
            self.jhi[4] = min(self.jhi[4], np.radians(cfg.wrist_roll_max_deg))     # housing into the shoulder; planner + safety
        if cfg.shoulder_lift_max_deg is not None:   # #300: the long follower's folded corner; planner + safety
            self.jhi[1] = min(self.jhi[1], np.radians(cfg.shoulder_lift_max_deg))
        if cfg.arm != "stock":                      # the powered limits of the long arm (lift -55..+75 deg) bind the safety layer too, not only the planner (#407)
            self.jlo[1], self.jhi[1] = max(self.jlo[1], plan_lo[1]), min(self.jhi[1], plan_hi[1])
        if cfg.shoulder_lift_min_deg is not None:   # Jack's long follower: the spring bows below about -20 deg; planner + safety
            self.jlo[1] = max(self.jlo[1], np.radians(cfg.shoulder_lift_min_deg))
        narrow_planner_limits(self.jlo, self.jhi, np.deg2rad(cfg.joint_margin_deg + cfg.planner_margin_deg), base=(plan_lo, plan_hi))
        wsm = cfg.wrist_stop_margin_deg if cfg.arm == "stock" else 0.0        # the wrist stop margin is for the stock arm (the long arm's wrist limits are its own design)
        wm = np.deg2rad(max(0.0, (wsm + 1.0 - cfg.joint_margin_deg - cfg.planner_margin_deg) if wsm else 0.0))      # wrist_flex: the PLANNER keeps wrist_stop_margin_deg + 1 deg from the stop (the +1 absorbs the smoothing overshoot), the executor refuses anything nearer than wrist_stop_margin_deg (IK clips to these arrays)
        _arm.LO[3] += wm
        _arm.HI[3] -= wm
        lo0, hi0 = self.w.srv.strict_range
        lo0, hi0 = lo0.copy(), hi0.copy()
        lo0[3] = max(lo0[3], self.jlo[3]) + np.deg2rad(wsm)
        hi0[3] = min(hi0[3], self.jhi[3]) - np.deg2rad(wsm)
        self.w.srv.strict_range = (lo0, hi0)       # the executor refuses a stream that goes nearer than this to the wrist stop (except the parking start / end)
        # the planner's parking pose HOME_Q (folded over the base) sits on the shoulder-lift stop: keep it inside the safety limits
        self.jlo = np.minimum(self.jlo + np.deg2rad(0), _arm.HOME_Q[:5] - 0.004)
        self.jhi = np.maximum(self.jhi, _arm.HOME_Q[:5] + 0.004)
        # #442: the stream the executor emits is clamped to `strict_range` (the model's range, 95 deg on the wrist) while the SAFETY layer rejects anything past jlo/jhi minus joint_margin_deg (94 deg): a
        # smoothing-spline overshoot of 0.13 deg at a pose that sits on the planner's own limit (the long arm's ready pose: wrist_flex 93.89) became 94.018 > 93.9998 and the whole plan was rejected.
        # Clamp to the same bounds the safety layer uses (Limits.from_config), so no stream can leave them. Poses inside the limits are untouched.
        _m = np.deg2rad(cfg.joint_margin_deg)
        _slo, _shi = self.w.srv.strict_range
        _lo_s = np.minimum(self.jlo + _m, _arm.HOME_Q[:5] - 0.004)        # as Limits.from_config(keep_inside=HOME_Q): the parking pose stays legal
        _hi_s = np.maximum(self.jhi - _m, _arm.HOME_Q[:5] + 0.004)
        self.w.srv.strict_range = (np.maximum(np.asarray(_slo, float), _lo_s), np.minimum(np.asarray(_shi, float), _hi_s))

    def _choose_grasp_heights(self, cfg):
        """Per-type grasp height from the measured radius profile (ONE chooser, `ik_chess.grasp_height`; the real profile convention): the whole pad contact inside a band of |slope| < 8 deg, nearest the preferred height.
        `setup.grasp_h_pref` (this rig's preferred fraction of the piece height per type) only steers the choice; an explicit `setup.grasp_h_frac` wins for its type (RecSkills.spec); `setup.grasp_height: "table"` keeps the
        planner's table. Needs measured profiles (`setup.piece_profiles`). Returns (report, {type: height_m}); nothing process-global is touched: the heights go to this world's planner (`Motion.gh_override`)."""
        setup = cfg.setup or {}
        from ik_chess import motion as _mo
        from ik_chess.geometry import PIECE_SETS as _PS
        table = dict(_mo.GRASP_H)
        for t, f in {**(setup.get("grasp_h_pref") or {}), **(setup.get("grasp_h_frac") or {})}.items():
            table[t] = float(f) * _PS["kripner"][t]["h"]
        if setup.get("grasp_height", "auto") == "table" or not setup.get("piece_profiles"):
            fr = {**(setup.get("grasp_h_pref") or {}), **(setup.get("grasp_h_frac") or {})}      # the planner's table, with the rig's fractions of the piece height where it names them (no profile chooser)
            return {}, {t: float(f) * _PS[self.L.piece_set][t]["h"] for t, f in fr.items()}
        from ik_chess.grasp_height import choose_all, overlap_slope, profile_samples, segment_slopes
        pset = self.L.piece_set
        kr = _PS["kripner"]
        pref = {}
        for t in kr:
            g = table[t] * _PS[pset][t]["h"] / kr[t]["h"]                 # what spec() would give at piece_scale 1 ...
            pref[t] = g - (0.013 if t == "knight" else 0.0)                          # ... minus the knight's collar offset: the TCP height itself
        com_mm = setup.get("grasp_min_above_com_mm")          # the centre-of-mass rule (ik_chess.grasp_height): the jaw line above the piece's centre of mass, or the piece swings in the jaws
        rep = choose_all(pset, pref, float(setup.get("pad_extent_mm", 4.0)), float(setup.get("max_grasp_slope_deg", 8.0)), float(setup.get("jaw_mu", 0.3)),
                         min_above_com_mm=(None if com_mm is None else float(com_mm)))
        explicit = {t: float(f) for t, f in (setup.get("grasp_h_frac") or {}).items()}        # the team's per-type fractions of the piece height: RecSkills.spec uses them, they win wherever set
        out = {}
        for t, r in rep.items():
            r["source"] = "profile band"
            if t in explicit:
                pts, h_m = profile_samples(pset, t)
                used = explicit[t] * _PS[pset][t]["h"]
                e = float(setup.get("pad_extent_mm", 4.0)) / 2000.0
                r.update(source=f"team override grasp_h_frac {explicit[t]:g} x h", profile_choice_m=r["height_m"], height_m=used,
                         slope_deg=overlap_slope(segment_slopes(pts), used - e, used + e))
                r["ok"] = r["slope_deg"] < float(setup.get("max_grasp_slope_deg", 8.0))
                r["friction_margin_deg"] = float(np.degrees(np.arctan(float(setup.get("jaw_mu", 0.3))))) - r["slope_deg"]
                continue
            out[t] = r["height_m"]
        return rep, out

    def _widen_ranges_to_parking(self):
        """The team's parking pose (calib home_q_deg: wrist_flex -105.2 deg) lies beyond the URDF range of the sim's joints (+-95.1 deg): the arm really rests there, so a plan that STARTS there is legal.
        Widen the model's joint range just enough to contain HOME_Q (+0.004 rad) before the planner and its collision copy are built; no other limit moves."""
        m = self.w.m
        lo0, hi0 = [], []
        for k, name in enumerate(["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]):
            try:
                j = m.joint(f"r0_{name}")
            except KeyError:
                j = m.joint(name)
            lo, hi = m.jnt_range[j.id]
            lo0.append(float(lo)); hi0.append(float(hi))
            h = float(_arm.HOME_Q[k])
            if self.cfg.home_q_deg is not None:         # widen only for a rig with its own parking pose
                m.jnt_range[j.id] = [min(lo, h - 0.004), max(hi, h + 0.004)]
        self.w.srv.strict_range = (np.array(lo0), np.array(hi0))      # the widened band is for the parking start / end only (arm.band_violation)

    # -- helpers ---------------------------------------------------------------------------------
    def tcp_of(self, q5):
        """TCP in the REAL robot frame (the safety layer's workspace box and floors are defined there): the scene is rotated by the board tilt, so map back."""
        p = self.kin.fk(np.asarray(q5, float)[:5])[0].copy()
        return self.from_scene(p)

    def plane_slope(self):
        """(slope_x, slope_y, cx, cy) of the board plane in the real frame (None for a flat board or the flat baseline mode): height change per metre."""
        if not self.L.scene_tilt:
            return None
        n = np.asarray(self.bm.normal, float)
        return (float(-n[0] / n[2]), float(-n[1] / n[2]), float(self.L.center[0]), float(self.L.center[1]))

    def floor_extra(self):
        """(x, y) in the REAL frame -> the measured surface's height above the board plane there (m); None for a flat board. The real xy is mapped to the scene by the board tilt
        (about 1 mm of xy error for the nov21 2.7 deg tilt, negligible against the surface)."""
        S = self.L.surface
        if S is None or S.is_flat:
            return None
        if not self.L.scene_tilt:
            return lambda xy: float(S.residual(np.asarray(xy, float)[:2]))
        R = np.asarray(self.L.scene_tilt, float).reshape(3, 3)
        C = np.asarray(self.L.tilt_center, float)
        return lambda xy: float(S.residual((C + R @ (np.array([xy[0], xy[1], C[2]]) - C))[:2]))

    def from_scene(self, p):
        L = self.L
        if not L.scene_tilt:
            return p
        R = np.asarray(L.scene_tilt, float).reshape(3, 3)
        C = np.asarray(L.tilt_center, float)
        return C + R.T @ (np.asarray(p, float) - C)

    @property
    def sag(self):
        from .sag import SagModel
        if getattr(self, "_sag", None) is None:
            g = self.cfg.sag_gain_rad_per_nm
            self._sag = SagModel(self, g if len(g) == 5 else (0.0,) * 5, getattr(self.cfg, "sag_fit_camera_kg", 0.0))
        return self._sag

    def points_of(self, q5):
        """(K, 3) m: the TCP and the centre of every distal geom (jaws, wrist, housing, camera: everything from the wrist-roll body down) at joint angles q5. The replayer's
        pacing deviation is the largest distance any of these points is from where the plan puts it."""
        import mujoco
        cl = self.mo.cl
        if not hasattr(self, "_pd"):
            self._pd = mujoco.MjData(cl.pm)
            self._pd.qpos[:] = self.w.d.qpos
        rb = cl.rb
        for a, v in zip(rb["qadr"][:5], np.asarray(q5, float)[:5]):
            self._pd.qpos[a] = v
        mujoco.mj_kinematics(cl.pm, self._pd)
        return np.vstack([self._pd.site_xpos[rb["site"]][None], self._pd.geom_xpos[cl.distal_g]])

    def _refiner(self, player, name, c):
        """The planner's 'where does the piece really stand' hook: it unpacks (xy, score) and re-plans the descent on xy
        when the score passes its threshold. Until 2026-11-21 17:20 this returned the bare xy, which unpacked as
        est = x, score = y: a '238 mm shift' that the planner rejected, so EVERY grasp was planned at the square centre
        and the cameras' measured positions were never used (the queen, 2-4 mm off centre, still worked; a pawn 6 mm
        off was missed). Measured position -> score 1; none -> the believed centre with score 0 (no refinement)."""
        sq = self.L.square_of_xy(c)
        if sq in self._offsets:
            return np.asarray(self._offsets[sq], float), 1.0
        return np.asarray(c, float), 0.0

    def _begin(self, q_start, board, stash=False):
        """Twin state := real state. Pieces at their square centres (or refined positions), arm at the measured pose."""
        q_start = np.asarray(q_start, float)
        # #330: a plan must be a function of its own inputs. What survived the previous plan was the WORLD's dynamic state and RNG: w.d.qvel / qacc / qacc_warmstart residuals (about 1e-10),
        # the simulation clock, and the generator that setup() draws every piece's start yaw from (it advanced by one set-up per plan). Those made a twin's later plans differ from its first by
        # 1e-4..1e-3 rad, and in a marginal grasp flip the outcome (the +2 mm pawn: first plan 'jaw closed on nothing', the second one fine). Reset them before anything is placed.
        if self._rng0 is None:
            self._rng0 = copy.deepcopy(self.w.rng.bit_generator.state)       # the generator as the FIRST plan finds it (after Twin.__init__'s own set-up draws): every later plan restarts from here
        self.w.rng.bit_generator.state = copy.deepcopy(self._rng0)
        d = self.w.d
        d.qvel[:] = 0.0
        d.qacc[:] = 0.0
        d.qacc_warmstart[:] = 0.0
        d.time = 0.0
        self.srv.set_pose(q_start)
        self.player.reset(board)
        if stash:          # empty-board hover tests: set the full position up (the planner's setup cannot park 30+ absent pieces), then move every body far away
            for n, name in enumerate(self.w.names):
                self.w.put(name, (2.0 + 0.1 * (n % 8), 2.0 + 0.1 * (n // 8)), 0.0)
        for sq, name in self.player.sq2name.items():
            if sq in self._offsets:
                self.w.put(name, self._offsets[sq], 0.0)
        # the planner aims at, and chooses its grasp heading for, where the cameras measured each piece (Player.estimate reads w.perceived), not at the square centre: a heading picked for the
        # centre cannot be changed after the hover (the bridge to another heading is over 0.6 rad), and one whose fixed-pad slide meets a neighbour for the measured position left the pad ~6 mm
        # off the piece (e7e5, pawn 2 mm toward f7). Margin 0: these are the best estimates (the real runner's contact guard and clearance use them as they are).
        self.w.perceived = {self.player.sq2name[sq]: (float(xy[0]), float(xy[1]), 0.0) for sq, xy in self._offsets.items() if sq in self.player.sq2name} or None
        import mujoco
        mujoco.mj_forward(self.w.m, self.w.d)
        self.srv.set_pose(q_start)
        self.rec.clear()
        self.rec_clr[:] = []
        self.rec_clr_pred[:] = []
        self.rec_kind[:] = []
        self.mo._pq, self.mo._pc = [], []        # nothing queued by an earlier plan survives into this one
        self.mo.ckpts.clear()
        self.mo.clear_alts = []
        self.rec.append(self.srv.q_cmd.copy())
        self.rec_clr.append(np.nan)
        self.rec_clr_pred.append(np.nan)
        self.rec_kind.append("move")
        # #330 (Skills half): a plan that fails inside _pick leaves the grasp-search state behind (gh_bump stays at the last, highest bump tried and spec() reads it at the top of the next _pick; focus, _kind,
        # est_xy, _placed and the _reach cache likewise). Put each back to what Motion.__init__ gives a fresh Skills.
        self.mo.gh_bump, self.mo.focus, self.mo._kind, self.mo.est_xy, self.mo._placed, self.mo._reach = 0.0, None, "move", None, None, {}
        self.mo.held = None
        self.mo.at_home = bool(np.abs(q_start[:5] - _arm.HOME_Q[:5]).max() < 0.05)

    def _finish(self, name, t0, ok=True, why="", result=None) -> Plan:
        traj = np.array(self.rec)
        if len(traj):
            traj[:, 5] = np.clip(traj[:, 5], G_CLOSED, 1.74)      # the smoothing spline overshoots the closed jaw by ~0.15 deg: the safety layer's jaw limit would refuse every move that closes it
        plan_ = Plan(name, traj, self.srv.dt, list(self.mo.ckpts), ok, why, result, time.time() - t0,
                    dict(self._offsets), np.array(self.rec_clr, float) if len(self.rec_clr) == len(self.rec) else None)
        plan_.clearance = clearance_report(self.mo, result)
        if len(self.rec_kind) == len(self.rec):
            plan_.kinds = list(self.rec_kind)
        if getattr(self.cfg, "predicted_clearance", False) and len(self.rec_clr_pred) == len(self.rec):
            plan_.clear_pred_m = np.array(self.rec_clr_pred, float)
        return plan_

    # -- poses -----------------------------------------------------------------------------------
    def ready_q(self, q_seed=None) -> np.ndarray:
        """A pose above the near edge of the board, jaws closed: where every session starts and ends."""
        if self.cfg.ready_deg:
            from arm import mapping as J
            q5, jaw = J.urdf_from_deg(np.asarray(self.cfg.ready_deg, float))
            return np.append(q5, jaw)
        return self.mo.ready_pose().copy()

    # -- plans -----------------------------------------------------------------------------------
    def _plan_move_impl(self, board: chess.Board, mv: chess.Move, q_start, offsets: dict | None = None) -> Plan:
        """Plan one full move (pick/place, capture, castling, en passant, promotion) on the twin."""
        t0 = time.time()
        self._offsets = dict(offsets or {})
        self._begin(q_start, board)
        name = f"move {mv.uci()}"
        try:
            res = self.player.play(board, mv)
        except Fail as e:
            return self._finish(name, t0, False, str(e))
        except Exception as e:     # IK/planner exceptions must never reach the arm
            return self._finish(name, t0, False, f"{type(e).__name__}: {e}")
        # the twin's `ok` also demands a clean knock check; surface its verdict
        return self._finish(name, t0, res.ok, f"{res.phase}: {res.why}" if not res.ok else "", res)

    def _plan_hover_impl(self, board: chess.Board, squares, q_start, height=None, empty=False, xy=None) -> Plan:
        """Move the closed jaw above each square at `height` (TCP above the board surface), never descending
        below it and never changing the gripper. `empty=True` plans against an empty board (so a low height is allowed).
        `xy` {square: (x, y) m}: hover over that point instead of the square centre (a piece found off centre)."""
        xy = xy or {}
        t0 = time.time()
        height = height or self.cfg.hover_height_m
        self._offsets = {}
        self._begin(q_start, chess.Board() if empty else board, stash=empty)
        g = float(np.asarray(q_start)[5])
        zb = self.L.board_top
        try:
            for sq in squares:
                pxy = np.asarray(xy[sq], float) if sq in xy else self.L.square_xy(sq)
                p = np.array([pxy[0], pxy[1], zb + height])
                # try the jaw headings closest to the present one first: starting from heading 0 made the first short
                # move from the ready pose (heading ~180) spin the wrist roll 180 deg, and the joint-space path between
                # those poses bulged (TCP +16 mm, wrist flex 98.7 deg, past its limit)
                _, _, jx = self.kin.tilt_yaw(self.mo.q_now()[:5])
                yaw_now = np.arctan2(jx[1], jx[0])
                yaws = sorted(YAWS[::6], key=lambda y: abs((y - yaw_now + np.pi) % (2 * np.pi) - np.pi))
                for tilt in (0, 8, -8, 16, 24):
                    done = False
                    for yaw in yaws:
                        # low hovers transit at the normal ladder heights and descend vertically onto the square: transiting
                        # AT a low height makes the move from the ready pose drop straight down and turn a sharp corner,
                        # which the trajectory smoothing overshoots by ~18 mm downward (2026-11-21: a 25 mm hover dipped
                        # to 5.8 mm above the board; the safety floor refused it)
                        ladder = TRAVEL_LADDER if height < TRAVEL_LADDER[0] else (height,) + TRAVEL_LADDER
                        try:
                            path = self.mo.travel(p, yaw, tilt, g, ladder, label=f"hover {sq}")
                        except Fail:
                            continue
                        self.mo._go(path)
                        self.srv.wait(0.4)
                        done = True
                        break
                    if done:
                        break
                else:
                    raise Fail("hover", f"no clear hover path to {sq}")
        except Fail as e:
            return self._finish("hover", t0, False, str(e))
        return self._finish(f"hover {' '.join(squares) if len(squares) < 6 else f'{len(squares)} squares'}", t0)

    def _plan_leave_home_impl(self, q_start, board=None) -> Plan:
        t0 = time.time()
        self._offsets = {}
        self._begin(q_start, board or chess.Board())
        try:
            self.mo.at_home = True
            self.mo.leave_home()
            self.mo.flush()            # leave_home defers its path to merge it with the next transport; as a plan of its own it must move NOW (else the path stays queued and is prepended to the next plan)
            self.srv.wait(0.2)
        except Fail as e:
            return self._finish("leave home", t0, False, str(e))
        return self._finish("leave home", t0)

    def _plan_go_home_impl(self, q_start, board=None) -> Plan:
        t0 = time.time()
        self._offsets = {}
        self._begin(q_start, board or chess.Board())
        try:
            self.mo.go_home()
        except Fail as e:
            return self._finish("go home", t0, False, str(e))
        return self._finish("go home", t0)

    def _plan_joint_move_impl(self, q_goal, q_start, board=None, name="joint move", speed=0.5, empty=False) -> Plan:
        """Straight joint-space move (rest <-> ready), collision-checked against the twin scene. `empty=True`: no
        pieces on the board (they are parked far away, as in plan_hover)."""
        t0 = time.time()
        self._offsets = {}
        self._begin(q_start, board or chess.Board(), stash=empty)
        q0, q1 = np.asarray(q_start, float), np.asarray(q_goal, float)
        n = max(2, int(np.ceil(np.abs(q1[:5] - q0[:5]).max() / 0.03)))
        samples = [q0 + (q1 - q0) * i / n for i in range(1, n + 1)]
        d = self.mo.check(samples)
        if d < MIN_CLEAR:
            return self._finish(name, t0, False, f"joint-space path within {d*1000:.1f} mm of something; teach a better ready pose")
        self.srv.follow([q1], speed)
        self.srv.wait(0.3)
        return self._finish(name, t0)

    def _plan_tcp_jog_impl(self, q_start, target_xyz, tilt=0.0, yaw=None, speed=0.15) -> Plan:
        """Small straight Cartesian move to target_xyz (touch / teach steps). IK-checked, no collision check:
        only used by the operator-driven touch steps, in slow mode, with the workspace box active."""
        t0 = time.time()
        q0 = np.asarray(q_start, float)
        self.srv.set_pose(q0)
        self.rec.clear()
        self.rec_clr[:] = []
        self.rec.append(self.srv.q_cmd.copy())
        self.rec_clr.append(np.nan)
        p0, _, j = self.kin.tilt_yaw(q0[:5])
        yaw = float(np.arctan2(j[1], j[0])) if yaw is None else yaw
        pts = self.mo.line(p0, target_xyz)
        qs = self.mo.ik_path(pts, [yaw] * len(pts), [tilt] * len(pts), q0, adapt=True)
        if qs is None:
            return self._finish("jog", t0, False, "target not reachable")
        self.srv.follow(self.mo.with_g(qs, q0[5]), speed)
        self.srv.wait(0.2)
        return self._finish("jog", t0)


from ik_chess.placement import PLACE_TOL_MM, PLACE_TRIES, replan_for_placement      # #373: the same logic as the simulator Player's `play_placed`


def _retry_for_placement(tw, plan, board, mv, q_start, offsets):
    """#322: the twin EXECUTES the plan, so the distance of the moved piece from its square centre after the release is known (MoveResult.err_mm). It depends on the put-down heading in a way no geometry
    predicts (e7e5, former +50/+50 arm, camera box: 0.7 mm at the 240 deg heading, 5.2 mm at 120 deg). The logic is `ik_chess.placement.replan_for_placement`, shared with the simulator Player (#373); here every
    attempt is a full `_plan_move_impl`. Castles are not retried. The twin ends in the state of the plan returned."""
    res = getattr(plan, "result", None)
    if getattr(res, "kind", "") in ("castle",):
        return plan
    yaw = lambda: (tw.mo.place_log[-1:] or [{}])[-1].get("yaw_deg")

    def set_avoid(a):
        tw.mo.avoid_place_yaws = a
    best, tried = replan_for_placement(
        plan, lambda: tw._plan_move_impl(board, mv, q_start, offsets),
        lambda p: float("nan") if getattr(p, "result", None) is None else float(p.result.err_mm), lambda p: bool(p.ok), yaw, set_avoid, tw.player.checkpoint, tw.player.restore,
        tol=PLACE_TOL_MM, tries=PLACE_TRIES)
    if tried is not None:
        c = dict(best.clearance or {})
        c["placement_tries"] = tried
        best.clearance = c
    return best


def _plan_move_scoped(self, board, mv, q_start, offsets=None):
    with self._own_jaw_mu():
        plan = self._plan_move_impl(board, mv, q_start, offsets)
        if self.mo.clear_search and (not plan.ok or (plan.clearance or {}).get("alternatives")):      # the clearance search changed this plan: never ship it unless it is NOT WORSE than the plain plan (#232)
            from .clr_measure import measure
            ck_searched = self.player.checkpoint()                 # the twin world at the end of each plan: the measurement below puts every piece back where it stood before the move
            self.mo.clear_search = False
            try:
                base = self._plan_move_impl(board, mv, q_start, offsets)
            finally:
                self.mo.clear_search = True
            ck_plain = self.player.checkpoint()
            chosen = choose_not_worse(plan, base, lambda p: measure(self, p, board, mv)[0])
            self.player.restore(ck_searched if chosen is plan else ck_plain)           # after plan_move the twin's world (w, sq2name, the held piece) is the END of the plan that is returned, whichever way it was chosen
            plan = chosen
        return _retry_for_placement(self, plan, board, mv, q_start, offsets)


def _plan_move_rolled(self, board, mv, q_start, offsets=None):
    """Board moves keep the wrist roll inside the window as table picks do (2026-12-04: f2f1 swung the roll 280 deg, the safety layer refused it:
    the wrist camera's short cable; main's Motion.yaw_order pan sign, #458), and a plan that still swings past cfg.max_roll_range_deg is planned
    again with every candidate jaw heading turned 180 deg; the smaller swing wins (the twin's world ends in the state of the plan returned)."""
    saved = self.mo.roll_window
    rw = float(getattr(self.cfg, "table_roll_window_deg", 0.0) or 0.0)
    if rw > 0:
        self.mo.roll_window = np.radians(rw)
    try:
        plan = _plan_move_scoped(self, board, mv, q_start, offsets)
        lim = float(getattr(self.cfg, "max_roll_range_deg", 0.0) or 0.0)
        if plan.ok and lim > 0 and _roll_range_deg(plan) > lim:
            ck = self.player.checkpoint()
            y0 = self.mo.yaw_offset
            try:
                self.mo.yaw_offset = y0 + np.pi
                alt = _plan_move_scoped(self, board, mv, q_start, offsets)
            finally:
                self.mo.yaw_offset = y0
            if alt.ok and _roll_range_deg(alt) < _roll_range_deg(plan):
                alt.why = (alt.why or "") + f" [roll swing {_roll_range_deg(plan):.0f} -> {_roll_range_deg(alt):.0f} deg with the headings turned 180]"
                return alt
            self.player.restore(ck)
        return plan
    finally:
        self.mo.roll_window = saved


Twin.plan_move = _plan_move_rolled


def _plan_recentre_impl(self, board, sq, q_start, offsets=None):
    """cb-rix3, #336 (b): plan a j'adoube of the piece on `sq` -- grasp it at its measured position (offsets[sq]), set it down on the exact square centre -- on the twin. The caller announces it
    (FIDE 4.2.1: only the player on the move, before the move is committed) and executes it inside the robot's own move, then plans the move with that square's offset dropped."""
    from ik_chess.motion import Fail
    t0 = time.time()
    self._offsets = dict(offsets or {})
    self._begin(q_start, board)
    name = self.player.sq2name.get(sq)
    if name is None:
        return self._finish(f"re-centre {sq}", t0, False, f"no piece on {sq}")
    self.player.rk = 0
    c = self.L.square_xy(sq)
    xy = np.asarray(self._offsets.get(sq, c), float)
    d = (xy - c) * 1000.0
    e = dict(dx_mm=float(d[0]), dy_mm=float(d[1]), magnitude_mm=float(np.hypot(*d)), sigma_mm=0.0, conf=1.0, letter=self.player.w.typ[name], found=True)
    try:
        ok = self.player._recentre_one(name, sq, e)
        self.mo.flush()
    except Fail as ex:
        return self._finish(f"re-centre {sq}", t0, False, str(ex))
    except Exception as ex:
        return self._finish(f"re-centre {sq}", t0, False, f"{type(ex).__name__}: {ex}")
    rec = (self.player.adjust_log or [{}])[-1]
    return self._finish(f"re-centre {sq}", t0, bool(ok), "" if ok else str(rec.get("failed") or rec.get("note") or "re-centre failed"))


def _plan_from_table_impl(self, board, letter, xy, to_sq, q_start, table=(), offsets=None):
    """2026-12-03 (long arm, setting the board up): pick the piece `letter` (FEN: P white pawn, p black pawn ...) standing on the TABLE beside the board at
    xy (m, world) and set it down on the centre of the empty square `to_sq`. The board's pieces stand on their squares (or at `offsets`); `table` =
    [(letter, (x, y)), ...] every other piece on the table: obstacles the jaws and the wrist camera must clear. Needs Layout.table_top (the table's
    height: setup.table_top in the config)."""
    from ik_chess.motion import Fail
    t0 = time.time()
    label = f"table {letter} -> {to_sq}"
    if self.L.table_top is None:
        return self._finish(label, t0, False, "the layout has no table_top (setup.table_top in the config)")
    if board.piece_at(chess.parse_square(to_sq)) is not None:
        return self._finish(label, t0, False, f"{to_sq} is occupied")
    if self.L.on_slab(xy):
        return self._finish(label, t0, False, f"({xy[0]:.3f}, {xy[1]:.3f}) is on the board, not on the table")
    offs = {chess.square_name(q): tuple(self.L.square_xy(chess.square_name(q))) for q in board.piece_map()}
    offs.update(offsets or {})
    self._offsets = offs
    self._begin(q_start, board, stash=True)
    used = set(self.player.sq2name.values())

    def body(lt):
        for n in self.w.names:
            if n not in used and self.w.typ[n] == lt.upper() and self.w.white[n] == lt.isupper():
                used.add(n)
                return n
        return None

    name = body(letter)
    if name is None:
        return self._finish(label, t0, False, f"no free {letter} body in the twin")
    self.w.put(name, xy, 0.0)
    perceived = dict(self.w.perceived or {})
    perceived[name] = (float(xy[0]), float(xy[1]), 0.0)
    for lt, oxy in table:
        n = body(lt)
        if n is None:
            return self._finish(label, t0, False, f"no free {lt} body in the twin for a table obstacle")
        self.w.put(n, oxy, 0.0)
        perceived[n] = (float(oxy[0]), float(oxy[1]), 0.0)
    self.w.perceived = perceived
    import mujoco
    mujoco.mj_forward(self.w.m, self.w.d)
    self.player.rk = 0
    # a table position is known to ~3 mm (fixed cameras + one wrist look), a refined square to ~1-2: the fixed pad stands further off and the jaw opens
    # wider so the descent clears the crown (run 215327: the open jaw stopped on the queen's crown, closed there and she slipped out)
    saved = (self.mo.grip_margin, self.mo.open_extra, self.mo.fixed_pad_first, self.mo.roll_window)
    rw = float(getattr(self.cfg, "table_roll_window_deg", 0.0) or 0.0)
    self.mo.roll_window = np.radians(rw) if rw > 0 else None
    self.mo.grip_margin = max(self.mo.grip_margin, float(getattr(self.cfg, "table_grip_margin_m", 0.0)))
    self.mo.open_extra = max(self.mo.open_extra, float(getattr(self.cfg, "table_open_extra_m", 0.0)))
    # the long arm's camera chain is good to ~5-9 mm between poses (successive wrist looks at the bishop moved 6-9 mm): no fixed-pad slide (it needs
    # the piece's position to ~2 mm), the jaw stands wide and the moving jaw pushes the piece onto the fixed pad, a defined in-jaw position anyway
    self.mo.fixed_pad_first = not bool(getattr(self.cfg, "table_push_grasp", False))
    try:
        self.mo.pick(name, np.asarray(xy, float))
        self.mo.grip_margin, self.mo.open_extra, self.mo.fixed_pad_first = saved[:3]          # the place and everything after it: the normal jaw (the roll window stays)
        self.mo.place(self.L.square_xy(to_sq), where=("sq", to_sq))
        self.mo.flush()
    except Fail as ex:
        return self._finish(label, t0, False, f"{ex.phase}: {ex.why}")
    except Exception as ex:
        return self._finish(label, t0, False, f"{type(ex).__name__}: {ex}")
    finally:
        self.mo.grip_margin, self.mo.open_extra, self.mo.fixed_pad_first, self.mo.roll_window = saved
    return self._finish(label, t0, True, "")


Twin._plan_from_table_impl = _plan_from_table_impl


def _roll_range_deg(plan):
    t = np.asarray(plan.traj, float)
    return float(np.degrees(t[:, 4].max() - t[:, 4].min())) if len(t) else 0.0


def _plan_from_table_scoped(self, *a, **k):
    """A table plan whose wrist roll would swing past cfg.max_roll_range_deg (the wrist camera's short cable: the safety layer refuses it) is
    planned again with every candidate jaw heading turned 180 deg (a push grasp works from either side); the smaller swing wins."""
    with self._own_jaw_mu():
        plan = self._plan_from_table_impl(*a, **k)
        lim = float(getattr(self.cfg, "max_roll_range_deg", 0.0) or 0.0)
        if plan.ok and lim > 0 and _roll_range_deg(plan) > lim:
            y0 = self.mo.yaw_offset
            try:
                self.mo.yaw_offset = y0 + np.pi
                alt = self._plan_from_table_impl(*a, **k)
            finally:
                self.mo.yaw_offset = y0
            if alt.ok and _roll_range_deg(alt) < _roll_range_deg(plan):
                alt.why = (alt.why or "") + f" [roll swing {_roll_range_deg(plan):.0f} -> {_roll_range_deg(alt):.0f} deg with the headings turned 180]"
                return alt
        return plan


Twin.plan_from_table = _plan_from_table_scoped


def _plan_to_table_impl(self, board, from_sq, xy, q_start, table=(), offsets=None):
    """2026-12-03 (long arm): the reverse of plan_from_table: pick the piece on `from_sq` (the planner's normal board grasp) and set it down on
    the TABLE at xy (a capture slot, a staging spot). `table` = the pieces standing on the table (obstacles). Needs Layout.table_top."""
    from ik_chess.motion import Fail
    t0 = time.time()
    label = f"{from_sq} -> table"
    if self.L.table_top is None:
        return self._finish(label, t0, False, "the layout has no table_top")
    if board.piece_at(chess.parse_square(from_sq)) is None:
        return self._finish(label, t0, False, f"no piece on {from_sq}")
    if self.L.on_slab(xy):
        return self._finish(label, t0, False, f"({xy[0]:.3f}, {xy[1]:.3f}) is on the board, not on the table")
    offs = {chess.square_name(q): tuple(self.L.square_xy(chess.square_name(q))) for q in board.piece_map()}
    offs.update(offsets or {})
    self._offsets = offs
    self._begin(q_start, board, stash=True)
    name = self.player.sq2name[from_sq]
    used = set(self.player.sq2name.values())
    perceived = dict(self.w.perceived or {})
    for lt, oxy in table:
        n = next((b for b in self.w.names if b not in used and self.w.typ[b] == lt.upper() and self.w.white[b] == lt.isupper()), None)
        if n is None:
            return self._finish(label, t0, False, f"no free {lt} body for a table obstacle")
        used.add(n)
        self.w.put(n, oxy, 0.0)
        perceived[n] = (float(oxy[0]), float(oxy[1]), 0.0)
    self.w.perceived = perceived
    import mujoco
    mujoco.mj_forward(self.w.m, self.w.d)
    self.player.rk = 0
    saved = self.mo.roll_window
    rw = float(getattr(self.cfg, "table_roll_window_deg", 0.0) or 0.0)
    self.mo.roll_window = np.radians(rw) if rw > 0 else None
    try:
        self.mo.pick(name, np.asarray(offs[from_sq], float))
        self.mo.place(np.asarray(xy, float), where=("table", float(xy[0]), float(xy[1])))
        self.mo.flush()
    except Fail as ex:
        return self._finish(label, t0, False, f"{ex.phase}: {ex.why}")
    except Exception as ex:
        return self._finish(label, t0, False, f"{type(ex).__name__}: {ex}")
    finally:
        self.mo.roll_window = saved
    return self._finish(label, t0, True, "")


Twin._plan_to_table_impl = _plan_to_table_impl


def _plan_to_table_scoped(self, *a, **k):
    with self._own_jaw_mu():
        return self._plan_to_table_impl(*a, **k)


Twin.plan_to_table = _plan_to_table_scoped


def plan_adjust_first(self, board, mv, q_start, offsets):
    """cb-rix3, #336 (b): the move cannot be planned safely as it stands; find ONE announced j'adoube (on the robot's own move, before the move is committed, FIDE 4.2.1) after which it can. Candidates: the
    mover and the pieces on the squares next to its source that the cameras measured off centre, the largest offset first. Returns (adjust Plan, move Plan, square) for the first candidate whose
    re-centre plans AND after which the move plans (that square's offset dropped), else (None, last move plan or None, None): the caller then refuses, before any contact."""
    offsets = dict(offsets or {})
    f = mv.from_square
    near = [sq for sq in offsets if abs(chess.square_file(chess.parse_square(sq)) - chess.square_file(f)) <= 1 and abs(chess.square_rank(chess.parse_square(sq)) - chess.square_rank(f)) <= 1]
    near.sort(key=lambda sq: -float(np.linalg.norm(np.asarray(offsets[sq], float) - self.L.square_xy(sq))))
    last = None
    for sq in near:
        adj = self.plan_recentre(board, sq, q_start, offsets)
        if not adj.ok:
            continue
        rest = {k: v for k, v in offsets.items() if k != sq}
        last = self.plan_move(board, mv, adj.traj[-1], rest)
        if last.ok:
            return adj, last, sq
    return None, last, None


Twin.plan_adjust_first = plan_adjust_first
Twin._plan_recentre_impl = _plan_recentre_impl


def _plan_recentre_scoped(self, *a, **k):
    with self._own_jaw_mu():
        return self._plan_recentre_impl(*a, **k)


Twin.plan_recentre = _plan_recentre_scoped


def _plan_hover_scoped(self, *a, **k):
    with self._own_jaw_mu():
        return self._plan_hover_impl(*a, **k)


Twin.plan_hover = _plan_hover_scoped


def _plan_leave_home_scoped(self, *a, **k):
    with self._own_jaw_mu():
        return self._plan_leave_home_impl(*a, **k)


Twin.plan_leave_home = _plan_leave_home_scoped


def _plan_go_home_scoped(self, *a, **k):
    with self._own_jaw_mu():
        return self._plan_go_home_impl(*a, **k)


Twin.plan_go_home = _plan_go_home_scoped


def _plan_joint_move_scoped(self, *a, **k):
    with self._own_jaw_mu():
        return self._plan_joint_move_impl(*a, **k)


Twin.plan_joint_move = _plan_joint_move_scoped


def _plan_tcp_jog_scoped(self, *a, **k):
    with self._own_jaw_mu():
        return self._plan_tcp_jog_impl(*a, **k)


Twin.plan_tcp_jog = _plan_tcp_jog_scoped
