"""The twin: the unmodified sim planner (ik_chess.player.Player / motion.Skills on a MuJoCo SimWorld) used as a
trajectory generator. Nothing here touches hardware. Each `plan_*` returns a `Plan`: the joint command at every
20 ms tick, plus checkpoints where the replay must look at the real jaw before going on."""
from __future__ import annotations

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
_ORIG_LO, _ORIG_HI = _arm.LO.copy(), _arm.HI.copy()


def narrow_planner_limits(lo5, hi5, margin_rad):
    """The planner's IK clips to ik_chess.arm.LO/HI (shared arrays). Narrow them IN PLACE so planned poses stay inside
    the arm's real range minus a margin (the safety layer would otherwise reject any plan that touches the stops)."""
    _arm.LO[:] = np.maximum(_ORIG_LO, lo5) + margin_rad
    _arm.HI[:] = np.minimum(_ORIG_HI, hi5) - margin_rad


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

    @property
    def duration_s(self):
        return len(self.traj) * self.dt

    def summary(self) -> str:
        n = len(self.traj)
        s = f"{self.name}: {'OK' if self.ok else 'FAILED (' + self.why + ')'}; {n} ticks = {self.duration_s:.1f} s planned"
        if n:
            s += f", {len(self.checkpoints)} grasp checkpoint(s), planned in {self.plan_s:.1f} s"
        return s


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
            self._go(self.with_g(side + up, g))
            self.release_retreat = "slide + straight up"
        else:
            self._go(self.with_g(qs[::-1], g))               # fallback: the place column reversed, not blended
            self.release_retreat = "column (fallback)"
        self.srv.wait(0.15)
        return plan


class Twin:
    def __init__(self, cfg, board_model, robot_color=None, seed=0, hw_limits=None):
        if cfg.home_q_deg is not None:   # the parking pose is shared by planner, session and safety: set it in place, first
            _arm.HOME_Q[:] = np.radians(np.asarray(cfg.home_q_deg, float))
        self.cfg = cfg
        self.bm = board_model

        self.color = robot_color or cfg.robot_color
        setup = dict(cfg.setup or {})
        wh = setup.pop("wrist_housing", None)
        if wh:                      # the wrist camera's housing + bracket, placed by the measured hand-eye (wrist_housing.py)
            from .wrist_housing import housing_geoms
            setup["wrist_geoms"] = housing_geoms(cfg.hand_eye, wh)
        self.L = layout_from_board_model(board_model, self.color, setup, cfg.arm)
        self.w = SimWorld(self.L, seed=seed, offset_frac=0.0, arm=cfg.arm)
        self.srv, self.kin = self.w.srv, self.w.kin
        self.rec: list = []
        self.mo = RecSkills(self.w, 0, speed=1.0)
        self.mo.grasp_frac = {t: float(f) for t, f in ((cfg.setup or {}).get("grasp_h_frac") or {}).items()}
        self.mo.rec, self.mo.ckpts = self.rec, []
        self.srv.hooks.append(lambda s: self.rec.append(s.q_cmd.copy()))
        self.player = Player(self.w, self.mo, mode="wrist", refiner=self._refiner)
        self._offsets: dict = {}
        m = self.w.m
        jn = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
        def jnt(j):
            try:
                return m.joint(f"r0_{j}")           # the planner's model prefixes joints with the robot index
            except KeyError:
                return m.joint(j)
        self.jlo = np.array([jnt(j).range[0] for j in jn])
        self.jhi = np.array([jnt(j).range[1] for j in jn])
        if hw_limits is not None:
            self.jlo, self.jhi = np.maximum(self.jlo, hw_limits[0]), np.minimum(self.jhi, hw_limits[1])
        if cfg.wrist_roll_max_deg is not None:     # game 1 (2026-11-21): roll +1.4..+2.1 near rank 8 put the wrist camera
            self.jhi[4] = min(self.jhi[4], np.radians(cfg.wrist_roll_max_deg))     # housing into the shoulder; planner + safety
        narrow_planner_limits(self.jlo, self.jhi, np.deg2rad(cfg.joint_margin_deg + cfg.planner_margin_deg))
        # the planner's parking pose HOME_Q (folded over the base) sits on the shoulder-lift stop: keep it inside the safety limits
        self.jlo = np.minimum(self.jlo + np.deg2rad(0), _arm.HOME_Q[:5] - 0.004)
        self.jhi = np.maximum(self.jhi, _arm.HOME_Q[:5] + 0.004)

    # -- helpers ---------------------------------------------------------------------------------
    def tcp_of(self, q5):
        return self.kin.fk(np.asarray(q5, float)[:5])[0].copy()

    def _refiner(self, player, name, c):
        sq = self.L.square_of_xy(c)
        return np.asarray(self._offsets.get(sq, c), float)

    def _begin(self, q_start, board, stash=False):
        """Twin state := real state. Pieces at their square centres (or refined positions), arm at the measured pose."""
        q_start = np.asarray(q_start, float)
        self.srv.set_pose(q_start)
        self.player.reset(board)
        if stash:          # empty-board hover tests: set the full position up (the planner's setup cannot park 30+ absent pieces), then move every body far away
            for n, name in enumerate(self.w.names):
                self.w.put(name, (2.0 + 0.1 * (n % 8), 2.0 + 0.1 * (n // 8)), 0.0)
        for sq, name in self.player.sq2name.items():
            if sq in self._offsets:
                self.w.put(name, self._offsets[sq], 0.0)
        import mujoco
        mujoco.mj_forward(self.w.m, self.w.d)
        self.srv.set_pose(q_start)
        self.rec.clear()
        self.mo.ckpts.clear()
        self.rec.append(self.srv.q_cmd.copy())
        self.mo.held = None
        self.mo.at_home = bool(np.abs(q_start[:5] - _arm.HOME_Q[:5]).max() < 0.05)

    def _finish(self, name, t0, ok=True, why="", result=None) -> Plan:
        return Plan(name, np.array(self.rec), self.srv.dt, list(self.mo.ckpts), ok, why, result, time.time() - t0,
                    dict(self._offsets))

    # -- poses -----------------------------------------------------------------------------------
    def ready_q(self, q_seed=None) -> np.ndarray:
        """A pose above the near edge of the board, jaws closed: where every session starts and ends."""
        if self.cfg.ready_deg:
            from arm import mapping as J
            q5, jaw = J.urdf_from_deg(np.asarray(self.cfg.ready_deg, float))
            return np.append(q5, jaw)
        return self.mo.ready_pose().copy()

    # -- plans -----------------------------------------------------------------------------------
    def plan_move(self, board: chess.Board, mv: chess.Move, q_start, offsets: dict | None = None, clock=True) -> Plan:
        """Plan one full move (pick/place, capture, castling, en passant, promotion, clock) on the twin."""
        t0 = time.time()
        self._offsets = dict(offsets or {})
        self._begin(q_start, board)
        name = f"move {mv.uci()}"
        try:
            res = self.player.play(board, mv, clock=clock and self.cfg.clock)
        except Fail as e:
            return self._finish(name, t0, False, str(e))
        except Exception as e:     # IK/planner exceptions must never reach the arm
            return self._finish(name, t0, False, f"{type(e).__name__}: {e}")
        # the twin's `ok` also demands a clean knock check; surface its verdict
        return self._finish(name, t0, res.ok, f"{res.phase}: {res.why}" if not res.ok else "", res)

    def plan_hover(self, board: chess.Board, squares, q_start, height=None, empty=False) -> Plan:
        """Move the closed jaw above each square at `height` (TCP above the board surface), never descending
        below it and never changing the gripper. `empty=True` plans against an empty board (so a low height is allowed)."""
        t0 = time.time()
        height = height or self.cfg.hover_height_m
        self._offsets = {}
        self._begin(q_start, chess.Board() if empty else board, stash=empty)
        g = float(np.asarray(q_start)[5])
        zb = self.L.board_top
        try:
            for sq in squares:
                xy = self.L.square_xy(sq)
                p = np.array([xy[0], xy[1], zb + height])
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

    def plan_leave_home(self, q_start, board=None) -> Plan:
        t0 = time.time()
        self._offsets = {}
        self._begin(q_start, board or chess.Board())
        try:
            self.mo.at_home = True
            self.mo.leave_home()
            self.srv.wait(0.2)
        except Fail as e:
            return self._finish("leave home", t0, False, str(e))
        return self._finish("leave home", t0)

    def plan_go_home(self, q_start, board=None) -> Plan:
        t0 = time.time()
        self._offsets = {}
        self._begin(q_start, board or chess.Board())
        try:
            self.mo.go_home()
        except Fail as e:
            return self._finish("go home", t0, False, str(e))
        return self._finish("go home", t0)

    def plan_joint_move(self, q_goal, q_start, board=None, name="joint move", speed=0.5, empty=False) -> Plan:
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

    def plan_tcp_jog(self, q_start, target_xyz, tilt=0.0, yaw=None, speed=0.15) -> Plan:
        """Small straight Cartesian move to target_xyz (touch / teach steps). IK-checked, no collision check:
        only used by the operator-driven touch steps, in slow mode, with the workspace box active."""
        t0 = time.time()
        q0 = np.asarray(q_start, float)
        self.srv.set_pose(q0)
        self.rec.clear()
        self.rec.append(self.srv.q_cmd.copy())
        p0, _, j = self.kin.tilt_yaw(q0[:5])
        yaw = float(np.arctan2(j[1], j[0])) if yaw is None else yaw
        pts = self.mo.line(p0, target_xyz)
        qs = self.mo.ik_path(pts, [yaw] * len(pts), [tilt] * len(pts), q0, adapt=True)
        if qs is None:
            return self._finish("jog", t0, False, "target not reachable")
        self.srv.follow(self.mo.with_g(qs, q0[5]), speed)
        self.srv.wait(0.2)
        return self._finish("jog", t0)
