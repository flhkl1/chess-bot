"""SimWorld: the scene + servo + piece registry + ground-truth bookkeeping (used ONLY for scoring and for the
clearly-flagged oracle perception mode; the planner reads piece positions through `perception`)."""
from __future__ import annotations

import os

import chess
import mujoco
import numpy as np

from . import scene
from .arm import HOME_Q, Clock, Kin, Servo, checked_step
from .geometry import DEFAULT, Layout, PIECE_NAMES
from .pieces import radius_at

TYPE_OF = PIECE_NAMES


def quat_to_mat(q):
    m = np.zeros(9)
    mujoco.mju_quat2Mat(m, np.asarray(q, float))
    return m.reshape(3, 3)


def start_jitter(q, k=0):
    """#556: the sim's START pose with an optional tiny perturbation, for the nightly jitter check (ci/jitter report): a test whose outcome flips under 1e-9 rad has zero margin.
    IK_JITTER=<seed>[:<amplitude rad>] (default amplitude 1e-9) adds amplitude x N(0,1) to the five arm joints of robot k (never the gripper), from default_rng((seed, k)).
    Unset or empty: returns `q` itself, so the default path is byte-for-byte what it always was. Only this start pose reads the variable (nothing under ik_chess/real does)."""
    v = os.environ.get("IK_JITTER", "")
    if not v:
        return q
    seed, _, amp = v.partition(":")
    out = np.array(q, float)
    out[:5] += float(amp or 1e-9) * np.random.default_rng((int(seed), int(k))).standard_normal(5)
    return out


class SimWorld:
    def __init__(self, layout: Layout = DEFAULT, seed: int = 0, offset_frac: float = 0.25, cam_w=640, cam_h=360, arm="short",
                 style="walnut", knight_tidy=False, jaw_mu=None):
        self.L = layout
        self.rng = np.random.default_rng(seed)
        self.offset_frac = offset_frac
        self.knight_tidy = knight_tidy            # knights face the opponent (+-15 deg) instead of a random yaw (the other pieces are lathes)
        self.arm = arm
        self.offset_samples_mm = None             # cb-rix3: set before setup()/scatter() to draw start offsets from measured data instead of the uniform +-frac
        self.perceived = None                     # cb-rix3: {piece: (x, y, sigma_m)} the PLANNER's view of where pieces stand (None = the planner reads the physics' true poses, as before)
        self.perceived_k = 2.0                    # clearance margin = perceived_k x sigma on every perceived piece
        self.m, self.meta = scene.build(layout, cam_w, cam_h, arm=arm, style=style, jaw_mu_=jaw_mu)
        self.jaw_mu = self.meta["jaw_mu"]                 # this world's pad friction (never re-read from the environment)
        self.d = mujoco.MjData(self.m)
        self.clock = Clock()
        self.nrob = len(layout.robots)
        self.servos = [Servo(self.m, self.meta, k, self.d, self.clock) for k in range(self.nrob)]
        self.kins = [Kin(self.m, self.meta, k) for k in range(self.nrob)]
        self.srv, self.kin = self.servos[0], self.kins[0]      # robot 0 (single-robot code)
        self.names = list(self.meta["piece_start"].keys())
        self.bid = {n: self.m.body(n).id for n in self.names}
        self.qadr = {n: self.m.joint(self.m.body(n).jntadr[0]).qposadr[0] for n in self.names}
        self.typ = {n: n.split("_")[1] for n in self.names}          # letter K Q R B N P
        self.white = {n: n[0] == "w" for n in self.names}
        self.where = {}      # name -> ("sq", "e4") | ("tray", side, idx) | ("hand",)
        self.tray_next = [self.L.first_free_slot] * self.nrob
        self.scatter(offset_frac)
        self._ready_q = None

    @property
    def park_q(self):
        """Per-robot POWER-DOWN pose: the arm's resting pose (arm.HOME_Q: facing forward, folded on its stops; user rule 2026-11-23: never a sideways rest, even where it hides the camera's view)."""
        if getattr(self, "_park_q", None) is None:
            self._park_q = [HOME_Q.copy() for _ in range(self.nrob)]          # the stock resting pose on EVERY layout (user rule: never sideways); the old imaging poses are gone
            if getattr(self.L, "rail_axis", None):                 # rail layouts stand beside other boards' pieces: the start pose must not be inside one of them (#282); nudged only when within PREF_CLEAR of one
                self._park_q = [self._clear_park(k, q) for k, q in enumerate(self._park_q)]
        return self._park_q

    def _clear_park(self, k, q):
        """The parking pose of robot k: `q` when the arm is at least PREF_CLEAR (5 mm) from every piece and static solid at the carriage's start. Otherwise the nearest pose (joint space, 0.1 rad grid on pan, lift, elbow and
        wrist flex, inside the arm's joint range) that is, else the best pose found. Lean B-wood board 2: the imaging pose put the wrist 6.6 mm inside a start piece of the next board, every path out of it started in
        collision (#282). A moved pose is NOT power-off verified (the imaging poses are): it is only for holding the arm between moves."""
        import itertools
        from .motion import PREF_CLEAR, Clearance
        cl = Clearance(self, k)
        q = np.asarray(q, float)
        d0 = float(cl.min_dist(q))
        if d0 >= PREF_CLEAR:
            return q
        from .arm import HI, LO                    # the joint range the planner uses (arm.apply_joint_limits sets it per arm)
        lo, hi = np.asarray(LO, float), np.asarray(HI, float)
        steps = np.arange(-6, 7) * 0.1
        pan_steps = np.arange(-3, 4) * 0.05           # the pan stays within 0.15 rad (8.6 deg) of the rest: the resting pose faces forward (user rule), a clearance nudge must not turn it sideways
        cands = []
        for dp, dl, de, dw in itertools.product(pan_steps, steps, steps, steps):
            c = q.copy()
            c[:4] += [dp, dl, de, dw]
            if np.all(c[:5] >= lo[:5] + 0.02) and np.all(c[:5] <= hi[:5] - 0.02):
                cands.append((float(np.linalg.norm([dp, dl, de, dw])), c))
        cands.sort(key=lambda t: t[0])
        best, best_d = q, d0
        for _, c in cands:
            d = float(cl.min_dist(c))
            if d >= PREF_CLEAR:
                return c
            if d > best_d:
                best, best_d = c, d
        return best

    @property
    def home_centered(self):
        """Always None: there is one resting pose (arm.HOME_Q); the old sideways imaging poses and the IK_HOME=center switch are gone."""
        return None

    @property
    def home_powered_only(self):
        """False: the between-moves home IS the resting pose."""
        return False

    @property
    def home_q(self):
        """Per-robot between-moves parking pose = the resting pose."""
        if getattr(self, "_home_q", None) is None:
            self._home_q = list(self.park_q)
        return self._home_q

    def reset_arms(self):
        for k, s in enumerate(self.servos):
            s.set_pose(start_jitter(self.home_q[k], k))

    # ---- placement with random offsets ---------------------------------------------------------
    spare_pool = None            # a spare_pool.SparePool SHARED by the row's four boards (set by the orchestrator); None = this world's own queens are the whole pool (classic layouts)
    board_id = ""                # the board this world plays (e.g. "R2B1"), recorded in the shared pool's `taken`

    def spare_index(self, name):
        """0-based spare-queen number of a body (w_Q_1 -> 0, w_Q_2 -> 1 ...) or None if it is not a spare queen (Q_0 is the board's own queen)."""
        if self.typ[name] != "Q":
            return None
        k = int(name.rsplit("_", 1)[1])
        return k - 1 if 1 <= k <= self.L.spare_per_colour else None

    def start_yaw(self, name):
        if self.knight_tidy and self.typ[name] == "N":
            face = 1.0 if self.white[name] == self.L.robot_white[0] else -1.0     # robot 0's colour sits on the near side and faces away from the robot
            return np.deg2rad(self.L.yaw_deg) + face * np.pi / 2 + self.rng.uniform(-0.26, 0.26)
        return self.rng.uniform(0, 2 * np.pi)

    def put(self, name, xy, yaw=0.0, z=None):
        a = self.qadr[name]
        self.d.qpos[a:a + 3] = [xy[0], xy[1], (self.L.top_at(xy) if z is None else z) + 0.0005]
        h = yaw / 2
        self.d.qpos[a + 3:a + 7] = [np.cos(h), 0, 0, np.sin(h)]
        v = self.m.joint(self.m.body(name).jntadr[0]).dofadr[0]
        self.d.qvel[v:v + 6] = 0
        mujoco.mj_kinematics(self.m, self.d)          # pos() reads the DERIVED xpos: without this it reported the OLD position until the next forward/step, and every plan aimed at it missed (#192)

    def _draw_offset(self, frac):
        """One piece's start offset from its square centre (m, board frame). Default: uniform +-frac x square per axis. With `offset_samples_mm` (cb-rix3: the EMPIRICAL Nov 21 offsets, Nx2 mm) a
        bootstrap draw with a uniformly random direction (the offset's size is the measured one; which way it points relative to the board's axes is arbitrary)."""
        smp = getattr(self, "offset_samples_mm", None)
        if smp is None:
            return self.rng.uniform(-1, 1, 2) * frac * self.L.square
        v = np.asarray(smp, float)[self.rng.integers(len(smp))] * 1e-3
        a = self.rng.uniform(0, 2 * np.pi)
        return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]) @ v

    def scatter(self, frac):
        """(Re)place the start position: every piece at its square, offset uniformly within +-frac*square on each
        axis (board frame) and with a uniform random yaw."""
        self.where = {}
        placed = []
        for n, sq in self.meta["piece_start"].items():
            if sq is None:
                rk, si = self.L.spare_slot(self.white[n], self.spare_index(n) or 0)
                xy = self.L.tray_slot(rk, si)[:2]
                self.where[n] = ("tray", rk, si)
                off = self.rng.uniform(-1, 1, 2) * frac * self.L.square * 0.5
                self.put(n, xy + off, self.rng.uniform(0, 2 * np.pi))
            else:
                c = self.L.square_xy(sq)
                th = np.deg2rad(self.L.yaw_deg)
                R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
                xy = None
                for _ in range(200):          # rejection-sample: bases may not overlap (>= 2 mm gap)
                    off = self._draw_offset(frac)
                    cand = c + R @ off
                    rad = radius_at(PIECE_NAMES[n.split("_")[1]], 0.002, self.L.piece_scale, self.L.piece_set)
                    if all(np.linalg.norm(cand - q) >= rad + r2 + 0.002 for q, r2 in placed):
                        xy = cand
                        break
                if xy is None:
                    xy = c
                self.put(n, xy, self.rng.uniform(0, 2 * np.pi))
                placed.append((xy, radius_at(PIECE_NAMES[n.split("_")[1]], 0.002, self.L.piece_scale, self.L.piece_set)))
                self.where[n] = ("sq", sq)
        mujoco.mj_forward(self.m, self.d)
        for _ in range(250):
            checked_step(self.m, self.d)

    # ---- truth ---------------------------------------------------------------------------------
    def pos(self, n):
        return self.d.xpos[self.bid[n]].copy()

    def mat(self, n):
        return self.d.xmat[self.bid[n]].reshape(3, 3).copy()

    def tilt_deg(self, n):
        """Angle of the piece's axis to the vertical; on a measured (non-flat) board surface, to the surface normal under it."""
        up = self.mat(n)[:, 2]
        if self.L.surface is not None and self.L.square_of_xy(self.pos(n)[:2]):
            return float(np.degrees(np.arccos(np.clip(up @ self.L.normal_at(self.pos(n)[:2]), -1, 1))))
        return float(np.degrees(np.arccos(np.clip(up[2], -1, 1))))

    def rail_x(self, k=0):
        """Carriage position (m) along the rail, 0 for a fixed base."""
        r = self.meta["robots"][k].get("rail")
        return float(self.d.qpos[r["qadr"]]) if r else 0.0

    def set_rail(self, k, x):
        """Place the carriage at x metres instantly (the arm stays at its joint angles) and let the kinematics follow."""
        r = self.meta["robots"][k]["rail"]
        x = float(np.clip(x, r["lo"], r["hi"]))
        self.d.qpos[r["qadr"]] = x
        self.d.qvel[r["vadr"]] = 0.0
        self.d.ctrl[r["act"]] = x
        mujoco.mj_forward(self.m, self.d)
        self.kins[k].set_rail(x)

    def snapshot(self):
        return {n: (self.pos(n), self.tilt_deg(n)) for n in self.names}

    def square_of(self, n):
        """The board square body `n` actually stands on (from its position now), or None when it is off the board (tray, hand, floor). THE accessor for 'where is this piece':
        `meta["piece_start"]` is the build-time start position only, and `where[n]` is the bookkeeping of the last scatter/setup/move."""
        p = self.pos(n)
        if p[2] < self.L.board_top - 0.004 or p[2] > self.L.board_top + 0.02:
            return None
        return self.L.square_of_xy(p[:2])

    def truth_squares(self):
        """{square: piece name} from ground truth (pieces resting on the board)."""
        out = {}
        for n in self.names:
            p = self.pos(n)
            top = self.L.top_at(p[:2])
            if p[2] < top - 0.004 or p[2] > top + 0.02:
                continue
            sq = self.L.square_of_xy(p[:2])
            if sq:
                out[sq] = n
        return out

    def knocked(self, before, allowed):
        """Pieces (not in `allowed`) displaced > 5 mm or tilted > 10 deg since `before`."""
        bad = []
        for n, (p0, t0) in before.items():
            if n in allowed:
                continue
            p, t = self.pos(n), self.tilt_deg(n)
            if np.linalg.norm(p[:2] - p0[:2]) > 0.005 or abs(p[2] - p0[2]) > 0.004 or t - t0 > 10.0:
                bad.append(n)
        return bad

    def sanity(self):
        """After setup: every piece upright and resting at board/tray height (catches layout overlaps such as a piece on the
        clock). -> list of problems."""
        bad = []
        for n in self.names:
            if self.where.get(n, ('',))[0] == 'off':
                continue
            p = self.pos(n)
            top = self.L.top_at(p[:2]) if self.L.square_of_xy(p[:2]) else self.L.board_top
            if self.tilt_deg(n) > 5 or p[2] > top + 0.004 or p[2] < top - 0.004:
                bad.append(n)
        return bad

    # ---- helpers -------------------------------------------------------------------------------
    def piece_for_square(self, sq):
        return self.truth_squares().get(sq)


def _setup(self, board: "chess.Board", frac=None):
    """Arrange the pieces to match `board` (random offsets/yaws), unused pieces in the graveyard trays, arm untouched.
    Returns {square: body name}."""
    frac = self.offset_frac if frac is None else frac
    import chess as _c
    pool = {}
    for n in self.names:
        pool.setdefault((self.white[n], self.typ[n]), []).append(n)
    for k in pool:
        pool[k].sort()
    used, sq2name, placed = set(), {}, []
    th = np.deg2rad(self.L.yaw_deg)
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    # Names: a body that stands on its own start square in `board` keeps that square (so for the start position every name sits where meta["piece_start"] says,
    # which consumers rely on); the remaining pieces take the first unused body of their colour and type. (Before, names were handed out in square order and the
    # start position came out mirrored along the files against piece_start: w_P_3 labelled e2, standing on d2.)
    start_name = {sqn_: n_ for n_, sqn_ in self.meta["piece_start"].items() if sqn_ is not None}
    assign = {}
    for sq, pc in board.piece_map().items():
        n_ = start_name.get(_c.square_name(sq))
        if n_ is not None and (self.white[n_], self.typ[n_]) == (pc.color, pc.symbol().upper()):
            assign[sq] = n_
    taken = set(assign.values())
    for sq, pc in sorted(board.piece_map().items()):
        if sq in assign:
            continue
        key = (pc.color, pc.symbol().upper())
        n_ = next((x for x in pool[key] if x not in taken), None)
        if n_ is None:
            raise RuntimeError(f"no spare {key} body (more than 2 queens of a colour)")
        assign[sq] = n_
        taken.add(n_)
    for sq, pc in sorted(board.piece_map().items()):
        n = assign[sq]
        used.add(n)
        sqn = _c.square_name(sq)
        c = self.L.square_xy(sqn)
        rad = radius_at(PIECE_NAMES[self.typ[n]], 0.002, self.L.piece_scale, self.L.piece_set)
        xy = c
        for _ in range(200):
            cand = c + R @ self._draw_offset(frac)
            if all(np.linalg.norm(cand - q) >= rad + r2 + 0.002 for q, r2 in placed):
                xy = cand
                break
        self.put(n, xy, self.start_yaw(n))
        placed.append((xy, rad))
        sq2name[sqn] = n
        self.where[n] = ("sq", sqn)
    self.tray_next = [self.L.first_free_slot] * self.nrob
    self._off_n = -1
    # unused bodies: the spare queen of each colour sits in slot 0 of ITS robot's tray; absent pieces captured earlier
    # fill the tray of the robot that captured them (the opponent of their colour)
    rest = [n for n in self.names if n not in used]
    rest.sort(key=lambda n: (self.spare_index(n) is None, n))
    # capture_order (set by the caller): [(white, 'P'|'N'|...)] the pieces the robot put in its tray, in the order it put them there (2026-12-04,
    # replaying a game on the real board: the robot takes every capture, so the tray holds both colours, slot by slot in game order; sorted by
    # name, the twin had a pawn where a queen stood). Absent bodies not in it are off the table.
    order = getattr(self, "capture_order", None)
    ranked = None
    if order is not None:
        spares = [n for n in rest if self.spare_index(n) is not None]
        pool = [n for n in rest if n not in spares]
        ranked = []
        for white, typ in order:
            n_ = next((x for x in pool if x not in ranked and self.white[x] == white and self.typ[x] == typ), None)
            if n_ is not None:
                ranked.append(n_)
        rest = spares + ranked + [n for n in pool if n not in ranked]
    for n in rest:
        if self.spare_index(n) is not None:
            rk, idx = self.L.spare_slot(self.white[n], self.spare_index(n))
        else:
            rk = self.L.robot_of_color(not self.white[n])
            idx = self.tray_next[rk]
            if ranked is not None and n not in ranked:
                idx = 10 ** 6                               # never captured by the robot (a promoted pawn): not in the tray
            elif ranked is None and self.L.human_keeps_captures and self.white[n] in self.L.robot_white:
                idx = 10 ** 6                               # the person took it off the board: not in the robot's tray
            elif idx < len(self.L.tray_slots(rk)) - 2:        # keep 2 free slots for the move about to be played
                self.tray_next[rk] += 1
            else:
                idx = 10 ** 6                               # overflow: parked on the floor below
        try:
            self.put(n, self.L.tray_slot(rk, idx)[:2] + self.rng.uniform(-1, 1, 2) * 0.002, self.rng.uniform(0, 2 * np.pi))
            self.where[n] = ("tray", rk, idx)
        except IndexError:        # more absent pieces than slots: park the extras on the floor, out of reach (irrelevant to play)
            k = self._off_n = getattr(self, '_off_n', -1) + 1
            self.put(n, (1.0 + 0.06 * (k % 8), -0.3 - 0.06 * (k // 8)), 0.0, z=0.0)      # spread-out grid on the floor, 0.06 m apart
            self.where[n] = ("off", rk, idx)
    mujoco.mj_forward(self.m, self.d)
    for _ in range(300):
        checked_step(self.m, self.d)
    return sq2name


SimWorld.setup = _setup
