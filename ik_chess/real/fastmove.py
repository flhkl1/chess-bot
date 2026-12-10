"""Fast board moves for the long arm (2026-12-04, Jack: "a hard cap of 10 seconds per move, if it can't do that it fails, and it must be
smooth"). The physics-simulated planner took 10-200 s to plan a move and the rig ran it at x0.2 (~60 s), with a trip home and back each time.

Here a move is a few IK waypoints and three smooth sections, each a cubic spline through its waypoints (chord-length parameter) timed by
a minimum-jerk profile, so the arm only stops where the jaw works:
  A  from where the arm is: across at hover height, down the column over the piece (the jaw opening on the way), STOP: close;
  B  up to the carry height (the carried piece's bottom over the tallest piece), across, down the column over the target, STOP: open;
  C  straight up to the hover height: the next move starts there (no trip home between moves).
The jaw grips like the table picks: the fixed pad stands PUSH_MARGIN off the piece, opened OPEN_EXTRA wider than it, and the moving jaw
pushes the piece onto the pad (tolerant of a hand-placed piece a few mm off its square). Jaw headings: the board diagonals first (more room
between neighbours), within the wrist-roll window. Every third tick is checked against the twin's pieces (Motion.cl.min_dist); the
peak joint speed stays under the rig's cap, so retime() never stretches the move. The Plan carries the kinds and the grasp checkpoint the
Replayer's stall-mode grasp check, droop trims and place trim read, so the real run keeps every safety layer of the slow path."""
from __future__ import annotations

import contextlib
import time

import chess
import numpy as np

from .twin import Plan

DT = 0.02
V_PEAK = 1.5             # rad/s peak joint speed (the long config's cap, max_speed_rad_s, is 1.6: retime() never stretches a fast move)
CAP_S = 10.0             # the hard cap: planning + the planned motion
HOVER_Z = 0.075          # m over the board top: the lowest hover (the nov21 plastic set: the empty jaw's tips, ~6 mm under the TCP, ~15 mm over its 53 mm king)
HOVER_CLEAR = 0.022      # m: the hover's TCP over the tallest piece of the session's set (hover_z)
TALLEST = 0.055          # m: the lowest "tallest piece" a carry clears (the plastic set's king; tallest_m)
CARRY_CLEAR = 0.012      # m: the carried piece's bottom over the tallest piece
COLUMN = 0.03            # m: the last part of a descent (and the first of a lift) is straight along the column
PUSH_MARGIN = 0.004      # m: the fixed pad's stand-off from the piece before the close
OPEN_EXTRAS = (0.014, 0.011, 0.008, 0.006, 0.004)   # m: jaw opening beyond the piece, the widest that clears the neighbours (27 mm squares: 14 mm hit
                                                    # them at g1; the slow planner went down to 4 mm on the back rank)
CLOSE_RATE = 1.2         # rad/s of the jaw command while closing
OPEN_RATE = 1.5
SETTLE_S = 0.35          # still at the grasp / the place before the jaw moves (0.12 closed while the lift was still settling, 12-05)
FINESSE_RATE = 0.5       # rad/s of the jaw through the contact: fast to PRE_CONTACT short of the piece, then this slow (Jack, 12-05: "the
PRE_CONTACT = 0.003      # gripper should close with finesse"); the release starts this slowly too (m: the gap left before the fast part stops)
HOLD_S = 0.25            # the closed jaw held before the lift (the stall-mode check judges here)
SQUEEZE = 0.035          # rad: the planned hold, below the twin's pinch
MIN_CLEAR = 0.001        # m: twin clearance to every piece but the one moved (the slow planner ran at 1 mm)
FLOOR = 0.0              # m: the planned path's clearance floor to every standing piece (and the carried one) beyond MIN_CLEAR (setup.fast_clearance_floor_mm, 0 = MIN_CLEAR)
NEAR_ALL = 0.02          # m: nearer than this to anything, every tick is checked
MIN_CLEAR_BOARD = 0.0002 # m: to the board surface or the floor: no contact
LIFT_DPS = 0.0           # deg/s: > 0 = also lift the grasped piece straight up the pick column at this speed (setup.fast_lift_dps; 12-08: no help, the arm sticks at the reversal, +2-4 s a move)
COLUMN_DPS = 0.0         # deg/s: > 0 = stop at the hover and go down the grasp column at this joint speed (#597; setup.fast_column_dps, 0 = off)
HOVER_HOLD_S = 0.1       # s: the planned hold at the hover before the column (the replayer's hover gate waits there for the measured arm)
HEADS_DEG = (45, 135, -45, -135, 0, 90, 180, -90)    # jaw headings relative to the board's file axis: diagonals first


class FastPlanError(RuntimeError):
    pass


def tallest_m(tw):
    """Height (m) of the tallest piece of the session's set (the twin's layout: the measured profiles, setup.piece_profiles). 12-07, the
    wooden set: queen 81 mm, king 73; the constants here were the plastic set's (TALLEST 55 mm), and a queen carried d6 -> d8 ran its base
    at ~67 mm over the board, through the 73 mm king on d7. The set's tallest, not the tallest piece on the board: the wooden bishop,
    knight and rook (~62 / 50 / 48 mm) still have the plastic profiles (36 / 40 / 33 mm) in the twin, so only the set's tallest bounds them."""
    return max(TALLEST, float(tw.L.tallest))


def hover_z(tw):
    """The hover (m, the TCP over the board top under it): the empty jaw crosses the board there and the columns start there."""
    return max(HOVER_Z, tallest_m(tw) + HOVER_CLEAR)


def _minjerk(n):
    s = np.linspace(0.0, 1.0, n)
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


RAMP = 0.3               # fraction of a section spent speeding up (and again slowing down): sin^2 ramps, cruise between
PEAK_RATIO = 1.0 / (1.0 - RAMP)       # peak / average speed of that profile (min-jerk: 1.875)


def _profile(n):
    """s(t) on n ticks, 0 -> 1, rest to rest: sin^2 speed ramps over the first and last RAMP of the time, constant speed between (continuous
    acceleration, bounded jerk: smooth, and at the same peak speed ~30 % shorter than min-jerk)."""
    t = np.linspace(0.0, 1.0, n)
    v = np.ones(n)
    up, dn = t < RAMP, t > 1.0 - RAMP
    v[up] = np.sin(0.5 * np.pi * t[up] / RAMP) ** 2
    v[dn] = np.sin(0.5 * np.pi * (1.0 - t[dn]) / RAMP) ** 2
    s = np.r_[0.0, np.cumsum(0.5 * (v[1:] + v[:-1]) * np.diff(t))]
    return s / s[-1]


VMAX = np.full(5, V_PEAK)     # rad/s per joint (pan, lift, elbow, wrist flex, roll): V_PEAK, or the rig's measured cap if lower (set_speeds)


def set_speeds(cfg):
    """Time every section within the rig's per-joint caps (cfg.joint_speed_dps, the speeds the team measured the joints to follow):
    the replayer's retime() otherwise slows a whole plan to the slowest joint's ratio (2026-12-05: the first tour ran at x0.25)."""
    caps = np.radians(np.asarray(getattr(cfg, "joint_speed_dps", ()) or (), float)) if cfg is not None else np.zeros(0)
    global COLUMN_DPS, LIFT_DPS, FLOOR
    FLOOR = float(((getattr(cfg, "setup", None) or {}).get("fast_clearance_floor_mm", 0.0)) if cfg is not None else 0.0) / 1000.0
    LIFT_DPS = float(((getattr(cfg, "setup", None) or {}).get("fast_lift_dps", 0.0)) if cfg is not None else 0.0)
    COLUMN_DPS = float(((getattr(cfg, "setup", None) or {}).get("fast_column_dps", 0.0)) if cfg is not None else 0.0)
    VMAX[:] = V_PEAK
    if len(caps) == 5:
        VMAX[:] = np.where(caps > 0, np.minimum(caps * 0.97, V_PEAK), V_PEAK)
    return VMAX.copy()


def _section(qs, t_min=0.35, mark=None, vmax=None):
    """Joint waypoints (k, 5) -> (ticks, 5): a cubic spline through them over the chord-length parameter, timed min-jerk (rest to rest).
    mark: a waypoint index -> also the tick at which the section passes that waypoint."""
    from scipy.interpolate import CubicSpline
    qs = np.asarray(qs, float)
    keep = [0] + [i for i in range(1, len(qs)) if np.abs(qs[i] - qs[i - 1]).max() > 1e-5]
    qs = qs[keep]
    if len(qs) < 2:
        return (qs[:1].copy(), 0) if mark is not None else qs[:1].copy()
    d = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(qs, axis=0), axis=1))]
    u = d / d[-1]
    sp = CubicSpline(u, qs, bc_type="natural") if len(qs) > 2 else None
    dense = np.linspace(0.0, 1.0, 400)
    if sp is None:
        dq = np.repeat((qs[1] - qs[0])[None], len(dense), 0)
    else:
        dq = sp(dense, 1)
    T = max(t_min, PEAK_RATIO * float((np.abs(dq) / (VMAX if vmax is None else vmax)).max()))
    n = max(2, int(np.ceil(T / DT)) + 1)
    s = _profile(n)
    out = sp(s) if sp is not None else qs[0] + s[:, None] * (qs[1] - qs[0])
    if mark is None:
        return out
    k = max(i for i, j in enumerate(keep) if j <= mark)                # the kept waypoint at (or just before) the marked one
    return out, int(np.searchsorted(s, u[k]))


def _line(a, b, step=0.03):
    k = max(1, int(np.ceil(np.linalg.norm(np.asarray(b) - np.asarray(a)) / step)))
    return [np.asarray(a) + (np.asarray(b) - np.asarray(a)) * i / k for i in range(1, k + 1)]


IK_FAIL = [""]


def _ik_path(tw, pts, yaw, q_seed, tilt=0.0, tol_m=0.0015, free_first=False):
    """IK along `pts`, each seeded by the previous solution. yaw / tilt: one value, or one per point (the transit turns the jaw gradually:
    from the ready pose the roll had to swing 0.6 rad at the first waypoint). -> [q5] or None (no solution, or a jump: another arm branch)."""
    out, q = [], np.asarray(q_seed, float)[:5]
    yaws = np.broadcast_to(np.asarray(yaw, float), (len(pts),))
    tilts = np.broadcast_to(np.asarray(tilt, float), (len(pts),))
    for k, (p, yaw, tilt) in enumerate(zip(pts, yaws, tilts)):
        qn, perr, terr, yerr = tw.kin.solve(np.asarray(p, float), float(yaw), float(tilt), q, iters=80 if (free_first and k == 0) else 40)
        jump = np.abs(qn - q).max() > 0.6 and not (free_first and k == 0)          # free_first: a pose solved from far away (the pre-check)
        if perr > tol_m or terr > 1.5 or abs(yerr) > 0.03 or jump:      # terr: degrees (Kin.solve)
            IK_FAIL[:] = [f"point {k}/{len(pts)}: pos {perr * 1000:.1f} mm, tilt {terr:.1f} deg, yaw {yerr:+.2f}, jump {np.abs(qn - q).max():.2f} rad"]
            return None
        out.append(qn)
        q = qn
    return out


def plan(tw, board: chess.Board, mv: chess.Move, q0, cfg=None, tray_idx=None, cap_plan_time=True, where=None, aim=None, q_end=None,
         cap_s=CAP_S) -> Plan:
    """The fast plan of one board move from joints q0 (6). Plain moves, captures (the taken piece to the robot's tray first), castling (king
    then rook) and en passant; promotions are not handled here (FastPlanError: the caller falls back). -> Plan (ok) or FastPlanError.
    where: {square: (x, y)} where pieces stand off their square centre (the twin puts them there, the pick aims there); aim: xy -> xy, where
    to send the jaw to put a piece on xy (a calibrated landing correction; None: xy itself); q_end: end the plan there (the match's rest pose,
    by a smooth joint-space section) instead of over the last place. A q0 well above the hover height (the rest pose) is left the same way."""
    t0 = time.time()
    if mv.promotion:
        raise FastPlanError("promotion: not in the fast path")
    L = tw.L
    tw._offsets = {k: tuple(map(float, v)) for k, v in (where or {}).items()}
    tw._aim = aim
    tw._fast_scene = None
    tw._begin(np.asarray(q0, float), board)
    jobs = []                                               # (from (xy, top), to (xy, top), body name)
    if board.is_capture(mv):
        vsq = mv.to_square if not board.is_en_passant(mv) else chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square))
        vname = tw.player.sq2name[chess.square_name(vsq)]
        rk = 0
        idx = tw.w.tray_next[rk] if tray_idx is None else tray_idx
        slot = np.asarray(L.tray_slot(rk, idx), float)
        jobs.append((chess.square_name(vsq), ("tray", slot), vname))
    jobs.append((chess.square_name(mv.from_square), chess.square_name(mv.to_square), tw.player.sq2name[chess.square_name(mv.from_square)]))
    if board.is_castling(mv):
        r = chess.square_rank(mv.from_square)
        rf, rt = ((7, 5) if chess.square_file(mv.to_square) == 6 else (0, 3))
        jobs.append((chess.square_name(chess.square(rf, r)), chess.square_name(chess.square(rt, r)), tw.player.sq2name[chess.square_name(chess.square(rf, r))]))
    rr = float(getattr(cfg, "max_roll_range_deg", 0.0) or 0.0) if cfg is not None else 0.0
    band = RollBand(float(np.asarray(q0, float)[4]), np.radians(rr - ROLL_SPARE_DEG) if rr > 0 else None)
    if q_end is not None:
        band.take([float(np.asarray(q_end, float)[4])])     # the plan ends there: its roll is part of the plan's band
    traj, kinds, ckpts = [np.asarray(q0, float).copy()], ["move"], []
    tw._moved = {}                                          # name -> (x, y, z): where the pieces the jobs so far moved stand NOW (#581)
    try:
        with _moved_at(tw):
            for k, (src, dst, name) in enumerate(jobs):
                part = _plan_job(tw, L, traj[-1], src, dst, name, band, (), joint_start=(k == 0 and _far(tw, q0)))
                if part is None:
                    raise FastPlanError(f"no fast plan for {src} -> {dst if isinstance(dst, str) else 'the tray'}: " + "; ".join(WHY))
                q_, k_, c_ = part
                band.take(np.asarray(q_)[:, 4])
                base = len(traj)
                traj += list(q_)
                kinds += k_
                ckpts += [(base + i, h, lab) for i, h, lab in c_]
                tw._moved[name] = _landing(tw, L, dst)      # the later jobs and the way home check it THERE, not on the square the twin still has it on
            if q_end is not None:
                rows, why = _to_pose(tw, traj[-1], np.asarray(q_end, float))
                if rows is None:
                    raise FastPlanError(f"no clear way back to rest after {mv.uci()}: {why}")
                traj += list(rows)
                kinds += ["move"] * len(rows)
    finally:
        tw._moved = {}
    traj = np.array(traj)
    if band.width is not None and np.ptp(traj[:, 4]) > band.width + np.radians(ROLL_SPARE_DEG - 1.0):
        raise FastPlanError(f"the wrist roll travels {np.degrees(np.ptp(traj[:, 4])):.0f} deg between the waypoints (the cable allows {rr:.0f})")
    p = Plan(f"fast {mv.uci()}", traj, DT, checkpoints=ckpts, kinds=kinds)
    p.plan_s = time.time() - t0
    if cap_s is not None and (p.plan_s if cap_plan_time else 0.0) + p.duration_s > cap_s:     # a plan made before the game: only its motion counts
        raise FastPlanError(f"over the {cap_s:.0f} s cap: planned in {p.plan_s:.1f} s, moves for {p.duration_s:.1f} s")
    return p


def _landing(tw, L, dst):
    """(x, y, z) of the piece's body origin once a job has put it on `dst` (a square name, or ("tray", slot xyz)): the twin's put()."""
    if isinstance(dst, tuple):
        xyz = np.asarray(dst[1], float)
    else:
        xy = np.asarray((getattr(tw, "_aim", None) or (lambda p: np.asarray(p, float)))(L.square_xy(dst)), float)
        xyz = np.r_[xy[:2], float(L.top_at(xy))]
    return (float(xyz[0]), float(xyz[1]), float(xyz[2]) + 0.0005)


@contextlib.contextmanager
def _moved_at(tw):
    """While the jobs of one plan are planned, the twin's clearance sees the pieces in tw._moved at their NEW poses. The twin's world is not
    touched: the poses are written into the clearance object's own MuJoCo data, right after its _sync (instance-level, undone on exit). The
    piece of the job being planned is still passed in `ign` (it rides in the jaw, or the open jaw stands around it); the pieces of the jobs
    before it are real obstacles now (#581: the rook leg of e1g1 went 11.8 mm into the king on g1)."""
    cl = tw.mo.cl
    orig = cl._sync

    def sync(pd):
        sg = orig(pd)
        for n, (x, y, z) in tw._moved.items():
            a = tw.w.qadr[n]
            pd.qpos[a:a + 3] = (x, y, z)
        return sg

    cl._sync = sync
    try:
        yield
    finally:
        del cl._sync


ROLL_SPARE_DEG = 10.0    # of the cable's roll range per plan (max_roll_range_deg) kept for the splines' overshoot


class RollBand:
    """The wrist rolls of one plan must fit in `width` rad (the wrist camera's USB cable, max_roll_range_deg; the safety layer refuses a
    plan past it). Any heading is fine on its own; only the spread of the plan's rolls, from where it starts, counts (2026-12-05: the
    table's absolute +-95 deg window left b8 and f8 of the start position no grasp at all; their roomiest one needs +125..+150)."""

    def __init__(self, r0, width=None):
        self.lo = self.hi = float(r0)
        self.width = width

    def fits(self, *rolls):
        if self.width is None:
            return True
        return max(self.hi, *rolls) - min(self.lo, *rolls) <= self.width

    def take(self, rolls):
        self.lo, self.hi = min(self.lo, float(np.min(rolls))), max(self.hi, float(np.max(rolls)))

    def __str__(self):
        return f"the plan's roll band {np.degrees(self.lo):+.0f}..{np.degrees(self.hi):+.0f} deg (<= {np.degrees(self.width or 0):.0f})"


WHY = []                 # per candidate, why the last _plan_job refused it (logged by plan())
TILTS = (0.0, 8.0, -8.0, 15.0, -15.0, 24.0, -24.0, 32.0)    # deg (the slow planner's list), the approach axis leaning away from (+) / towards (-) the pan axis: vertical first; the
                                            # rank next to the base cannot be reached with vertical jaws (b8, 2...Nc6)
PLAN_BUDGET_S = 2.5      # s of search per pick-and-place before the move fails (the 10 s cap)


def _tilts_for(tw, xy):
    """TILTS, the one that suits a square at this distance from the pan axis first (measured on the long arm, 2026-12-05: at 280 mm (rank
    8) only -8..-24 reach the hover, at 306 mm (rank 7) 0..-24, from ~330 mm out the vertical)."""
    d = float(np.linalg.norm(np.asarray(xy, float)[:2] - np.asarray(tw.kin.pan_xy, float)[:2]))
    pref = float(np.interp(d, (0.28, 0.33, 0.45), (-12.0, 0.0, 8.0)))
    return sorted(TILTS, key=lambda t: abs(t - pref))


def _axis(tw, xy, tilt_deg):
    """Unit approach axis (pointing down into the piece), leaning tilt_deg away from the pan axis (Kin.solve's sign)."""
    rad = np.asarray(xy, float) - np.asarray(tw.kin.pan_xy, float)[:2]
    rad = rad / max(np.linalg.norm(rad), 1e-6)
    t = np.radians(tilt_deg)
    return np.r_[np.sin(t) * rad, -np.cos(t)]


def _up(p, a, dz):
    """The point dz higher than p along the column (the approach axis a, back up)."""
    return np.asarray(p, float) - (dz / -a[2]) * a


HEADS15 = (45, 135, -135, -45, 30, 60, 120, 150, -150, -120, -60, -30, 15, 75, 105, 165, -165, -105, -75, -15, 0, 90, 180, -90)


def _far(tw, q):
    """The arm stands well above the hover height (the match's rest pose): the first move leaves it by a joint-space section, not a line."""
    p = np.asarray(tw.kin.fk(np.asarray(q, float)[:5])[0], float)
    return bool(p[2] - tw.L.top_max > hover_z(tw) + 0.04)


def _plan_job(tw, L, q_start, src, dst, name, band, ignore, joint_start=False):
    """One pick-and-place from square `src` to square `dst` (or ("tray", xyz)), from q_start (6). The pick and the place each take their own
    jaw heading (every 15 deg, the diagonals first), tilt and (the pick) opening: the first that solves and clears; the carry turns the jaw
    from one to the other (the piece rides against the fixed pad either way). joint_start: q_start is far above the board (the rest pose):
    the arm goes to the hover over the piece in joint space. -> (ticks (n, 6), kinds, checkpoints) or None."""
    WHY.clear()
    t_start = time.time()
    typ, gh, rg, hh = tw.mo.spec(name)
    r_up = float(tw.mo.rg_plan(name))
    aim = getattr(tw, "_aim", None) or (lambda xy: np.asarray(xy, float))
    c_src = np.asarray(tw._offsets.get(src, L.square_xy(src)), float)       # where the piece stands (the twin put it there)
    top_src = float(L.top_at(c_src))
    if isinstance(dst, tuple):
        c_dst = np.asarray(dst[1][:2], float)
        top_dst = float(dst[1][2])
    else:
        c_dst = np.asarray(aim(L.square_xy(dst)), float)
        top_dst = float(L.top_at(c_dst))
    g_pinch = float(tw.mo.g_for_gap(2 * rg))
    g_deep = max(g_pinch - 0.12, -0.17)
    g_hold = g_pinch - SQUEEZE
    hover = hover_z(tw)
    carry_z = max(hover, tallest_m(tw) + CARRY_CLEAR + gh)   # the held piece hangs gh under the TCP: its base CARRY_CLEAR over the tallest piece
    top_c = max(float(L.top_max), top_src, top_dst)            # ... standing anywhere on the board (a tray slot is lower: the carry stays level)
    q_s = np.asarray(q_start, float)
    p0 = np.asarray(tw.kin.fk(q_s[:5])[0], float)
    tilt0, yaw0 = tw.kin.tilt_yaw_deg(q_s[:5])
    yaw_board = np.radians(L.yaw_deg)
    ign = (name,) + tuple(ignore)
    ready = np.asarray(tw.ready_q(), float)

    def late():
        if time.time() - t_start > PLAN_BUDGET_S:
            WHY.append(f"out of planning time ({PLAN_BUDGET_S:.1f} s)")
            return True
        return False

    pick = None
    cands = []                       # (heading, tilt, opening) whose grasp pose solves and clears, in search order
    near = []                        # (clearance m, heading, tilt): the near misses, refined on a finer grid below

    def grasp_ok(hd, tp):
        """The grasp pose of heading hd (deg) and tilt tp: solves, keeps the roll, clears at the widest opening that does. -> True / False."""
        yaw = yaw_board + np.radians(hd)
        j = np.array([np.cos(yaw), np.sin(yaw)])
        ap = _axis(tw, c_src, tp)
        best = None
        for oe in OPEN_EXTRAS:
            g_pt = np.r_[c_src + (r_up + min(PUSH_MARGIN, 0.5 * oe)) * j, top_src + gh]
            sol = _grasp_ik(tw, g_pt, ap, gh, yaw, tp, (ready, q_s))
            if sol is None:
                WHY.append(f"pick {hd}/t{tp:+.0f}: IK at the grasp")
                return False                                    # a narrower opening moves the pad <= 2 mm: the IK does not change
            qh, qg = sol
            if not band.fits(qh[0][4], qg[-1][4]):
                WHY.append(f"pick {hd}/t{tp:+.0f}: roll {np.degrees(qg[-1][4]):+.0f} deg outside {band}")
                return False
            d, who = tw.mo.cl.min_dist(np.r_[qg[-1], float(tw.mo.g_for_gap(2 * r_up + oe))], ignore=ign, detail=True)
            flat = who is not None and any(k in ("board", "floor") for k in (who[2], who[3]))
            if d >= (MIN_CLEAR_BOARD if flat else MIN_CLEAR):
                cands.append((hd, tp, oe))                      # the widest opening that clears
                return True
            best = d if best is None else max(best, d)
            WHY.append(f"pick {hd}/t{tp:+.0f}/{oe * 1000:.0f}mm: {d * 1000:.1f} mm at the grasp ({who[2] if who else '?'} / {who[3] if who else '?'})")
        if best is not None and best > -0.003:
            near.append((best, hd, tp))
        return False

    heads = _by_room(tw, c_src, name, r_up, yaw_board, _by_roll(HEADS15, yaw_board, yaw0, tw.kin.pan_xy, p0[:2], c_src))
    for tp in _tilts_for(tw, c_src):                  # every heading at the tilt that suits the square first: near the base only the
        for hd in heads:                              # tilts towards it reach at all (b8: -8..-24), and each failed IK costs ~20 ms
            if late():
                return None
            grasp_ok(hd, tp)
            if len(cands) >= 6:
                break
        if len(cands) >= 6:
            break
    r_from = float(q_s[4])
    cands.sort(key=lambda c: abs(((yaw_board + np.radians(c[0]) - yaw0 + np.pi) % (2 * np.pi)) - np.pi))   # the least wrist turn first
    if not cands:                    # the back rank: a few degrees decide (f8, 5...Be7: the gripper 0.6 mm into the h8 rook at -45 deg)
        for _, hd0, tp0 in sorted(near, reverse=True)[:4]:
            for dh, dt in ((-5, 0), (5, 0), (-10, 0), (10, 0), (0, -4), (0, 4), (-5, -4), (5, -4), (-5, 4), (5, 4)):
                if late():
                    return None
                if grasp_ok(hd0 + dh, tp0 + dt):
                    break
            if len(cands) >= 3:
                break
    for hd, tp, oe in cands:
        g_open = float(tw.mo.g_for_gap(2 * r_up + oe))
        yaw = yaw_board + np.radians(hd)
        j = np.array([np.cos(yaw), np.sin(yaw)])
        g_pt = np.r_[c_src + (r_up + min(PUSH_MARGIN, 0.5 * oe)) * j, top_src + gh]
        dyaw0 = (yaw - yaw0 + np.pi) % (2 * np.pi) - np.pi
        if True:
            if True:
                if late():
                    return None
                tag = f"pick {hd}/{oe * 1000:.0f}mm/t{tp:+.0f}"
                ap = _axis(tw, c_src, tp)
                h_src = _up(g_pt, ap, hover - gh)
                column = _line(h_src, _up(g_pt, ap, COLUMN), 0.02) + _line(_up(g_pt, ap, COLUMN), g_pt, 0.01)
                if joint_start:                                     # from the rest pose: joint space to the hover, then down the column
                    sol = _grasp_ik(tw, g_pt, ap, gh, yaw, tp, (ready, q_s))
                    qa = None if sol is None else sol[0] + sol[1]
                    n_hover, a_pts = 1, [h_src, _up(g_pt, ap, COLUMN), g_pt]
                else:
                    a_pts = []
                    if p0[2] < h_src[2] - 0.005:
                        a_pts.append(np.r_[p0[:2], h_src[2]])
                    start = a_pts[-1] if a_pts else p0
                    step = min(0.04, max(0.01, np.linalg.norm(h_src - start) * 0.35 / max(abs(dyaw0), 1e-3)))    # the jaw turns <= 0.35 rad per waypoint
                    a_pts += _line(start, h_src, step)
                    n_hover = len(a_pts)
                    a_pts += column
                    f = np.r_[np.arange(1, n_hover + 1) / n_hover, np.ones(len(a_pts) - n_hover)]
                    qa = _ik_path(tw, a_pts, yaw0 + f * dyaw0, q_s, tilt=tilt0 + f * (tp - tilt0))
                if qa is None:
                    WHY.append(f"{tag}: IK")
                    continue
                if not band.fits(*[q[4] for q in qa]):
                    WHY.append(f"{tag}: roll outside {band}")
                    continue
                g_pre = min(g_open, float(tw.mo.g_for_gap(2 * r_up + min(PUSH_MARGIN, 0.5 * oe) + PRE_CONTACT)))
                rows, kinds, ck = _pick_rows(q_s, qa, n_hover, len(a_pts), g_open, g_deep, g_hold, name, g_pre)
                worst = _clear(tw, rows, kinds, ign)
                if worst is not None:
                    w4 = worst[3] or ("?", "?", "?", "?")
                    WHY.append(f"{tag}: {worst[1] * 1000:.1f} mm ({worst[2]}, {w4[2]} / {w4[3]})")
                    continue
                pick = (rows, kinds, ck, qa, yaw, tp, ap, g_pt, g_open)
                break
    if pick is None:
        return None
    rows_a, kinds_a, ck, qa, yaw_p, tp, ap, g_pt, g_open = pick
    tcp_p = np.asarray(tw.kin.fk(qa[-1][:5])[0], float)           # the piece in the jaw, for the carry's clearance: pressed against the fixed pad, along the jaw
    yaw_r = np.radians(tw.kin.tilt_yaw_deg(qa[-1][:5])[1])        # heading the grasp pose really has (the IK's yaw error is up to 0.03 rad: 0.5 mm at the pad)
    rel = tw.mo.cl.grip_rel(qa[-1], name, xy=tcp_p[:2] - rg * np.array([np.cos(yaw_r), np.sin(yaw_r)]))
    for hd in _by_roll(HEADS15, yaw_board, yaw_p, tw.kin.pan_xy, c_src, c_dst):
        yaw = yaw_board + np.radians(hd)
        j = np.array([np.cos(yaw), np.sin(yaw)])
        p_pt = np.r_[c_dst + (rg + 0.0004) * j, top_dst + gh + 0.001]
        dyaw = (yaw - yaw_p + np.pi) % (2 * np.pi) - np.pi
        for td in TILTS:
            if late():
                return None
            tag = f"place {hd}/t{td:+.0f}"
            ad = _axis(tw, c_dst, td)
            # the jaw keeps the pick's tilt and heading only along the two columns (COLUMN long); up to the carry height, across and down to the
            # place column it turns and re-tilts gradually (f8: the tilted pick column could not climb to the carry height near the base)
            col_s, col_d = _up(g_pt, ap, COLUMN), _up(p_pt, ad, COLUMN)
            k_src = np.r_[col_s[:2], top_c + carry_z]
            h_dst = np.r_[col_d[:2], top_c + carry_z]
            b_pts = _line(g_pt, col_s, 0.01)
            nb0 = len(b_pts)
            mid = _line(col_s, k_src, 0.02) + _line(k_src, h_dst, 0.04) + _line(h_dst, col_d, 0.02)
            n_mid = max(len(mid), int(np.ceil(abs(dyaw) / 0.3)), int(np.ceil(abs(td - tp) / 8.0)))
            if n_mid > len(mid):                                  # enough waypoints that the jaw turns <= 0.3 rad (and tilts <= 8 deg) per step
                path = np.array([col_s, k_src, h_dst, col_d])
                seg = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
                u = np.linspace(0.0, seg[-1], n_mid + 1)[1:]
                mid = [np.array([np.interp(x, seg, path[:, k]) for k in range(3)]) for x in u]
            b_pts += mid
            nb1 = len(b_pts)
            b_pts += _line(col_d, p_pt, 0.01)
            fb = np.r_[np.zeros(nb0), np.arange(1, nb1 - nb0 + 1) / max(nb1 - nb0, 1), np.ones(len(b_pts) - nb1)]
            qb = _ik_path(tw, b_pts, yaw_p + fb * dyaw, qa[-1], tilt=tp + fb * (td - tp))
            if qb is None:
                WHY.append(f"{tag}: IK ({IK_FAIL[0]}; lift {nb0}, carry to {nb1})")
                continue
            qc = _ik_path(tw, _line(p_pt, _up(p_pt, ad, hover - gh), 0.01), yaw, qb[-1], tilt=td)
            if qc is None:
                WHY.append(f"{tag}: IK of the retreat")
                continue
            if not band.fits(*[q[4] for q in qa + qb + qc]):
                WHY.append(f"{tag}: roll outside {band}")
                continue
            n_lift = 1 + max(k for k, p_ in enumerate(b_pts) if np.abs(np.asarray(p_)[:2] - col_s[:2]).max() < 1e-6)
            rows_b, kinds_b = _place_rows(qa[-1], qb, qc, g_deep, g_open, n_col=nb1, n_lift=n_lift)
            worst = _clear(tw, rows_b, kinds_b, ign, held=name, rel=rel)
            if worst is not None:
                w4 = worst[3] or ("?", "?", "?", "?")
                WHY.append(f"{tag}: {worst[1] * 1000:.1f} mm ({worst[2]}, {w4[2]} / {w4[3]})")
                continue
            return np.r_[rows_a, rows_b], kinds_a + kinds_b, ck
    return None


_IK_MEMO = {}            # the grasp IK of a pick point, heading and tilt (from the ready pose's branch): the board does not move, so a square's
                         # grasp poses are solved once per process (991 IK solves planned one move, 2.5 s of 3.3: 2026-12-05)


def _aligned(tw, seed, p, yaw):
    """`seed` with the pan turned toward p and the wrist roll turned so the jaw heading is `yaw`: from the ready pose (roll -84 deg) the
    damped IK reaches ~30 % more of a square's headings and tilts that way (e7: 93 of 192 against 71)."""
    s = np.asarray(seed, float).copy()
    lo, hi = tw.jlo, tw.jhi
    wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
    b = np.asarray(tw.kin.pan_xy, float)[:2]
    now = np.asarray(tw.kin.fk(s[:5])[0], float)[:2] - b
    s[0] = np.clip(s[0] + wrap(np.arctan2(p[1] - b[1], p[0] - b[0]) - np.arctan2(now[1], now[0])), lo[0], hi[0])
    s[4] += wrap(yaw - tw.kin.tilt_yaw_deg(s[:5])[1])
    s[4] += -2 * np.pi if s[4] > hi[4] else (2 * np.pi if s[4] < lo[4] else 0.0)
    return s


def _grasp_ik(tw, g_pt, ap, gh, yaw, tilt, seeds):
    """(hover [q5], column [q5, q5]) of the grasp at g_pt (heading yaw, tilt deg), or None. Tried from the first seed turned toward the
    target (_aligned), then from each seed as it is; the first two (the ready pose's) results are remembered."""
    hover = hover_z(tw)
    key = (tuple(np.round(np.asarray(g_pt, float) / 0.00025).astype(int)), round(float(yaw), 3), round(float(tilt), 2), round(float(gh), 4),
           round(hover, 4))
    if key in _IK_MEMO:
        return _IK_MEMO[key]                                # solved, or known to have no solution from the ready pose's branches
    seeds = [_aligned(tw, seeds[0], _up(g_pt, ap, hover - gh), yaw)] + list(seeds)
    for k, seed in enumerate(seeds):
        qh = _ik_path(tw, [_up(g_pt, ap, hover - gh)], yaw, seed, tilt=tilt, free_first=True)
        qg = _ik_path(tw, [_up(g_pt, ap, COLUMN), g_pt], yaw, qh[0], tilt=tilt) if qh is not None else None
        sol = None if qg is None else (qh, qg)
        if sol is not None:
            if k <= 1:
                _IK_MEMO[key] = sol
            return sol
        if k == 1:
            _IK_MEMO[key] = None
    return None


FINGER_T, FINGER_HALF_W, NEIGHBOUR_R = 0.006, 0.010, 0.013     # m: the 2-D stand-ins of a jaw finger and a neighbouring piece's foot


def _by_room(tw, c, name, r_up, yaw_board, heads):
    """`heads` (deg) re-ordered by the room the neighbours leave the two fingers (the fixed one PUSH_MARGIN off the piece, the moving one
    open by the widest OPEN_EXTRAS), the most room first; the order given breaks ties (2 mm bins). A crowded back rank needs the
    diagonals (38.5 mm to a neighbour, 27.25 mm along a file or a rank); trying them first saves the twin's search most of its time."""
    moved = getattr(tw, "_moved", {})                                  # the pieces earlier jobs moved stand at their new poses (#581)
    nb = [np.asarray(moved[n][:2] if n in moved else tw._offsets.get(sq, tw.L.square_xy(sq)), float) for sq, n in tw.player.sq2name.items() if n != name]
    nb = [p for p in nb if np.linalg.norm(p - c) < 0.06]
    if not nb:
        return list(heads)

    def room(hd):
        yaw = yaw_board + np.radians(hd)
        j, k = np.array([np.cos(yaw), np.sin(yaw)]), np.array([-np.sin(yaw), np.cos(yaw)])
        worst = 1.0
        for off in (r_up + PUSH_MARGIN + 0.5 * FINGER_T, -(r_up + OPEN_EXTRAS[0] + 0.5 * FINGER_T)):
            f = c + off * j
            for p in nb:
                d = p - f
                along, across = abs(d @ j) - 0.5 * FINGER_T, abs(d @ k) - FINGER_HALF_W      # distance to the finger's rectangle
                gap = np.hypot(max(along, 0.0), max(across, 0.0)) - NEIGHBOUR_R
                worst = min(worst, gap)
        return worst

    rank = {h: i for i, h in enumerate(heads)}
    return sorted(heads, key=lambda h: (-round(room(h) / 0.002), rank[h]))


def _by_roll(heads, yaw_board, yaw_from, pan_xy, xy_from, xy_to):
    """The headings (deg, from the board's file axis) sorted by the wrist roll they ask for: the arm pans by the angle the target turns about
    the base, so the heading that keeps the roll is the current one turned by that much (2026-12-04: a7a6 spent seconds turning the wrist)."""
    b = np.asarray(pan_xy, float)[:2]
    u, v = np.asarray(xy_from, float) - b, np.asarray(xy_to, float) - b
    keep = yaw_from + np.arctan2(u[0] * v[1] - u[1] * v[0], u @ v)
    return sorted(heads, key=lambda h: abs((yaw_board + np.radians(h) - keep + np.pi) % (2 * np.pi) - np.pi))


def _close_ramp(g_from, g_pre, g_to):
    """Jaw commands from g_from to g_to (closing): at CLOSE_RATE down to g_pre (short of the contact), then at FINESSE_RATE."""
    g_pre = min(max(g_pre, g_to), g_from)
    fast = np.linspace(g_from, g_pre, max(2, int(np.ceil((g_from - g_pre) / CLOSE_RATE / DT)) + 1))
    slow = np.linspace(g_pre, g_to, max(2, int(np.ceil((g_pre - g_to) / FINESSE_RATE / DT)) + 1))
    return list(fast) + list(slow[1:])


def _pick_rows(q_s, qa, n_hover, n_a, g_open, g_deep, g_hold, name, g_pre=None):
    """Section A timed, the jaw opening on the way, then settle, close, hold: (ticks (n, 6), kinds, checkpoints)."""
    if COLUMN_DPS > 0 and n_hover >= 1:
        # #597: stop at the hover (the replayer's hover gate waits for the arm there), then go down the column at a speed the servos track under
        # LeRobot's goal clamp, so the executed path IS the planned one. The cost: a stop and ~1 s a pick.
        wps = [q_s[:5]] + list(qa)
        A1 = _section(wps[:n_hover + 1])
        A2 = _section(wps[n_hover:], vmax=np.minimum(VMAX, np.radians(COLUMN_DPS) * 0.97))
        hold = np.repeat(A1[-1:], max(1, int(HOVER_HOLD_S / DT)), axis=0)
        A = np.r_[A1, hold, A2[1:]]
        n_move = len(A1) + len(hold) - 1
    else:
        A, n_move = _section([q_s[:5]] + qa, mark=n_hover)                # the "move" part ends at the hover over the piece
    n_move = max(1, n_move)
    gA = np.full(len(A), g_open)
    ramp = min(len(A), max(2, int(0.5 / DT)))
    gA[:ramp] = q_s[5] + (g_open - q_s[5]) * _minjerk(ramp)
    n_settle = max(1, int(SETTLE_S / DT))
    n_close = max(2, int(np.ceil((g_open - g_deep) / CLOSE_RATE / DT)))
    n_hold = max(1, int(HOLD_S / DT))
    rows, kinds, ck = [], [], []
    for i, q in enumerate(A[1:], start=1):
        rows.append(np.r_[q, gA[i]])
        kinds.append("move" if i < n_move else "approach")
    qg = A[-1]
    rows += [np.r_[qg, g_open]] * n_settle
    kinds += ["approach"] * n_settle
    close = _close_ramp(g_open, g_open if g_pre is None else g_pre, g_deep)
    rows += [np.r_[qg, g] for g in close]
    kinds += ["approach"] * len(close)
    rows += [np.r_[qg, g_deep]] * n_hold
    kinds += ["approach"] * n_hold
    ck.append((len(rows) - 1, float(g_hold), f"grasp {name}"))
    return np.array(rows), kinds, ck


def _place_rows(qg, qb, qc, g_deep, g_open, n_col=None, n_lift=None):
    """Sections B (lift, carry, down) and C (retreat) timed, with the settle and the release between: (ticks (n, 6), kinds)."""
    slow = np.minimum(VMAX, np.radians(COLUMN_DPS) * 0.97) if COLUMN_DPS > 0 else None
    slow_lift = np.minimum(VMAX, np.radians(LIFT_DPS) * 0.97) if LIFT_DPS > 0 else None
    n_lift = n_lift if slow_lift is not None else None
    cuts = sorted({c for c, v in ((n_lift, slow_lift), (n_col, slow)) if v is not None and c and 0 < c < len(qb)})
    if cuts:                       # #597: the lift-off straight up the pick column (n_lift: until the carried piece is above the tallest piece) and the descent
        wps = [qg] + list(qb)      # onto the place (n_col) run at a joint speed the servos track under LeRobot's goal clamp; the carry between is full speed
        bounds = [0] + cuts + [len(wps) - 1]
        parts = []
        for lo, hi in zip(bounds[:-1], bounds[1:]):
            seg = _section(wps[lo:hi + 1], vmax=slow_lift if (lo == 0 and n_lift in cuts) else slow if (lo == n_col and n_col in cuts) else None)
            if parts and lo == n_col:                         # stopped over the target before the column
                parts.append(np.repeat(parts[-1][-1:], max(1, int(HOVER_HOLD_S / DT)), axis=0))
            parts.append(seg[1:] if parts else seg)
        B = np.concatenate(parts, axis=0)
    else:
        B = _section([qg] + qb)
    C = _section([qb[-1]] + qc, t_min=0.3)
    n_settle = max(1, int(SETTLE_S / DT))
    n_open = max(2, int(np.ceil(max(g_open - g_deep, 0.05) / OPEN_RATE / DT)))
    rows, kinds = [], []
    for q in B[1:]:
        rows.append(np.r_[q, g_deep])
        kinds.append("carry")
    qp = B[-1]
    rows += [np.r_[qp, g_deep]] * n_settle
    kinds += ["carry"] * n_settle
    g_mid = min(g_open, g_deep + 0.1)                             # the first ~6 deg of the release slowly: the piece is let go, not flicked
    opening = list(np.linspace(g_deep, g_mid, max(2, int(np.ceil((g_mid - g_deep) / FINESSE_RATE / DT)) + 1)))
    opening += list(np.linspace(g_mid, g_open, max(2, int(np.ceil(max(g_open - g_mid, 1e-3) / OPEN_RATE / DT)) + 1))[1:])
    rows += [np.r_[qp, g] for g in opening]
    kinds += ["carry"] * len(opening)
    for q in C[1:]:
        rows.append(np.r_[q, g_open])
        kinds.append("retreat")
    return np.array(rows), kinds


# m: how far any point of the arm (with a held piece) can be from each joint's axis, beyond the joint: pan, lift, elbow, wrist flex,
# roll, jaw. A step of dq moves no point further than |dq| . REACH, which bounds how far the arm can travel between two clearance checks.
REACH = np.array([0.70, 0.70, 0.42, 0.18, 0.10, 0.06])


def _clear(tw, rows, kinds, ign, held=None, rel=None):
    """The twin's clearance along the ticks, the moved piece(s) ignored (it rides in the jaw, or the open jaw stands around it). Checked
    by conservative advancement: after a check that finds d of room, the ticks the arm reaches before it can have travelled d (the joint
    steps summed, times REACH) need no check of their own; near a piece that is every tick, in the open a check every few cm (#439: a
    fixed every-third-tick check let the jaw move centimetres unchecked at 1.5 rad/s). -> None, or the first (tick, distance m, kind, who)
    under the bound. held, rel (the piece's pose in the gripper frame): the carried piece rides in the jaw on the "carry" ticks and is
    checked against the standing pieces there like the arm (#579: the carry height only clears what stands below the path, not what
    stands beside the place square)."""
    rows = np.asarray(rows, float)
    step = np.r_[0.0, np.cumsum(np.abs(np.diff(rows, axis=0)) @ REACH)]     # bound on any point's path length from tick 0
    i, n = 0, len(rows)
    cl = tw.mo.cl
    seen = float(cl.visible_range()) if hasattr(cl, "visible_range") else 0.0      # how far a reading can be trusted (#579); unknown: check every tick
    thr = max(MIN_CLEAR, FLOOR)                  # #597: the planned path keeps at least this far from every standing piece and the carried one
    veto0 = getattr(cl, "housing_veto", None)
    if veto0 is not None:
        cl.housing_veto = max(veto0, thr)        # ...and the measured wrist camera housing counts like any arm geom inside it (default: only inside 2 mm)
    try:
        return _clear_scan(tw, cl, rows, kinds, ign, held, rel, step, seen, thr)
    finally:
        if veto0 is not None:
            cl.housing_veto = veto0


def _clear_scan(tw, cl, rows, kinds, ign, held, rel, step, seen, thr):
    i, n = 0, len(rows)
    while True:
        if held is not None and kinds[i] == "carry":
            d, who = cl.min_dist(rows[i], held=held, rel=rel, ignore=ign, detail=True, held_seen=True)
        else:
            d, who = cl.min_dist(rows[i], ignore=ign, detail=True)
        flat = who is not None and any(k in ("board", "floor") for k in (who[2], who[3]))
        if d < (MIN_CLEAR_BOARD if flat else thr):
            return i, d, kinds[i], who
        if d < NEAR_ALL:                     # #597: within 2 cm of anything every tick is checked (the planned path of d1e2 held -1.35 mm between skipped checks)
            i += 1
            if i >= n:
                return None
            continue
        slack = min(d, seen) - thr           # #579: a reading is the nearest piece only inside the contact margin; past it, d is 1.0 or the floor's 0.05 cap
        k = int(np.searchsorted(step, step[i] + slack, side="left"))     # the first tick the arm may have travelled `slack` by
        i = max(k, i + 1)
        if i >= n:             # the last tick was checked (a slack <= 0 steps one tick at a time)
            return None


def _to_pose(tw, q_from, q_to, ign=(), ups=(0.0, 0.06, 0.12)):
    """One smooth joint-space section from q_from (6) to q_to (6), the jaw turning to q_to's on the way, checked against the twin (the
    pieces named in `ign` ignored). When the direct section touches something, the arm first rises 6 (then 12) cm along the board normal.
    -> (rows (n, 6), not repeating q_from; None) or (None, why)."""
    q_from, q_to = np.asarray(q_from, float), np.asarray(q_to, float)
    p = np.asarray(tw.kin.fk(q_from[:5])[0], float)
    tilt, yaw = tw.kin.tilt_yaw_deg(q_from[:5])
    why = []
    for up in ups:
        qs = [q_from[:5]]
        if up > 0:
            qv = _ik_path(tw, [p + np.array([0.0, 0.0, up])], yaw, q_from, tilt=tilt)
            if qv is None:
                why.append(f"up {up * 100:.0f} cm: IK")
                continue
            qs += qv
        S = _section(qs + [q_to[:5]], t_min=0.3)
        g = q_from[5] + (q_to[5] - q_from[5]) * _minjerk(len(S))
        rows = np.c_[S, g][1:]
        worst = _clear(tw, rows, ["move"] * len(rows), ign)
        if worst is None:
            return rows, None
        w4 = worst[3] or ("?", "?", "?", "?")
        why.append(f"up {up * 100:.0f} cm: {worst[1] * 1000:.1f} mm ({w4[2]} / {w4[3]})")
    return None, "; ".join(why)


def transit(tw, board: chess.Board, q_from, q_to, where=None, ignore=()) -> Plan:
    """A checked joint-space move from q_from to q_to (6) over `board` (pieces at `where`; the pieces on the squares in `ignore` not
    checked): to and from the match's rest pose. -> Plan or FastPlanError."""
    t0 = time.time()
    tw._offsets = {k: tuple(map(float, v)) for k, v in (where or {}).items()}
    tw._fast_scene = None
    tw._begin(np.asarray(q_from, float), board)
    ign = tuple(tw.player.sq2name[s] for s in ignore if s in tw.player.sq2name)
    rows, why = _to_pose(tw, q_from, q_to, ign)
    if rows is None:
        raise FastPlanError(f"no clear way to the pose: {why}")
    p = Plan("fast transit", np.vstack([np.asarray(q_from, float)[None], rows]), DT, checkpoints=[], kinds=["move"] * (len(rows) + 1))
    p.plan_s = time.time() - t0
    return p


def _in_column(tw, q):
    """The jaw is down among the pieces: its TCP under the hover height over the board's highest point (a grasp, a place, a column)."""
    p = np.asarray(tw.kin.fk(np.asarray(q, float)[:5])[0], float)
    return bool(p[2] - tw.L.top_max < hover_z(tw) - 0.005)


def escape(tw, board: chess.Board, q_now, q_to, where=None, ignore=(), open_to=None) -> Plan:
    """Back to q_to (6) from a stop. Out of a grasp (the jaw down among the pieces: it closed on nothing, or a stop the human has cleared):
    open the jaw where the arm stands and rise COLUMN + 3 cm along the approach axis first. Then, and from anywhere above the hover height
    straight away, a checked joint-space move to q_to (_to_pose: it rises 6 or 12 cm first when the direct one touches something). 12-07,
    2. c4: a #538 stall in the transit home (the move done, the jaw empty) asked for the rise up there, at the edge of the reach it had no IK,
    and the game died; a rise without IK now falls back to that checked move too. The pieces on the squares in `ignore` (the one the jaw
    was around) are not checked. -> Plan or FastPlanError."""
    t0 = time.time()
    q_now = np.asarray(q_now, float)
    tw._offsets = {k: tuple(map(float, v)) for k, v in (where or {}).items()}
    tw._fast_scene = None
    tw._begin(q_now, board)
    ign = tuple(tw.player.sq2name[s] for s in ignore if s in tw.player.sq2name)
    rows, no_rise = [q_now], ""
    if _in_column(tw, q_now):
        g_wide = float(open_to) if open_to is not None else max(float(q_now[5]), float(tw.mo.g_for_gap(0.045)))
        n_open = max(2, int(np.ceil(max(g_wide - q_now[5], 0.05) / OPEN_RATE / DT)))
        rows += [np.r_[q_now[:5], g] for g in np.linspace(q_now[5], g_wide, n_open)][1:]
        p = np.asarray(tw.kin.fk(q_now[:5])[0], float)
        tilt, yaw = tw.kin.tilt_yaw_deg(q_now[:5])
        a = _axis(tw, p[:2], tilt)
        qu = _ik_path(tw, _line(p, _up(p, a, COLUMN + 0.03), 0.01), yaw, q_now, tilt=tilt)
        if qu is None:
            no_rise = f"no straight way up out of the grasp ({IK_FAIL[0]}); "
        else:
            up = _section([q_now[:5]] + qu)
            rows += [np.r_[q, g_wide] for q in up[1:]]
    rest, why = _to_pose(tw, rows[-1], q_to, ign)
    if rest is None:
        raise FastPlanError(f"{no_rise}no clear way back to rest: {why}")
    traj = np.vstack([np.asarray(rows), rest])
    pl = Plan("fast escape", traj, DT, checkpoints=[], kinds=["move"] * len(traj))
    pl.plan_s = time.time() - t0
    return pl


# ---- the grasp IK, solved once for this board -------------------------------------------------------------------------------------
IK_FIELDS = ("arm", "setup", "robot_color", "board_model", "joint_residual", "shoulder_lift_min_deg", "shoulder_lift_max_deg", "joint_margin_deg",
             "planner_margin_deg", "home_q_deg", "ready_deg", "gripper_offset_deg", "arm_raise_m")


def memo_key(cfg) -> str:
    """What the remembered grasp IK depends on: the config and the calibration files it names, and the planner's grasp geometry."""
    import hashlib
    import json
    from pathlib import Path
    geo = {k: getattr(cfg, k, None) for k in IK_FIELDS}            # what shapes the arm and the board (never the speeds or the timing)
    h = hashlib.sha256(json.dumps(geo, sort_keys=True, default=str).encode())
    for f in (cfg.board_model, cfg.joint_residual):
        if f and Path(f).exists():
            h.update(Path(f).read_bytes())
    h.update(json.dumps([HOVER_Z, HOVER_CLEAR, COLUMN, PUSH_MARGIN, OPEN_EXTRAS, TILTS, HEADS15]).encode())
    return h.hexdigest()[:16]


def warm_squares(tw, squares, types=None):
    """Solve and remember the grasp IK grasp_ok asks for on `squares`: every piece type, heading and tilt, and
    each pad stand-off the openings use. -> how many were solvable."""
    ready = np.asarray(tw.ready_q(), float)
    yb = np.radians(tw.L.yaw_deg)
    names = {}
    for n in tw.w.names:                               # one body of each type stands for its type's grasp height and radius
        t = tw.mo.spec(n)[0]
        names.setdefault(t, n)
    ok = 0
    for sq in squares:
        c = np.asarray(tw.L.square_xy(sq), float)
        top = float(tw.L.top_at(c))
        for typ, n in names.items():
            if types is not None and typ not in types:
                continue
            _, gh, _, _ = tw.mo.spec(n)
            r_up = float(tw.mo.rg_plan(n))
            for tp in _tilts_for(tw, c):
                ap = _axis(tw, c, tp)
                for hd in HEADS15:
                    yaw = yb + np.radians(hd)
                    j = np.array([np.cos(yaw), np.sin(yaw)])
                    for m in sorted({min(PUSH_MARGIN, 0.5 * oe) for oe in OPEN_EXTRAS}):
                        ok += _grasp_ik(tw, np.r_[c + (r_up + m) * j, top + gh], ap, gh, yaw, tp, (ready, ready)) is not None
    return ok


def save_memo(path, key):
    import pickle
    with open(path, "wb") as f:
        pickle.dump({"key": key, "memo": _IK_MEMO}, f)


def load_memo(path, key) -> int:
    """Remember the grasp IK solved earlier for this board and calibration (scripts/long_arm/fast_warm.py). -> entries loaded."""
    import pickle
    from pathlib import Path
    if not Path(path).exists():
        return 0
    with open(path, "rb") as f:
        d = pickle.load(f)
    if d.get("key") != key:
        return 0
    _IK_MEMO.update(d["memo"])
    return len(d["memo"])


# ---- #598: the hover / corrected-descent split (both paths: Session.move_fast_first's wrist aim and Yuan's closed loop) -----------------------
# A pick-and-place is planned as before (plan()); the split only names the boundary #597's hover gate uses (the last "move" tick before the first
# "approach": the arm stands at the hover over the first piece it picks) and gives the two calls around the wrist look:
#   sp = plan_to_hover(tw, board, mv, q0, where, aim, q_end)      the plan + its hover tick + the hover section alone
#   <execute sp.hover (its end is the hover gate's tick: the replayer settles on the plan there), look, measure the piece's xy>
#   where2 = corrected_where(tw, board, where, sp.sq, xy_seen)    the look's shift applied to every piece (the arm's error is shared)
#   plan2 = replan_descent(tw, board, mv, q_measured, where2, aim, q_end)   the column, grasp, carry, place and retreat to the corrected target
# Nothing here duplicates the column or the pick search: replan_descent is plan() from the measured hover pose, so the search (and nearbase's
# changes to it), the slow column of #597 and the clearance check of every tick apply unchanged. Planning time is that of plan(): bound it
# with budget_s.
from dataclasses import dataclass  # noqa: E402


@dataclass
class HoverSplit:
    mv: chess.Move
    sq: str                  # the square of the first piece the plan picks (the victim of a capture)
    plan: Plan               # the whole plan (execute it as is when no look is wanted)
    i_hover: int             # the last tick of the approach to the hover (kinds[i_hover] == "move", kinds[i_hover + 1] == "approach")
    hover: Plan              # plan.traj[:i_hover + 1]: the arm from where it stood to the hover over `sq`
    plan_s: float = 0.0


def first_pick_square(board: chess.Board, mv: chess.Move) -> str:
    """The square the plan's first pick is on: the taken piece's for a capture (en passant: its own square), else the mover's."""
    if board.is_en_passant(mv):
        return chess.square_name(chess.square(chess.square_file(mv.to_square), chess.square_rank(mv.from_square)))
    return chess.square_name(mv.to_square if board.is_capture(mv) else mv.from_square)


def hover_tick(plan: Plan) -> int | None:
    """The last "move" tick before the plan's first "approach" run (None: no kinds, or no approach)."""
    kinds = plan.kinds or []
    for k in range(len(kinds) - 1):
        if kinds[k] == "move" and kinds[k + 1] == "approach":
            return k
    return None


def plan_to_hover(tw, board: chess.Board, mv: chess.Move, q0, where=None, aim=None, q_end=None, cap_s=None, budget_s=None) -> HoverSplit:
    """plan() of the move from joints q0, split at the hover over the first piece it picks. -> HoverSplit; FastPlanError as plan() raises it
    (and when the plan has no hover to stop at)."""
    global PLAN_BUDGET_S
    old = PLAN_BUDGET_S
    PLAN_BUDGET_S = old if budget_s is None else float(budget_s)
    try:
        p = plan(tw, board, mv, q0, where=where, aim=aim, q_end=q_end, cap_s=cap_s)
    finally:
        PLAN_BUDGET_S = old
    i = hover_tick(p)
    if i is None:
        raise FastPlanError(f"{mv.uci()}: the plan has no hover to stop at")
    h = Plan(f"{p.name} (to the hover)", p.traj[:i + 1].copy(), p.dt, kinds=list(p.kinds[:i + 1]))
    h.plan_s = p.plan_s
    return HoverSplit(mv, first_pick_square(board, mv), p, i, h, p.plan_s)


def corrected_where(tw, board: chess.Board, where, sq: str, xy_seen) -> dict:
    """`where` ({square: (x, y)} in the arm's frame) with every piece shifted by what the look found on `sq`: the look measures the arm's own
    error at the hover, which its neighbours share (match/hands.py, game 1, d2: the pawn alone moved 11.6 mm put the grasp into the king)."""
    where = dict(where or {})
    xy0 = np.asarray(where.get(sq, tw.L.square_xy(sq)), float)
    d = np.asarray(xy_seen, float)[:2] - xy0
    return {chess.square_name(t): (float(np.asarray(where.get(chess.square_name(t), tw.L.square_xy(chess.square_name(t))), float)[0] + d[0]),
                                   float(np.asarray(where.get(chess.square_name(t), tw.L.square_xy(chess.square_name(t))), float)[1] + d[1]))
            for t in board.piece_map()}


def replan_descent(tw, board: chess.Board, mv: chess.Move, q_hover, where, aim=None, q_end=None, cap_s=None, budget_s=2.5) -> Plan:
    """The move planned again from the MEASURED hover pose q_hover (6) with the pieces where the look put them: first the short settle at the hover
    (the replayer's gate), then the slow column onto the corrected grasp, the carry, the place and the retreat; every tick is checked against the
    pieces at `where`. The search starts from the arm's own heading (the least wrist turn first), so a few mm of correction keeps the jaw's
    heading. -> Plan; FastPlanError when no clear grasp exists at the corrected target (the caller takes the piece out of the loop)."""
    global PLAN_BUDGET_S
    old = PLAN_BUDGET_S
    PLAN_BUDGET_S = old if budget_s is None else float(budget_s)
    try:
        return plan(tw, board, mv, q_hover, where=where, aim=aim, q_end=q_end, cap_s=cap_s)
    finally:
        PLAN_BUDGET_S = old


# ---- #598: fast stand-ins for what the closed loop asks the slow planner for (jog, hover over a point, leave / go home) ----------------------


def _ends_at(tw, plan):
    """Leave the twin's servo model at the plan's last pose, as a slow plan does (its simulation ends there): the closed loop's next calls
    (orient_clear, place_options, the next jog) read the twin's own state. -> plan."""
    try:
        tw.srv.set_pose(np.asarray(plan.traj[-1], float))
    except AttributeError:       # a fake twin without a servo model
        pass
    return plan


def jog(tw, q_start, target_xyz, tilt=0.0, yaw=None, speed=0.15, board=None, where=None, ignore=()) -> Plan:
    """Twin.plan_tcp_jog without the servo simulation: a straight Cartesian move of the TCP to target_xyz (scene frame, m) at jaw tilt `tilt` (deg)
    and heading `yaw` (default: the one it stands at). The slow jog's own IK points, the joint polyline timed like the servo model's follow() (constant
    max-joint speed `speed` rad/s, smoothstep ease) so the executed time is what the slow plan had; the jaw is held. With `board` the rows are
    checked against the pieces (pieces on the squares in `ignore` not; the slow jog had no check at all). -> Plan (ticks of DT, kinds None as the
    slow jog's) or FastPlanError (no IK, or the jaw would touch something)."""
    t0 = time.time()
    q0 = np.asarray(q_start, float)
    p0, _, j = tw.kin.tilt_yaw(q0[:5])
    yaw = float(np.arctan2(j[1], j[0])) if yaw is None else float(yaw)
    pts = tw.mo.line(p0, np.asarray(target_xyz, float))                  # the slow jog's own waypoints and IK (adaptive tilt, 0.6 mm), no servo simulation
    qs = tw.mo.ik_path(pts, [yaw] * len(pts), [tilt] * len(pts), q0, adapt=True)
    if qs is None:
        raise FastPlanError("jog: target not reachable")
    wp = [q0[:5]] + qs
    seg = np.array([np.abs(b - a).max() for a, b in zip(wp[:-1], wp[1:])])
    dur = seg / float(speed)
    T = max(float(dur.sum()), DT)
    cum = np.r_[0.0, np.cumsum(dur)]
    n = max(1, int(np.ceil(T / DT)))
    rows = [q0.copy()]
    for k in range(1, n + 1):
        s = k / n
        s = s * s * (3 - 2 * s)
        t = s * T
        i = min(int(np.searchsorted(cum, t, side="right")) - 1, len(dur) - 1)
        a = (t - cum[i]) / dur[i] if dur[i] > 0 else 1.0
        rows.append(np.r_[wp[i] + (wp[i + 1] - wp[i]) * min(a, 1.0), q0[5]])
    rows += [rows[-1].copy() for _ in range(int(round(0.2 / DT)))]       # the slow jog's srv.wait(0.2): the arm rests there before the next command
    rows = np.array(rows)
    if board is not None:
        key = (board.fen(), tuple(sorted((k, tuple(map(float, v))) for k, v in (where or {}).items())))
        if getattr(tw, "_fast_scene", None) != key:                  # the twin's world is set up once per position: _begin costs ~0.8 s
            tw._offsets = {k: tuple(map(float, v)) for k, v in (where or {}).items()}
            tw._begin(q0, board)
            tw._fast_scene = key
        ign = tuple(tw.player.sq2name[s] for s in ignore if s in tw.player.sq2name)
        worst = _clear(tw, rows[1:], ["move"] * (len(rows) - 1), ign)
        if worst is not None:
            raise FastPlanError(f"jog: {worst[1] * 1000:.1f} mm from something at tick {worst[0]} ({(worst[3] or (0, 0, '?', '?'))[2]} / {(worst[3] or (0, 0, '?', '?'))[3]})")
    p = Plan("fast jog", rows, DT)
    p.plan_s = time.time() - t0
    return _ends_at(tw, p)


def hover_at(tw, board: chess.Board, xy, z, q_start, where=None, ignore=(), budget_s=None) -> Plan:
    """Twin.plan_hover for ONE point: the TCP over (x, y) (scene frame) at z m over the board top, the jaw heading and tilt the first
    (the slow hover's own order) whose IK solves and whose way there clears the pieces (_to_pose: direct,
    else rising 6 / 12 cm first). The jaw is held. -> Plan or FastPlanError."""
    t0 = time.time()
    budget = PLAN_BUDGET_S if budget_s is None else budget_s
    q0 = np.asarray(q_start, float)
    tw._offsets = {k: tuple(map(float, v)) for k, v in (where or {}).items()}
    tw._fast_scene = None
    tw._begin(q0, board)
    ign = tuple(tw.player.sq2name[s] for s in ignore if s in tw.player.sq2name)
    xy = np.asarray(xy, float)[:2]
    p = np.r_[xy, float(tw.L.board_top) + float(z)]       # z over the board top, as Twin._plan_hover_impl
    yaw_now = tw.kin.tilt_yaw_deg(q0[:5])[1]
    # the same order as Twin._plan_hover_impl (the closed loop picks its grasp heading within 90 deg of the one the hover arrives with, and
    # needs it vertical-ish: tilt 0 first): jaw headings 60 deg apart, the nearest to the present one first, tilts 0, 8, -8, 16, 24
    from ik_chess.motion import YAWS
    yaws = sorted(YAWS[::6], key=lambda y: abs((y - yaw_now + np.pi) % (2 * np.pi) - np.pi))
    why = []
    for tp in (0.0, 8.0, -8.0, 16.0, 24.0):
        for yaw in yaws:
            if time.time() - t0 > budget:
                raise FastPlanError(f"hover: out of planning time ({budget:.1f} s): " + "; ".join(why[-3:]))
            qh = tw.mo.ik_path([p], [yaw], [tp], _aligned(tw, q0, p, yaw), adapt=True)      # the slow hover's own IK: the tilt may drift (e2 from the ready pose: 4 deg at the arm's heading)
            if qh is None:
                continue
            rows, w = _to_pose(tw, q0, np.r_[qh[0], q0[5]], ign)
            if rows is None:
                why.append(f"{np.degrees(yaw):.0f}/t{tp:+.0f}: {w}")
                continue
            pl = Plan("fast hover", np.vstack([q0[None], rows]), DT)
            pl.plan_s = time.time() - t0
            return _ends_at(tw, pl)
    raise FastPlanError("hover: no heading and tilt reaches it clear: " + "; ".join(why[-3:]))


HOME_DPS = 40.0          # deg/s: the peak joint speed of the two big moves between the parking and the ready pose. At the rig's per-joint caps (up to 60 deg/s) the
                         # fitted plant's wrist flex lags the plan by 18.9 deg and the replayer aborts (tracking error 18 deg, #454 saw 20.3 deg on the rig);
                         # at 40 the lead is 3.1 deg, and the move takes about what the slow planner's plan really took after retime() (6.8 s against 6.5 / 8.9 s)


@contextlib.contextmanager
def _capped(dps):
    old = VMAX.copy()
    VMAX[:] = np.minimum(VMAX, np.radians(dps) * 0.97)
    try:
        yield
    finally:
        VMAX[:] = old


def leave_home(tw, board: chess.Board, q_home, q_ready=None) -> Plan:
    """The parked arm to the ready pose by one checked joint-space move (Twin.plan_leave_home without the simulation). The stock rest pose is kept
    (nothing here changes the pan). -> Plan or FastPlanError."""
    with _capped(HOME_DPS):
        return _ends_at(tw, transit(tw, board, q_home, tw.ready_q() if q_ready is None else q_ready))


def go_home(tw, board: chess.Board, q_now, q_home) -> Plan:
    """From wherever the arm stands to the parking pose: straight up the column first when the jaw is down among the pieces, then one checked
    joint-space move (escape). -> Plan or FastPlanError."""
    with _capped(HOME_DPS):
        return _ends_at(tw, escape(tw, board, q_now, q_home))


def use_fast_planners(tw, budget_s=2.5, stats=None):
    """Make `tw` (a real.twin.Twin) plan the closed loop's four calls the fast way first: plan_tcp_jog, plan_hover (one square or point),
    plan_leave_home, plan_go_home. A call the fast planner refuses (FastPlanError) is made by the slow one as before. The one line a caller needs:
    `FM.use_fast_planners(session.twin)`. stats (a list) gets (name, fast?, seconds) per call. -> the list."""
    import types as _t
    stats = [] if stats is None else stats
    slow = {n: getattr(tw, n) for n in ("plan_tcp_jog", "plan_hover", "plan_leave_home", "plan_go_home")}

    ctx = {"board": None, "ign": []}

    def wrap(name, fast, slow_resets=True):
        def call(*a, **k):
            t0 = time.time()
            try:
                p = fast(*a, **k)
                stats.append((name, True, round(time.time() - t0, 3)))
                return p
            except FastPlanError as e:
                tw.last_fast_refusal = f"{name}: {e}"
                tw._fast_scene = None                       # the slow planner leaves its own world in the twin
                p = slow[name](*a, **k)
                stats.append((name, False, round(time.time() - t0, 3)))
                return p
        setattr(tw, name, call)

    def f_hover(board, squares, q_start, height=None, empty=False, xy=None):
        if empty or len(squares) != 1:
            raise FastPlanError("hover: only one point with the pieces on")
        key = squares[0]
        c = (xy or {}).get(key)
        if c is None:
            c = tw.L.square_xy(key)
        z = height or getattr(tw.cfg, "hover_height_m", 0.09)
        if ctx["board"] is None or ctx["board"].fen() != board.fen():
            ctx["ign"] = []
        ctx["board"] = board
        if key in tw.player.sq2name and key not in ctx["ign"]:
            ctx["ign"].append(key)                         # the hop's pieces (picked, taken) are in the jaw or around it: not obstacles of its jogs
        return hover_at(tw, board, c, z, q_start, budget_s=budget_s)

    def f_jog(q, xyz, tilt=0.0, yaw=None, speed=0.15):
        return jog(tw, q, xyz, tilt, yaw, speed, board=ctx["board"], ignore=tuple(ctx["ign"]))

    wrap("plan_tcp_jog", f_jog)
    wrap("plan_hover", f_hover)
    wrap("plan_leave_home", lambda q, board=None: leave_home(tw, board or chess.Board(), q))
    wrap("plan_go_home", lambda q, board=None: go_home(tw, board or chess.Board(), q, slow_home(tw)))
    return stats


def slow_home(tw):
    from ik_chess.arm import HOME_Q
    return np.asarray(HOME_Q, float)
