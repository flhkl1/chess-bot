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
LOW_CARRY = True         # carry no higher than the path needs (#578 b); False: always the full carry height
CARRY_LAT = 0.002        # m: a standing piece whose footprint is nearer the carry's straight path than the two radii plus this is "on the path" (#578 b)
PAWN_H = 0.0345          # m: the wooden pawn (main's measure): the one piece lower than the set's tallest that a low carry clears by its own height
COLUMN = 0.03            # m: the last part of a descent (and the first of a lift) is straight along the column
CANDS_BATCH = 6         # grasp poses that clear, scanned for at a time; the next batch only when no place from the ones before it planned (#578)
CANDS_MAX = 36          # ... and no more than this many in all (the planning time is the real bound)
POSE_LOG = None         # the table builder (real/pose_table.py) sets a list: every grasp pose whose place plans is appended and the search goes on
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
MIN_CLEAR_BOARD = 0.0002 # m: to the board surface or the floor: no contact
HEADS_DEG = (45, 135, -45, -135, 0, 90, 180, -90)    # jaw headings relative to the board's file axis: diagonals first


class FastPlanError(RuntimeError):
    pass


def tallest_m(tw):
    """Height (m) of the tallest piece of the session's set (the twin's layout: the measured profiles, setup.piece_profiles). 12-07, the
    wooden set: queen 81 mm, king 73; the constants here were the plastic set's (TALLEST 55 mm), and a queen carried d6 -> d8 ran its base
    at ~67 mm over the board, through the 73 mm king on d7. The set's tallest, not the tallest piece on the board: the wooden bishop,
    knight and rook (~62 / 50 / 48 mm) still have the plastic profiles (36 / 40 / 33 mm) in the twin, so only the set's tallest bounds them."""
    return max(TALLEST, float(tw.L.tallest))


def low_carry_z(tw, name, ign, c_src, c_dst, gh, top_c, top_src, top_dst):
    """The carry height (TCP over top_c, m) a carry from c_src to c_dst needs, and no more (#578 b, the low carry): the piece's base `CARRY_CLEAR` over the
    tallest piece whose footprint is on the straight path (the two radii + CARRY_LAT), over a floor of COLUMN (the lift's straight part). A pawn counts by
    its height (PAWN_H), every other piece by the set's tallest: the wooden bishop, knight and rook have the plastic profiles in the twin (tallest_m).
    The clearance checks of the plan still decide whether it is clear."""
    r_c = float(tw.mo.piece_dims(name)[0])
    base = max(top_src, top_dst) + COLUMN
    a, b = np.asarray(c_src, float)[:2], np.asarray(c_dst, float)[:2]
    ab = b - a
    for n, xy, r, h in tw.mo.obstacles(exclude=ign):
        xy = np.asarray(xy, float)[:2]
        t = 0.0 if ab @ ab < 1e-12 else float(np.clip((xy - a) @ ab / (ab @ ab), 0.0, 1.0))
        if np.linalg.norm(xy - (a + t * ab)) < r_c + r + CARRY_LAT:
            top = float(tw.L.top_at(xy))
            base = max(base, top + (max(h, PAWN_H) if tw.mo.w.typ[n] == "P" else tallest_m(tw)) + CARRY_CLEAR)
    return base + gh - top_c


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
    VMAX[:] = V_PEAK
    if len(caps) == 5:
        VMAX[:] = np.where(caps > 0, np.minimum(caps * 0.97, V_PEAK), V_PEAK)
    return VMAX.copy()


def _section(qs, t_min=0.35, mark=None):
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
    T = max(t_min, PEAK_RATIO * float((np.abs(dq) / VMAX).max()))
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
TILTS = (0.0, 8.0, -8.0, 15.0, -15.0, 24.0, -24.0, 32.0, -12.0)    # deg (the slow planner's list), the approach axis leaning away from (+) / towards (-) the pan axis: vertical first; the
                                            # rank next to the base cannot be reached with vertical jaws (b8, 2...Nc6)
PLAN_BUDGET_S = 2.5      # s of search per pick-and-place before the move fails (the 10 s cap)


def _tilts_for(tw, xy):
    """TILTS, the one that suits a square at this distance from the pan axis first (measured on the long arm, 2026-12-05: at 280 mm (rank
    8) only -8..-24 reach the hover, at 306 mm (rank 7) 0..-24, from ~330 mm out the vertical)."""
    d = float(np.linalg.norm(np.asarray(xy, float)[:2] - np.asarray(tw.kin.pan_xy, float)[:2]))
    pref = float(np.interp(d, (0.28, 0.33, 0.45), (-12.0, 0.0, 8.0)))
    return sorted(TILTS, key=lambda t: abs(t - pref))


def _pose_table(tw, src, dst):
    """The grasp poses (heading, tilt, place (heading, tilt) that planned) of source square `src` that lifted to the carry height with the full planner on a bare board
    for a destination in the same direction (file offset 0, +, -) (calib/fastmove_poses_long.json, built by real/pose_table.py): they are tried first. The table only orders the
    search; the neighbours still veto a pose at run time. [] when there is none for this rig (another arm or board) or square."""
    t = _POSES.get("t")
    if t is None:
        import json
        from pathlib import Path
        p = Path(__file__).resolve().parents[2] / "calib" / "fastmove_poses_long.json"
        t = _POSES["t"] = json.loads(p.read_text()) if p.exists() else {}
    m = t.get("meta") or {}
    if not m or np.linalg.norm(np.asarray(m["pan_xy"], float) - np.asarray(tw.kin.pan_xy, float)[:2]) > 0.001 or abs(m["tallest"] - float(tw.L.tallest)) > 0.001:
        return []
    if dst is None:                      # a tray slot
        return []
    d = _file_of(dst) - _file_of(src)
    got = [(int(p[0]), float(p[1]), (int(p[2]), float(p[3])) if len(p) > 3 else None)
           for p in (t["poses"].get(src) or {}).get("0" if d == 0 else ("+" if d > 0 else "-"), [])]
    return got                                                   # fastest motion first (real/pose_table.py), every one within the 15 deg gate


_POSES = {}


def _file_of(sq):
    return ord(sq[0]) - 97


def _heading_of(rel_yaw):
    """The jaw heading (deg, on the HEADS15 grid's range: -165..180) of a yaw relative to the board."""
    h = int(round((np.degrees(rel_yaw) + 180.0) % 360.0 - 180.0))
    return 180 if h == -180 else h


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
    carry_zs = [carry_z]                                       # the heights to carry at, the first that plans and clears: the low carry (a square to a square) first
    if not isinstance(dst, tuple) and LOW_CARRY:
        z_low = low_carry_z(tw, name, (name,) + tuple(ignore), c_src, c_dst, gh, top_c, top_src, top_dst)
        if z_low < carry_z - 0.004:
            carry_zs.insert(0, z_low)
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

    unhinted = []                    # table poses whose table place did not plan here: searched in full after the poses without a table entry
    deferred = []                    # grasp poses that cannot lift to the carry height at their own tilt: tried in full only after the others

    placed = [None]                  # (heading, tilt) of the place that last planned

    def place_search(pick, hint=None, only_hint=False):
        """The carry and the place from one grasp pose, at the low carry height first and then at the full one. -> (ticks, kinds, checkpoints) or None."""
        for cz in carry_zs:
            res = place_at(pick, cz, hint, only_hint)
            if res is not None:
                return res
        return None

    def place_at(pick, carry_z, hint, only_hint):
        """The carry (at height carry_z) and the place from one grasp pose: the first heading and tilt that solves and clears. -> (ticks, kinds, checkpoints) or None.
        hint: a place (heading, tilt) to try first (the table's); only_hint: try nothing else."""
        rows_a, kinds_a, ck, qa, yaw_p, tp, ap, g_pt, g_open = pick
        tcp_p = np.asarray(tw.kin.fk(qa[-1][:5])[0], float)           # the piece in the jaw, for the carry's clearance: pressed against the fixed pad, along the jaw
        yaw_r = np.radians(tw.kin.tilt_yaw_deg(qa[-1][:5])[1])        # heading the grasp pose really has (the IK's yaw error is up to 0.03 rad: 0.5 mm at the pad)
        rel = tw.mo.cl.grip_rel(qa[-1], name, xy=tcp_p[:2] - rg * np.array([np.cos(yaw_r), np.sin(yaw_r)]))
        place_heads = list(_by_roll(HEADS15, yaw_board, yaw_p, tw.kin.pan_xy, c_src, c_dst))
        place_tilts = list(TILTS)
        if hint is not None and hint[0] in place_heads and hint[1] in place_tilts:
            place_heads.remove(hint[0]), place_tilts.remove(hint[1])
            place_heads.insert(0, hint[0]), place_tilts.insert(0, hint[1])
        if only_hint:
            if hint is None:
                return None
            place_heads, place_tilts = place_heads[:1], place_tilts[:1]
        for hd in place_heads:
            yaw = yaw_board + np.radians(hd)
            j = np.array([np.cos(yaw), np.sin(yaw)])
            p_pt = np.r_[c_dst + (rg + 0.0004) * j, top_dst + gh + 0.001]
            dyaw = (yaw - yaw_p + np.pi) % (2 * np.pi) - np.pi
            for td in place_tilts:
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
                rows_b, kinds_b = _place_rows(qa[-1], qb, qc, g_deep, g_open)
                worst = _clear(tw, rows_b, kinds_b, ign, held=name, rel=rel)
                if worst is not None:
                    w4 = worst[3] or ("?", "?", "?", "?")
                    WHY.append(f"{tag}: {worst[1] * 1000:.1f} mm ({worst[2]}, {w4[2]} / {w4[3]})")
                    continue
                placed[0] = (hd, td)
                return np.r_[rows_a, rows_b], kinds_a + kinds_b, ck
        return None

    heads = _by_room(tw, c_src, name, r_up, yaw_board, _by_roll(HEADS15, yaw_board, yaw0, tw.kin.pan_xy, p0[:2], c_src))
    table = [(hd, tp, ph) for hd, tp, ph in _pose_table(tw, src, dst if isinstance(dst, str) else None) if hd in heads]
    first = [(tp, hd) for hd, tp, ph in table]
    hints = {(tp, hd): ph for hd, tp, ph in table if ph is not None}      # where the carry of a table pose planned on the bare board: tried first            # the poses that are known to lift (#578), then every heading at each tilt
    combos = iter(first + [(tp, hd) for tp in _tilts_for(tw, c_src) for hd in heads if (tp, hd) not in first])     # every heading at the tilt that suits the square first: near the base only the
                                                                                  # tilts towards it reach at all (b8: -8..-24), and each failed IK costs ~20 ms

    def scan_more(n=CANDS_BATCH):
        """Scan on through the headings and tilts until n more grasp poses solve and clear. -> False when the planning time ran out."""
        got = len(cands)
        for tp_, hd_ in combos:
            if late():
                return False
            grasp_ok(hd_, tp_)
            if len(cands) - got >= n:
                break
        return True

    def candidates():
        """The grasp poses, a batch of CANDS_BATCH at a time (the least wrist turn first within a batch): the first batch is the one that nearly always plans;
        the next ones are asked for only when no place from the poses before them did (#578: next to the base a pose that grasps may not lift)."""
        done = 0
        while len(cands) < CANDS_MAX:
            if not scan_more():
                return
            new = cands[done:]
            if done == 0 and not new:      # the back rank: a few degrees decide (f8, 5...Be7: the gripper 0.6 mm into the h8 rook at -45 deg)
                for _, hd0, tp0 in sorted(near, reverse=True)[:4]:
                    for dh, dt in ((-5, 0), (5, 0), (-10, 0), (10, 0), (0, -4), (0, 4), (-5, -4), (5, -4), (-5, 4), (5, 4)):
                        if late():
                            return
                        if grasp_ok(hd0 + dh, tp0 + dt):
                            break
                    if len(cands) >= 3:
                        break
                new = cands[done:]
            if not new:
                return
            done = len(cands)
            known = [c for t_, h_ in first for c in new if (c[0], c[1]) == (h_, t_)]      # the table's poses in the table's order, the rest by wrist turn
            yield from known
            yield from sorted((c for c in new if c not in known), key=lambda c: abs(((yaw_board + np.radians(c[0]) - yaw0 + np.pi) % (2 * np.pi)) - np.pi))     # the least wrist turn first

    for hd, tp, oe in candidates():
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
                col_s = _up(g_pt, ap, COLUMN)       # a place from a pose that holds its tilt up to the carry height is found at once; one that must turn the wrist on the
                lift = _line(g_pt, col_s, 0.01) + _line(col_s, np.r_[col_s[:2], top_c + carry_zs[0]], 0.02)      # way up (next to the base) takes a whole search to find
                if (tp, hd) not in first and _ik_path(tw, lift, yaw, qa[-1], tilt=tp) is None:      # (a table pose is known to lift: no deferral)
                    deferred.append(pick)
                    continue
                if POSE_LOG is None and (tp, hd) in hints:
                    res = place_search(pick, hints[(tp, hd)], only_hint=True)      # the table's place first: ~10 ms; the whole search after the other poses
                    if res is None:
                        unhinted.append(pick)
                        continue
                    return res
                res = place_search(pick)
                if res is not None:
                    if POSE_LOG is not None:
                        POSE_LOG.append((hd, tp) + placed[0])
                        continue
                    return res                       # else the next grasp pose: the carry did not plan from this one (#578)
    for pick in unhinted:
        res = place_search(pick)
        if res is not None:
            return res
    for pick in sorted(deferred, key=lambda p: -abs(p[5])):       # the poses that lean furthest first (next to the base the lean is what buys the reach)
        res = place_search(pick)
        if res is not None:
            if POSE_LOG is not None:
                POSE_LOG.append((_heading_of(pick[4] - yaw_board), pick[5]) + placed[0])
                continue
            return res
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


def _place_rows(qg, qb, qc, g_deep, g_open):
    """Sections B (lift, carry, down) and C (retreat) timed, with the settle and the release between: (ticks (n, 6), kinds)."""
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
    while True:
        if held is not None and kinds[i] == "carry":
            d, who = cl.min_dist(rows[i], held=held, rel=rel, ignore=ign, detail=True, held_seen=True, exact=True)
        else:
            d, who = cl.min_dist(rows[i], ignore=ign, detail=True, exact=True)
        flat = who is not None and any(k in ("board", "floor") for k in (who[2], who[3]))
        if d < (MIN_CLEAR_BOARD if flat else MIN_CLEAR):
            return i, d, kinds[i], who
        slack = min(d, seen) - MIN_CLEAR     # #579: a reading is the nearest piece only inside the contact margin; past it, d is 1.0 or the floor's 0.05 cap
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
