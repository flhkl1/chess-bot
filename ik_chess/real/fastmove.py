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

import time

import chess
import numpy as np

from .twin import Plan

DT = 0.02
V_PEAK = 1.5             # rad/s peak joint speed (the long config's cap, max_speed_rad_s, is 1.6: retime() never stretches a fast move)
CAP_S = 10.0             # the hard cap: planning + the planned motion
HOVER_Z = 0.075          # m over the board top: the empty jaw's tips (~6 mm under the TCP) clear the king (53 mm) by ~15 mm
TALLEST = 0.055          # m: the tallest piece standing anywhere
CARRY_CLEAR = 0.012      # m: the carried piece's bottom over TALLEST
COLUMN = 0.03            # m: the last part of a descent (and the first of a lift) is straight along the column
PUSH_MARGIN = 0.004      # m: the fixed pad's stand-off from the piece before the close
OPEN_EXTRAS = (0.014, 0.011, 0.008, 0.006, 0.004)   # m: jaw opening beyond the piece, the widest that clears the neighbours (27 mm squares: 14 mm hit
                                                    # them at g1; the slow planner went down to 4 mm on the back rank)
CLOSE_RATE = 1.2         # rad/s of the jaw command while closing
OPEN_RATE = 1.5
SETTLE_S = 0.12          # still at the grasp / the place before the jaw moves
HOLD_S = 0.25            # the closed jaw held before the lift (the stall-mode check judges here)
SQUEEZE = 0.035          # rad: the planned hold, below the twin's pinch
MIN_CLEAR = 0.001        # m: twin clearance to every piece but the one moved (the slow planner ran at 1 mm)
MIN_CLEAR_BOARD = 0.0002 # m: to the board surface or the floor: no contact
HEADS_DEG = (45, 135, -45, -135, 0, 90, 180, -90)    # jaw headings relative to the board's file axis: diagonals first


class FastPlanError(RuntimeError):
    pass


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


def _section(qs, t_min=0.35):
    """Joint waypoints (k, 5) -> (ticks, 5): a cubic spline through them over the chord-length parameter, timed min-jerk (rest to rest)."""
    from scipy.interpolate import CubicSpline
    qs = np.asarray(qs, float)
    keep = [0] + [i for i in range(1, len(qs)) if np.abs(qs[i] - qs[i - 1]).max() > 1e-5]
    qs = qs[keep]
    if len(qs) < 2:
        return qs[:1].copy()
    d = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(qs, axis=0), axis=1))]
    u = d / d[-1]
    sp = CubicSpline(u, qs, bc_type="natural") if len(qs) > 2 else None
    dense = np.linspace(0.0, 1.0, 400)
    if sp is None:
        dq = np.repeat((qs[1] - qs[0])[None], len(dense), 0)
    else:
        dq = sp(dense, 1)
    T = max(t_min, PEAK_RATIO * float(np.abs(dq).max()) / V_PEAK)
    n = max(2, int(np.ceil(T / DT)) + 1)
    s = _profile(n)
    return sp(s) if sp is not None else qs[0] + s[:, None] * (qs[1] - qs[0])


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


def plan(tw, board: chess.Board, mv: chess.Move, q0, cfg=None, tray_idx=None, cap_plan_time=True) -> Plan:
    """The fast plan of one board move from joints q0 (6). Plain moves, captures (the taken piece to the robot's tray first), castling (king
    then rook) and en passant; promotions are not handled here (FastPlanError: the caller falls back). -> Plan (ok) or FastPlanError."""
    t0 = time.time()
    if mv.promotion:
        raise FastPlanError("promotion: not in the fast path")
    L = tw.L
    tw._offsets = {}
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
    rw = float(getattr(cfg, "table_roll_window_deg", 0.0) or getattr(cfg, "roll_window_deg", 0.0) or 0.0) if cfg is not None else 0.0
    traj, kinds, ckpts = [np.asarray(q0, float).copy()], ["move"], []
    moved = []
    for src, dst, name in jobs:
        part = _plan_job(tw, L, traj[-1], src, dst, name, rw, moved)
        if part is None:
            raise FastPlanError(f"no fast plan for {src} -> {dst if isinstance(dst, str) else 'the tray'}: " + "; ".join(WHY))
        q_, k_, c_ = part
        base = len(traj)
        traj += list(q_)
        kinds += k_
        ckpts += [(base + i, h, lab) for i, h, lab in c_]
        moved.append(name)
    traj = np.array(traj)
    p = Plan(f"fast {mv.uci()}", traj, DT, checkpoints=ckpts, kinds=kinds)
    p.plan_s = time.time() - t0
    if (p.plan_s if cap_plan_time else 0.0) + p.duration_s > CAP_S:       # a plan made before the game: only its motion counts
        raise FastPlanError(f"over the {CAP_S:.0f} s cap: planned in {p.plan_s:.1f} s, moves for {p.duration_s:.1f} s")
    return p


WHY = []                 # per candidate, why the last _plan_job refused it (logged by plan())
TILTS = (0.0, 8.0, -8.0, 15.0, -15.0, 24.0, -24.0, 32.0)    # deg (the slow planner's list), the approach axis leaning away from (+) / towards (-) the pan axis: vertical first; the
                                            # rank next to the base cannot be reached with vertical jaws (b8, 2...Nc6)
PLAN_BUDGET_S = 2.5      # s of search per pick-and-place before the move fails (the 10 s cap)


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


def _plan_job(tw, L, q_start, src, dst, name, roll_window_deg, ignore):
    """One pick-and-place from square `src` to square `dst` (or ("tray", xyz)), from q_start (6). The pick and the place each take their own
    jaw heading (every 15 deg, the diagonals first), tilt and (the pick) opening: the first that solves and clears; the carry turns the jaw
    from one to the other (the piece rides against the fixed pad either way). -> (ticks (n, 6), kinds, checkpoints) or None."""
    WHY.clear()
    t_start = time.time()
    typ, gh, rg, hh = tw.mo.spec(name)
    r_up = float(tw.mo.rg_plan(name))
    c_src = np.asarray(L.square_xy(src), float)
    top_src = float(L.top_at(c_src))
    if isinstance(dst, tuple):
        c_dst = np.asarray(dst[1][:2], float)
        top_dst = float(dst[1][2])
    else:
        c_dst = np.asarray(L.square_xy(dst), float)
        top_dst = float(L.top_at(c_dst))
    g_pinch = float(tw.mo.g_for_gap(2 * rg))
    g_deep = max(g_pinch - 0.12, -0.17)
    g_hold = g_pinch - SQUEEZE
    carry_z = max(HOVER_Z, TALLEST + CARRY_CLEAR + gh)
    q_s = np.asarray(q_start, float)
    p0 = np.asarray(tw.kin.fk(q_s[:5])[0], float)
    tilt0, yaw0 = tw.kin.tilt_yaw_deg(q_s[:5])
    yaw_board = np.radians(L.yaw_deg)
    roll_lim = np.radians(roll_window_deg) if roll_window_deg > 0 else None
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
            qh = None
            for seed in (q_s, ready):                       # the start pose, then the ready pose: from the ready pose b8c6 found no grasp branch
                qh = _ik_path(tw, [_up(g_pt, ap, HOVER_Z - gh)], yaw, seed, tilt=tp, free_first=True)
                if qh is not None:
                    break
            qg = _ik_path(tw, [_up(g_pt, ap, COLUMN), g_pt], yaw, qh[0], tilt=tp) if qh is not None else None
            if qg is None:
                WHY.append(f"pick {hd}/t{tp:+.0f}: IK at the grasp")
                return False                                    # the opening does not change the IK
            if roll_lim is not None and max(abs(qh[0][4]), abs(qg[-1][4])) > roll_lim:
                WHY.append(f"pick {hd}/t{tp:+.0f}: roll {np.degrees(max(abs(qh[0][4]), abs(qg[-1][4]))):.0f} deg")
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

    for hd in _by_roll(HEADS15, yaw_board, yaw0, tw.kin.pan_xy, p0[:2], c_src):
        for tp in TILTS:
            if late():
                return None
            grasp_ok(hd, tp)
            if len(cands) >= 6:
                break
        if len(cands) >= 6:
            break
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
                h_src = _up(g_pt, ap, HOVER_Z - gh)
                a_pts = []
                if p0[2] < h_src[2] - 0.005:
                    a_pts.append(np.r_[p0[:2], h_src[2]])
                start = a_pts[-1] if a_pts else p0
                step = min(0.04, max(0.01, np.linalg.norm(h_src - start) * 0.35 / max(abs(dyaw0), 1e-3)))    # the jaw turns <= 0.35 rad per waypoint
                a_pts += _line(start, h_src, step)
                n_hover = len(a_pts)
                a_pts += _line(h_src, _up(g_pt, ap, COLUMN), 0.02) + _line(_up(g_pt, ap, COLUMN), g_pt, 0.01)
                f = np.r_[np.arange(1, n_hover + 1) / n_hover, np.ones(len(a_pts) - n_hover)]
                qa = _ik_path(tw, a_pts, yaw0 + f * dyaw0, q_s, tilt=tilt0 + f * (tp - tilt0))
                if qa is None:
                    WHY.append(f"{tag}: IK")
                    continue
                rmax = max(abs(q[4]) for q in qa)
                if roll_lim is not None and rmax > roll_lim:
                    WHY.append(f"{tag}: roll {np.degrees(rmax):.0f} deg")
                    continue
                rows, kinds, ck = _pick_rows(q_s, qa, n_hover, len(a_pts), g_open, g_deep, g_hold, name)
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
            k_src = np.r_[col_s[:2], top_src + carry_z]
            h_dst = np.r_[col_d[:2], top_dst + carry_z]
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
            qc = _ik_path(tw, _line(p_pt, _up(p_pt, ad, HOVER_Z - gh), 0.01), yaw, qb[-1], tilt=td)
            if qc is None:
                WHY.append(f"{tag}: IK of the retreat")
                continue
            rmax = max(abs(q[4]) for q in qb + qc)
            if roll_lim is not None and rmax > roll_lim:
                WHY.append(f"{tag}: roll {np.degrees(rmax):.0f} deg")
                continue
            rows_b, kinds_b = _place_rows(qa[-1], qb, qc, g_deep, g_open)
            worst = _clear(tw, rows_b, kinds_b, ign)
            if worst is not None:
                w4 = worst[3] or ("?", "?", "?", "?")
                WHY.append(f"{tag}: {worst[1] * 1000:.1f} mm ({worst[2]}, {w4[2]} / {w4[3]})")
                continue
            return np.r_[rows_a, rows_b], kinds_a + kinds_b, ck
    return None


def _by_roll(heads, yaw_board, yaw_from, pan_xy, xy_from, xy_to):
    """The headings (deg, from the board's file axis) sorted by the wrist roll they ask for: the arm pans by the angle the target turns about
    the base, so the heading that keeps the roll is the current one turned by that much (2026-12-04: a7a6 spent seconds turning the wrist)."""
    b = np.asarray(pan_xy, float)[:2]
    u, v = np.asarray(xy_from, float) - b, np.asarray(xy_to, float) - b
    keep = yaw_from + np.arctan2(u[0] * v[1] - u[1] * v[0], u @ v)
    return sorted(heads, key=lambda h: abs((yaw_board + np.radians(h) - keep + np.pi) % (2 * np.pi) - np.pi))


def _pick_rows(q_s, qa, n_hover, n_a, g_open, g_deep, g_hold, name):
    """Section A timed, the jaw opening on the way, then settle, close, hold: (ticks (n, 6), kinds, checkpoints)."""
    A = _section([q_s[:5]] + qa)
    gA = np.full(len(A), g_open)
    ramp = min(len(A), max(2, int(0.5 / DT)))
    gA[:ramp] = q_s[5] + (g_open - q_s[5]) * _minjerk(ramp)
    n_settle = max(1, int(SETTLE_S / DT))
    n_close = max(2, int(np.ceil((g_open - g_deep) / CLOSE_RATE / DT)))
    n_hold = max(1, int(HOLD_S / DT))
    rows, kinds, ck = [], [], []
    n_move = max(1, int(round(len(A) * n_hover / max(n_a, 1))))
    for i, q in enumerate(A[1:], start=1):
        rows.append(np.r_[q, gA[i]])
        kinds.append("move" if i < n_move else "approach")
    qg = A[-1]
    rows += [np.r_[qg, g_open]] * n_settle
    kinds += ["approach"] * n_settle
    rows += [np.r_[qg, g] for g in np.linspace(g_open, g_deep, n_close)]
    kinds += ["approach"] * n_close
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
    rows += [np.r_[qp, g] for g in np.linspace(g_deep, g_open, n_open)]
    kinds += ["carry"] * n_open
    for q in C[1:]:
        rows.append(np.r_[q, g_open])
        kinds.append("retreat")
    return np.array(rows), kinds


def _clear(tw, rows, kinds, ign):
    """The twin's clearance every third tick, the moved piece(s) ignored (it rides in the jaw, or the open jaw stands around it). -> None, or the
    first (tick, distance m, kind, who) under the bound."""
    for i in range(0, len(rows), 3):
        d, who = tw.mo.cl.min_dist(rows[i], ignore=ign, detail=True)
        flat = who is not None and any(k in ("board", "floor") for k in (who[2], who[3]))
        if d < (MIN_CLEAR_BOARD if flat else MIN_CLEAR):
            return i, d, kinds[i], who
    return None
