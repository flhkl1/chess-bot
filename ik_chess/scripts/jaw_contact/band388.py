"""Grasp-height band sweep (issue #192): for one piece set and type, sweep the grasp height around the chosen one (+-span mm, step mm) and at each height run grasp, lift/carry and
release of a real piece between a crowded start square and an open square on the other side of the board, both directions. The chosen height must sit inside a CONTIGUOUS band of clean runs at least `min_band` mm
wide and at least `margin` mm from both band edges. A band that touches the end of the sweep window counts as continuing (its edge is unknown, so it is not charged against the margin).

    python -m simtest.band --set polyhaven_staunton --type pawn --arm long --out band.json        (about 5 min per set x type; heavy tier: one dibs job each)
"""
from __future__ import annotations

import argparse
import time
import json
import sys
from pathlib import Path

import chess
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

TYPES = {"king": "K", "queen": "Q", "rook": "R", "bishop": "B", "knight": "N", "pawn": "P"}
NEIGHBOUR_MOVE_MM = 2.0                   # a neighbour displaced by more than this during grasp, carry or release fails the trial
OPEN_SQ = ("c4", "f4")                    # open squares on the queen side / king side of the 4th rank (nothing stands there at the start)


def evaluate_band(offsets_mm, ok, min_band=4.0, margin=1.0):
    """offsets_mm: sweep offsets from the chosen height (0 = the chosen one); ok: clean/not per offset. -> dict(passed, lo, hi, width, reason). Pure function (unit-tested)."""
    off = np.asarray(offsets_mm, float)
    ok = np.asarray(ok, bool)
    i0 = int(np.argmin(np.abs(off)))
    if not ok[i0]:
        return dict(passed=False, lo=None, hi=None, width=0.0, reason="the chosen height itself fails")
    lo = hi = i0
    while lo > 0 and ok[lo - 1]:
        lo -= 1
    while hi < len(ok) - 1 and ok[hi + 1]:
        hi += 1
    open_lo, open_hi = lo == 0, hi == len(ok) - 1          # the band reaches the window edge: it may continue beyond
    width = float(off[hi] - off[lo])
    m_lo = np.inf if open_lo else float(off[i0] - off[lo])
    m_hi = np.inf if open_hi else float(off[hi] - off[i0])
    okw = width >= min_band - 1e-9 or (open_lo and open_hi)
    passed = okw and m_lo >= margin - 1e-9 and m_hi >= margin - 1e-9
    reason = "" if passed else (f"band {off[lo]:+.1f}..{off[hi]:+.1f} mm is {width:.1f} mm wide (need {min_band}), margins {m_lo:.1f}/{m_hi:.1f} mm (need {margin})")
    return dict(passed=bool(passed), lo=float(off[lo]), hi=float(off[hi]), width=width, centre_shift_mm=float(0.5 * (off[lo] + off[hi])), reason=reason)


def runs_of(offsets_mm, ok):
    """All contiguous clean runs: [dict(lo, hi, width, centre)] (offsets or absolute heights, as given), widest first. Pure function (unit-tested)."""
    off = np.asarray(offsets_mm, float)
    ok = np.asarray(ok, bool)
    idx = np.flatnonzero(ok)
    out = []
    for r in (np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1) if len(idx) else []):
        out.append(dict(lo=float(off[r[0]]), hi=float(off[r[-1]]), width=float(off[r[-1]] - off[r[0]]), centre=float(0.5 * (off[r[0]] + off[r[-1]]))))
    return sorted(out, key=lambda b: -b["width"])


LIFT_MM = 15.0                            # the piece counts as lifted when it is this far above where it was first held
SLIP_TAIL = 0.25                          # the slip rate is read over the last quarter of the held time


def slip_rate_mm_s(slip_mm, dt):
    """Rate (mm/s) at which the slip was still growing over the last quarter of the held ticks (slip_mm: per tick, mm). 0 when too few ticks. Pure function (unit-tested)."""
    n = len(slip_mm)
    if n < 8:
        return 0.0
    k = max(2, int(n * SLIP_TAIL))
    return float(max(0.0, (slip_mm[-1] - slip_mm[-k]) / ((k - 1) * dt)))


def in_grasp_rotation_deg(R_piece, R_grip, axis0_in_gripper):
    """Angle (deg) between the piece's vertical axis seen in the GRIPPER frame now and at the first held sample (axis0_in_gripper): how far the piece has rotated in the jaws, independent of the approach tilt the
    planner chose (a perfectly held piece grasped at a 15 deg approach reads 15 deg from world vertical and 0 here). Spin about the piece's own axis is invisible (lathe pieces are symmetric). Pure function (unit-tested)."""
    v = np.asarray(R_grip, float).T @ np.asarray(R_piece, float)[:, 2]
    a = np.asarray(axis0_in_gripper, float)
    return float(np.degrees(np.arccos(np.clip(v @ a / (np.linalg.norm(v) * np.linalg.norm(a)), -1, 1))))


def in_grasp_spin_deg(R_piece, R_grip, R_rel0):
    """Rotation (deg, absolute) of the piece about ITS OWN vertical axis relative to the gripper since the first held sample (R_rel0 = R_grip.T @ R_piece then). Harmless for the rotationally symmetric pieces (pawn, rook,
    bishop, queen, king); only a knight's facing cares. REPORTED, never gating. Pure function (unit-tested)."""
    d = np.asarray(R_rel0, float).T @ (np.asarray(R_grip, float).T @ np.asarray(R_piece, float))
    return float(abs(np.degrees(np.arctan2(d[1, 0] - d[0, 1], d[0, 0] + d[1, 1]))))


def held_offset(piece_pos, tcp, R):
    """Piece position relative to the TCP, in the GRIPPER frame (R = the TCP frame's rotation, world <- gripper). In the world frame an off-centre piece that is rigidly held appears to move whenever the wrist turns
    (it measured 8-13 mm of 'slip' on holds that were rigid), so slip is the drift of THIS vector. Pure function (unit-tested)."""
    return np.asarray(R, float).T @ (np.asarray(piece_pos, float) - np.asarray(tcp, float))


def build_world(pset, arm="long", seed=5, near_gap=None, mu=None, contact=None):
    if pset == "measured":                       # the team's measured set (calib/piece_profiles.json) at its absolute size: the REAL-ANCHOR set (real arm: 28 mm pawn gripped cleanly at TCP 17.5 mm)
        from ik_chess.geometry import register_piece_profiles
        pset = register_piece_profiles(str(Path(__file__).resolve().parents[2] / "calib" / "piece_profiles.json"))
    from ik_chess.geometry import layout_for
    from ik_chess.world import SimWorld
    sq = {"long": 0.057, "extended": 0.040, "stock": 0.030}.get(arm, 0.057)
    try:
        from ik_chess import piece_sets as ps
        if pset in ps.SPECS:
            L = ps.layout_for_set(pset, arm, robot_white=True, **({} if near_gap is None else dict(near_gap=near_gap)))
        else:
            L = layout_for(sq, arm, two_robots=True, border=0.025, piece_set=pset, robot_white=True, **({} if near_gap is None else dict(near_gap=near_gap)))
    except ImportError:
        L = layout_for(sq, arm, two_robots=True, border=0.025, piece_set=pset, robot_white=True, **({} if near_gap is None else dict(near_gap=near_gap)))
    jc = None
    if contact == "stiff":          # the candidate pad contact of #364 (pair it with mu 0.8); never the default
        from ik_chess.scene import STIFF_PAD_CONTACT
        jc = STIFF_PAD_CONTACT
    w = SimWorld(L, seed=seed, arm=arm, offset_frac=0.10, knight_tidy=True, jaw_mu=mu, **({} if jc is None else dict(jaw_contact=jc)))   # trees from before #368 have no such argument
    w.setup(chess.Board())
    w.reset_arms()
    return w


def _grasp_contacts(w, mo, name):
    """Jaw contacts on the piece right after the grasp: [(z above the board mm, outward normal (world), force N)], nearest the piece first. Why a trial passes or fails at the same height (the pass/fail flips with the yaw draw)."""
    import mujoco
    pg = set(int(g) for g in mo.cl.piece_g[name])
    ag = set(int(g) for g in mo.cl.arm_g)
    out = []
    f6 = np.zeros(6)
    for i in range(w.d.ncon):
        c = w.d.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        if (g1 in pg and g2 in ag) or (g2 in pg and g1 in ag):
            mujoco.mj_contactForce(w.m, w.d, i, f6)
            out.append((round(1000 * (float(c.pos[2]) - w.L.board_top), 1), [round(float(v), 2) for v in c.frame[:3]], round(float(f6[0]), 2)))
    return sorted(out)[:8]


def one_trial(w, mo_factory, mo, name, src_xy, dst_xy, dst_sq):
    """-> (ok, why, mo, diag). diag: contacts at the close, the piece tilt at close and its worst tilt during the lift/carry, and the SLIP: the piece-to-TCP offset drift while held (mm)."""
    from ik_chess.motion import Fail
    diag = dict(retreat_move_mm=None, contacts=None, tilt_close=None, tilt_max=0.0, slip_mm=0.0, z_close_mm=None, tilt_lift=None, slip_rate_mm_s=0.0, rot_max_deg=0.0, rot_lift_deg=None, spin_max_deg=0.0)
    hist = []          # (z of the piece above its z at the first held sample, slip mm) per held tick: tilt after the LIFT and the slip RATE at the end of the carry (a hold can look fine and creep until it lets go)
    off0 = []
    ax0 = []
    rel0 = []
    others0 = {n: np.array(w.pos(n)[:2]) for n in w.names if n != name}          # neighbours before the trial: a grip that sweeps one aside is a failed grip

    def hook(srv):
        if mo.held != name:
            return
        try:
            tcp, R = w.kins[0].fk(srv.q()[:5])[:2]
            off = held_offset(w.pos(name), tcp, R)
            if not off0:
                off0.append(off)
                ax0.append(R.T @ w.mat(name)[:, 2])
                rel0.append(R.T @ w.mat(name))
            diag["spin_max_deg"] = max(diag["spin_max_deg"], round(in_grasp_spin_deg(w.mat(name), R, rel0[0]), 1))
            rot = in_grasp_rotation_deg(w.mat(name), R, ax0[0])
            diag["rot_max_deg"] = max(diag["rot_max_deg"], round(rot, 1))
            diag["slip_mm"] = max(diag["slip_mm"], round(1000 * float(np.linalg.norm(off - off0[0])), 2))
            diag["tilt_max"] = max(diag["tilt_max"], round(float(w.tilt_deg(name)), 1))
            hist.append((float(w.pos(name)[2]), float(np.linalg.norm(off - off0[0]))))
            if diag["tilt_lift"] is None and hist[-1][0] - hist[0][0] >= LIFT_MM / 1000.0:
                diag["tilt_lift"] = round(float(w.tilt_deg(name)), 1)
                diag["rot_lift_deg"] = round(rot, 1)
        except Exception as e:          # never changes the outcome, but never silent: a hook that fails would leave slip/rotation at 0 and every hold would look perfect
            diag["hook_error"] = f"{type(e).__name__}: {e}"[:80]
    w.clock.hooks.append(hook)
    try:
        try:
            mo.pick(name, src_xy)
            try:                                 # diagnostics must never change a trial's outcome
                diag["contacts"] = _grasp_contacts(w, mo, name)
                diag["tilt_close"] = round(float(w.tilt_deg(name)), 1)
                diag["z_close_mm"] = round(1000 * float(w.pos(name)[2] - w.L.board_top), 1)
            except Exception as e:
                diag["diag_error"] = f"{type(e).__name__}: {e}"[:80]
            mo.place(dst_xy)
            mo.srv.wait(1.0)                     # the arm is held with the retreat still queued (the same measure as tests/test_retreat_keeps_released_piece.py, #362/#372)
            before = np.array(w.pos(name), float)
            mo.go_home()                         # the retreat runs now
            mo.srv.wait(0.3)
            diag["retreat_move_mm"] = round(1000 * float(np.linalg.norm(np.array(w.pos(name), float)[:2] - before[:2])), 2)          # how far the retreat dragged the released piece (queen c2->b1 at 30 mm, stiff pads: 9.62 mm)
        except Fail as e:
            return False, f"{e.phase}: {e.why}"[:160], mo_factory(), diag
        except Exception as e:                       # TrackingError / TorqueInfeasible: a failed trial too
            return False, f"{type(e).__name__}: {e}"[:160], mo_factory(), diag
    finally:
        w.clock.hooks.remove(hook)
        try:
            diag["slip_rate_mm_s"] = round(slip_rate_mm_s([h[1] for h in hist], getattr(mo.srv, "dt", 0.005)), 3)
        except Exception as e:
            diag["diag_error"] = f"{type(e).__name__}: {e}"[:80]
    moved = max([float(np.linalg.norm(np.array(w.pos(n)[:2]) - q)) for n, q in others0.items()] + [0.0])
    diag["neighbour_move_mm"] = round(1000 * moved, 2)
    p = w.pos(name)
    L = w.L
    try:
        diag["place_err_mm"] = round(1000 * float(np.linalg.norm(np.asarray(p[:2]) - np.asarray(dst_xy)[:2])), 1)          # where the piece ended, from the square centre (a tilted hold lands off-centre)
    except Exception:
        pass
    if moved > NEIGHBOUR_MOVE_MM / 1000.0:
        return False, f"a neighbour moved {1000 * moved:.1f} mm", mo, diag
    if L.square_of_xy(p[:2]) != dst_sq:
        return False, f"landed on {L.square_of_xy(p[:2])}, not {dst_sq}", mo, diag
    if w.tilt_deg(name) > 5.0 or abs(p[2] - L.board_top) > 0.003:
        return False, f"not resting upright (tilt {w.tilt_deg(name):.0f} deg, z {1000 * (p[2] - L.board_top):.1f} mm)", mo, diag
    return True, "", mo, diag


_IK = dict(n=0)


def _count_ik_solves():
    """Count every Kin.solve call (the planner's IK) in this process: the cost of planning a grasp at a height (a TCP near the board made the kripner pawn plan 200x slower: 24k solves, #217)."""
    from ik_chess.arm import Kin
    if getattr(Kin.solve, "_counted", False):
        return
    orig = Kin.solve

    def solve(self, *a, **k):
        _IK["n"] += 1
        return orig(self, *a, **k)
    solve._counted = True
    Kin.solve = solve


def sweep(pset, typ, arm="long", span=3.0, step=0.5, seed=5, log=print, where="centre", yaws=("0", "20", "45", "rand"), near_gap=None, tcp_range=None, jaw_yaws=None, mu=None, contact=None):
    """Per yaw (degrees, or "rand" = a fresh random draw each trial): a fresh Skills for EVERY trial (no state carries over), both directions, per-direction result recorded.
    A height counts as clean only if it is clean at EVERY yaw: the opponent leaves the pieces at whatever yaw, so a band that holds at some yaws only is narrow."""
    from ik_chess.motion import Skills
    _count_ik_solves()
    w = build_world(pset, arm, seed, near_gap, mu, contact)
    L = w.L
    # the REAL start square of each piece comes from where it stands (L.square_of_xy), never from meta["piece_start"]: that label is mirrored along the files in this layout (w_P_3 is labelled e2 but stands on d2),
    # so putting a piece back on its labelled square dropped it onto its neighbour (every sweep before this fix tested a pawn overlapping another one)
    real_sq = {n: w.square_of(n) for n in w.names if n.startswith("w_" + TYPES[typ] + "_") and w.meta["piece_start"].get(n)}
    cands = [n for n, q in real_sq.items() if q]          # spare pieces (a second queen in the tray) have no start square
    # where="centre": the piece nearest the middle files; "edge": the piece farthest from them (a/h file): games grasp both, so both are swept
    dist = lambda n: abs("abcdefgh".index(real_sq[n][0]) - 3.5)          # noqa: E731
    name = (min if where == "centre" else max)(cands, key=dist)
    start_sq = real_sq[name]
    rng = np.random.default_rng(seed)

    def fresh(bias):
        w.reset_arms()
        mo = Skills(w, 0)
        mo.gh_bias = bias
        return mo
    base = fresh(0.0).spec(name)[1]
    offs = np.arange(-span, span + 1e-9, step) if tcp_range is None else np.arange(tcp_range[0], tcp_range[1] + 1e-9, step) - 1000 * base          # tcp_range: ABSOLUTE TCP heights (mm above the base)
    per_yaw = {y: [] for y in yaws}
    for d in offs:
        for y in yaws:
            dirs = {}
            diags = {}
            for src_sq, dst_sq in ((start_sq, OPEN_SQ[0]), (OPEN_SQ[1], start_sq)):
                yaw = 0.0 if jaw_yaws else (float(rng.uniform(0, 2 * np.pi)) if y == "rand" else np.deg2rad(float(y)))          # the PIECE's own yaw: irrelevant for a lathe piece (knights aside); the grip depends on the JAW heading
                w.put(name, L.square_xy(src_sq), yaw)
                mo = fresh(d / 1000.0)
                if jaw_yaws:                     # force the jaw-axis heading (world, deg) the planner would otherwise choose from the arm's current roll: 70-170 deg decided pass/fail of the same pawn grip in the full pipeline
                    mo.yaw_order = lambda yaws_, xy=None, f=np.deg2rad(float(y)): np.array([f])
                _n0, _t0 = _IK["n"], time.time()
                t_ok, t_why, _, t_diag = one_trial(w, lambda: fresh(d / 1000.0), mo, name, w.pos(name)[:2], L.square_xy(dst_sq), dst_sq)
                dirs[f"{src_sq}->{dst_sq}"] = "" if t_ok else t_why
                diags[f"{src_sq}->{dst_sq}"] = dict(t_diag, yaw_deg=round(float(np.degrees(yaw)), 1), ik_solves=_IK["n"] - _n0, trial_s=round(time.time() - _t0, 1))          # planning cost of the height (IK solves are deterministic, wall time is not)
            ok = not any(dirs.values())
            infeasible = any(v.startswith("plan_grasp") for v in dirs.values())          # no collision-free arm pose at this heading: the planner would never choose it, so it is neither a pass nor a fail of the grip
            per_yaw[y].append(dict(offset_mm=float(d), height_mm=1000 * (base + d / 1000.0), ok=ok, infeasible=infeasible, dirs=dirs, diag=diags))
            log(f"{pset} {typ} {where} {name} yaw {y:>4} {d:+.1f} mm (TCP {1000 * (base + d / 1000.0):.1f}): {'ok' if ok else 'FAIL ' + str(dirs)}")
    bands = {y: evaluate_band(offs, [r["ok"] for r in rows]) for y, rows in per_yaw.items()}
    allok = [all(per_yaw[y][k]["ok"] or per_yaw[y][k].get("infeasible") for y in yaws) for k in range(len(offs))]
    res = evaluate_band(offs, allok)
    runs = [dict(lo_mm=1000 * base + b["lo"], hi_mm=1000 * base + b["hi"], width_mm=b["width"], centre_mm=1000 * base + b["centre"]) for b in runs_of(offs, allok)]
    return dict(set=pset, type=typ, arm=arm, where=where, mu=float(w.meta.get("jaw_mu", 0.0)), piece=name, chosen_mm=1000 * base, per_yaw=per_yaw, band_per_yaw=bands, runs=runs, **res)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--set", required=True)
    ap.add_argument("--type", required=True, choices=list(TYPES))
    ap.add_argument("--arm", default="long")
    ap.add_argument("--span", type=float, default=3.0)
    ap.add_argument("--step", type=float, default=0.5)
    ap.add_argument("--tcp-lo", type=float, default=None, help="absolute sweep: lowest TCP height (mm above the base); needs --tcp-hi (then --span is ignored)")
    ap.add_argument("--tcp-hi", type=float, default=None)
    ap.add_argument("--near-gap-mm", type=float, default=None, help="pan axis to the board's near playing edge (mm); default: the layout's own rule")
    ap.add_argument("--jaw-yaws", default=None, help="comma list of JAW headings (world deg) to force, e.g. 30,90,150,210,270,330; --yaws is then ignored")
    ap.add_argument("--yaws", default="0,20,45,rand")
    ap.add_argument("--where", choices=["centre", "edge"], default="centre")
    ap.add_argument("--mu", type=float, default=None, help="pad friction (default: the scene's 0.3)")
    ap.add_argument("--contact", choices=["default", "stiff"], default="default", help="pad contact model (#364): stiff = scene.STIFF_PAD_CONTACT, pair with --mu 0.8")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    r = sweep(a.set, a.type, a.arm, a.span, a.step, where=a.where, yaws=tuple((a.jaw_yaws or a.yaws).split(",")), jaw_yaws=bool(a.jaw_yaws), near_gap=None if a.near_gap_mm is None else a.near_gap_mm / 1000.0,
              tcp_range=None if a.tcp_lo is None else (a.tcp_lo, a.tcp_hi), mu=a.mu, contact=a.contact)
    Path(a.out).write_text(json.dumps(r, indent=1))
    print(json.dumps({k: v for k, v in r.items() if k != "per_yaw"}))


if __name__ == "__main__":
    main()
