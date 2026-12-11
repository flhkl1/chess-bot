"""Why held pieces tilt, physics only (no rendering): the DEV episodes' target pieces (their render profiles from episodes.jsonl),
alone on the board, grasped with the grasp point exactly on the axis, for several push margins (the fixed pad's stand-off = how far
the moving jaw pushes the piece across the board before it is clamped), piece-board frictions, aim errors and two ways of choosing
the radius the planner uses. Reports the tilt in the jaw after a 30 mm lift and whether it held.

  python grasp_tilt_study.py SO101_XML RUN [RUN ...] [--workers 6]
"""
import argparse
import itertools
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from arm_long import LongArm  # noqa: E402
from grasp_world import JawWorld, tilt_deg  # noqa: E402

G_FROM_TCP = np.diag([-1.0, 1.0, -1.0])
PAD_LO, PAD_HI = -0.008, 0.006            # the jaws' parallel pad region, height relative to the TCP (JawShape bands)


def r_at(z, Z, R):
    return float(R[np.searchsorted(Z, z).clip(0, len(R) - 1)])


def r_span(z, Z, R):
    m = (Z >= z + PAD_LO) & (Z <= z + PAD_HI)
    return float(R[m].max()) if m.any() else r_at(z, Z, R)


def trial(args):
    xml, piece, margin, extra, mu, du, radius_rule = args
    Z, R = np.array(piece["z"]) / 1000, np.array(piece["r"]) / 1000
    z_g = piece["z_g"] / 1000
    r_g = r_span(z_g, Z, R) if radius_rule == "span" else r_at(z_g, Z, R)
    arm = LongArm()
    W = JawWorld(xml, arm.T_g_tcp, [{"xy": (0.0, 0.0), "z": 0.0, "prof_z": Z.tolist(), "prof_r": R.tolist(), "fallen": False}], piece_mu=mu)
    off = r_g + margin
    T = np.eye(4)
    T[:3, :3] = np.linalg.inv(G_FROM_TCP)
    T[:3, 3] = [-off + du, 0.0, z_g + 0.04]
    W.reset(T, W.q_for_gap(2 * r_g + extra))
    T2 = T.copy()
    T2[2, 3] = z_g
    W.move(T2)
    plunge_tilt = tilt_deg(W.piece_T(0))
    W.jaw_to(max(W.q_for_gap(0.0), -0.17), sec=0.6, hold=0.3)
    close_tilt = tilt_deg(W.piece_T(0))
    T3 = T2.copy()
    T3[2, 3] += 0.03
    W.move(T3)
    W.run(0.3)
    P = W.piece_T(0)
    held = P[2, 3] > 0.02 and tilt_deg(P) < 25
    return {"letter": piece["letter"], "ep": piece["ep"], "margin": margin, "extra": extra, "mu": mu, "du": du, "rule": radius_rule,
            "plunge_tilt": round(plunge_tilt, 1), "close_tilt": round(close_tilt, 1), "lift_tilt": round(tilt_deg(P), 1), "held": bool(held)}


def trial_shift(args):
    """Plunge with the runner's wide plan (radius at the grasp height + 9 mm, opening 2 r + 26 mm), then step the fixed pad in at the
    grasp height to `m_close` off the piece's widest part within the pad span (rule span) or its radius at the grasp height (rule at),
    with an aim error `err` (m, + = the pad ends closer to the piece than planned, i.e. the loop's estimate was off toward the pad), then
    close and lift. Also reports how far the piece slid at the plunge, the step and the close."""
    xml, piece, m_close, err, rule = args
    Z, R = np.array(piece["z"]) / 1000, np.array(piece["r"]) / 1000
    z_g = piece["z_g"] / 1000
    r_a = r_at(z_g, Z, R)
    r_c = r_span(z_g, Z, R) if rule == "span" else r_a
    arm = LongArm()
    W = JawWorld(xml, arm.T_g_tcp, [{"xy": (0.0, 0.0), "z": 0.0, "prof_z": Z.tolist(), "prof_r": R.tolist(), "fallen": False}], piece_mu=0.6)
    T = np.eye(4)
    T[:3, :3] = np.linalg.inv(G_FROM_TCP)
    T[:3, 3] = [-(r_a + 0.009), 0.0, z_g + 0.04]
    W.reset(T, W.q_for_gap(2 * r_a + 0.026))
    xy0 = W.piece_T(0)[:2, 3].copy()
    T2 = T.copy()
    T2[2, 3] = z_g
    W.move(T2)
    xy1 = W.piece_T(0)[:2, 3].copy()
    T3 = T2.copy()
    T3[0, 3] = -(r_c + m_close) + err
    if m_close < 0.009:
        W.move(T3)
    xy2 = W.piece_T(0)[:2, 3].copy()
    shift_tilt = tilt_deg(W.piece_T(0))
    W.jaw_to(max(W.q_for_gap(0.0), -0.17), sec=0.6, hold=0.3)
    close_tilt = tilt_deg(W.piece_T(0))
    xy3 = W.piece_T(0)[:2, 3].copy()
    T4 = T3.copy()
    T4[2, 3] += 0.03
    W.move(T4)
    W.run(0.3)
    P = W.piece_T(0)
    held = P[2, 3] > 0.02 and tilt_deg(P) < 25
    mm = lambda a, b: round(float(np.linalg.norm(a - b)) * 1000, 2)
    return {"letter": piece["letter"], "ep": piece["ep"], "m_close": m_close, "err": err, "rule": rule, "shift_tilt": round(shift_tilt, 1),
            "close_tilt": round(close_tilt, 1), "lift_tilt": round(tilt_deg(P), 1), "held": bool(held),
            "slide_plunge_mm": mm(xy1, xy0), "slide_step_mm": mm(xy2, xy1), "slide_close_mm": mm(xy3, xy2)}


def trial_upright(args):
    """As trial_shift (plunge wide, step in to m_close with an aim error, close), then optionally the upright move: the gripper carries
    the clamped neck back by the push the controller can compute (believed stand-off + radius - half the jaw's reading). Lift, lower,
    open: the tilt in the jaw and where the piece ends relative to (a) where it stood and (b) where the controller believes it is
    (half the jaw's reading from the fixed pad)."""
    xml, piece, m_close, err, up = args
    Z, R = np.array(piece["z"]) / 1000, np.array(piece["r"]) / 1000
    z_g = piece["z_g"] / 1000
    r_a = r_at(z_g, Z, R)
    r_c = r_span(z_g, Z, R)
    arm = LongArm()
    W = JawWorld(xml, arm.T_g_tcp, [{"xy": (0.0, 0.0), "z": 0.0, "prof_z": Z.tolist(), "prof_r": R.tolist(), "fallen": False}], piece_mu=0.6)
    T = np.eye(4)
    T[:3, :3] = np.linalg.inv(G_FROM_TCP)
    T[:3, 3] = [-(r_a + 0.009), 0.0, z_g + 0.04]
    W.reset(T, W.q_for_gap(2 * r_a + 0.026))
    T2 = T.copy()
    T2[2, 3] = z_g
    W.move(T2)
    T3 = T2.copy()
    T3[0, 3] = -(r_c + m_close) + err
    W.move(T3)
    q_open = W.q_for_gap(2 * r_a + 0.026)
    qq = W.jaw_to(max(W.q_for_gap(0.0), -0.17), sec=0.6, hold=0.3)
    gap = W.gap_of(qq)
    close_tilt = tilt_deg(W.piece_T(0))
    push = (r_c + m_close) - gap / 2
    T4 = T3.copy()
    if up == 1 and 0.0003 < push < 0.005:
        T4[0, 3] += push
        W.move(T4)
    if up >= 2 and 0.0006 < push < 0.005:
        # close twice: open again (a tipped piece falls back onto its base, a slid one stays at the pad), bring the pad to 0.3 mm
        # from where the piece stood, close
        W.jaw_to(W.q_for_gap(gap + (0.012 if up == 2 else 0.004)), sec=0.4, hold=0.3)
        T4[0, 3] += push - 0.0003
        W.move(T4)
        qq = W.jaw_to(max(W.q_for_gap(0.0), -0.17), sec=0.6, hold=0.3)
        gap = W.gap_of(qq)
    up_tilt = tilt_deg(W.piece_T(0))
    T5 = T4.copy()
    T5[2, 3] += 0.03
    W.move(T5)
    W.run(0.3)
    P = W.piece_T(0)
    held = P[2, 3] > 0.02 and tilt_deg(P) < 25
    lift_tilt = tilt_deg(P)
    T6 = T4.copy()
    T6[2, 3] += 0.001
    W.move(T6)
    W.jaw_to(q_open, sec=0.5, hold=0.1)
    W.run(0.3)
    F = W.piece_T(0)
    believed_x = W.tcp_actual()[0, 3] + gap / 2
    return {"letter": piece["letter"], "ep": piece["ep"], "m_close": m_close, "err": err, "up": up, "push_mm": round(push * 1000, 2),
            "close_tilt": round(close_tilt, 1), "up_tilt": round(up_tilt, 1), "lift_tilt": round(lift_tilt, 1), "held": bool(held),
            "final_tilt": round(tilt_deg(F), 1), "end_from_start_mm": round(float(np.linalg.norm(F[:2, 3])) * 1000, 2),
            "end_from_belief_mm": round(float(np.hypot(F[0, 3] - believed_x, F[1, 3])) * 1000, 2), "z_g": piece["z_g"]}


def main_upright(a, pieces):
    jobs = [(a.xml, p, 0.001, e, up) for p in pieces for e in (-0.0015, -0.0005, 0.0, 0.0005) for up in (0, 1, 2, 3)]
    with Pool(a.workers) as pool:
        res = pool.map(trial_upright, jobs)
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)
    print("step in to 1 mm (aim error: + = the pad ends nearer the piece), close, [upright move], lift, lower, open")
    print("piece | error | push mm | tilt in the jaw: plain -> upright | put down off the belief, mm: plain -> upright | held | standing")
    for p in pieces:
        for e in (-0.0015, -0.0005, 0.0, 0.0005):
            X = [next(x for x in res if x["ep"] == p["ep"] and x["err"] == e and x["up"] == u) for u in (0, 1, 2, 3)]
            print("%s%-2d z_g %4.1f | %+4.1f | %4.2f | tilt %s | off the belief %s | off the start %s | held %s standing %s" %
                  (p["letter"], p["ep"], p["z_g"], e * 1000, X[0]["push_mm"], " ".join("%4.1f" % x["lift_tilt"] for x in X),
                   " ".join("%4.2f" % x["end_from_belief_mm"] for x in X), " ".join("%4.2f" % x["end_from_start_mm"] for x in X),
                   "".join(str(int(x["held"])) for x in X), "".join(str(int(x["final_tilt"] < 10)) for x in X)))
    for up, nm in ((0, "plain"), (1, "carry back clamped"), (2, "close twice (open 12 mm)"), (3, "close twice (open 4 mm)")):
        X = [x for x in res if x["up"] == up]
        t = np.array([x["lift_tilt"] for x in X]); d = np.array([x["end_from_belief_mm"] for x in X]); s0 = np.array([x["end_from_start_mm"] for x in X])
        print(f"{nm:26s}: tilt in the jaw median {np.median(t):.1f} p90 {np.percentile(t, 90):.1f} max {t.max():.1f} deg | put down off the belief median "
              f"{np.median(d):.2f} p90 {np.percentile(d, 90):.2f} max {d.max():.2f} mm | off the start median {np.median(s0):.2f} p90 {np.percentile(s0, 90):.2f} | "
              f"held {sum(x['held'] for x in X)}/{len(X)} standing {sum(x['final_tilt'] < 10 for x in X)}")


def trial_release(args):
    """The RELEASE, after the final close (step in, close twice): lower to h above the nominal release height (the base h over the
    board; negative presses it down), open, [back the fixed pad off by b], lift 60 mm. Where the piece RESTS once the gripper is
    gone, against where the controller believes it holds it (half the jaw's reading from the fixed pad), and its tilt on the way."""
    xml, piece, err, h, b = args
    Z, R = np.array(piece["z"]) / 1000, np.array(piece["r"]) / 1000
    z_g = piece["z_g"] / 1000
    r_a = r_at(z_g, Z, R)
    r_c = r_span(z_g, Z, R)
    arm = LongArm()
    W = JawWorld(xml, arm.T_g_tcp, [{"xy": (0.0, 0.0), "z": 0.0, "prof_z": Z.tolist(), "prof_r": R.tolist(), "fallen": False}], piece_mu=0.6)
    T = np.eye(4)
    T[:3, :3] = np.linalg.inv(G_FROM_TCP)
    T[:3, 3] = [-(r_a + 0.009), 0.0, z_g + 0.04]
    W.reset(T, W.q_for_gap(2 * r_a + 0.026))
    T2 = T.copy()
    T2[2, 3] = z_g
    W.move(T2)
    T3 = T2.copy()
    T3[0, 3] = -(r_c + 0.001) + err
    W.move(T3)
    qq = W.jaw_to(max(W.q_for_gap(0.0), -0.17), sec=0.6, hold=0.3)
    gap = W.gap_of(qq)
    push = (r_c + 0.001) - gap / 2
    T4 = T3.copy()
    if 0.0006 < push < 0.005:
        W.jaw_to(W.q_for_gap(gap + 0.006), sec=0.4, hold=0.3)
        T4[0, 3] += push - 0.0003
        W.move(T4)
        qq = W.jaw_to(max(W.q_for_gap(0.0), -0.17), sec=0.6, hold=0.3)
        gap = W.gap_of(qq)
    T5 = T4.copy()
    T5[2, 3] += 0.03
    W.move(T5)
    W.run(0.3)
    P = W.piece_T(0)
    held, lift_tilt = P[2, 3] > 0.02 and tilt_deg(P) < 25, tilt_deg(P)
    slip = float(P[2, 3] - 0.03)                       # the piece's slide in the pads on the way up (negative: it hangs lower)
    T6 = T4.copy()
    T6[2, 3] += h
    W.move(T6)
    W.run(0.2)
    down_tilt = tilt_deg(W.piece_T(0))
    believed_x = W.tcp_actual()[0, 3] + gap / 2
    W.jaw_to(W.q_for_gap(2 * max(r_a, r_c) + 0.010), sec=0.5, hold=0.1)
    W.run(0.3)
    O = W.piece_T(0)
    T7 = T6.copy()
    if b > 0:
        T7[0, 3] -= b
        W.move(T7)
    T8 = T7.copy()
    T8[2, 3] += 0.06
    W.move(T8)
    W.run(0.5)
    F = W.piece_T(0)
    return {"letter": piece["letter"], "ep": piece["ep"], "err": err, "h": h, "b": b, "held": bool(held), "lift_tilt": round(lift_tilt, 1),
            "slip_mm": round(slip * 1000, 2), "down_tilt": round(down_tilt, 1), "open_tilt": round(tilt_deg(O), 1),
            "open_from_belief_mm": round(float(np.hypot(O[0, 3] - believed_x, O[1, 3])) * 1000, 2),
            "rest_tilt": round(tilt_deg(F), 1), "standing": bool(tilt_deg(F) < 10 and F[2, 3] < 0.003),
            "rest_from_belief_mm": round(float(np.hypot(F[0, 3] - believed_x, F[1, 3])) * 1000, 2),
            "rest_dx_mm": round(float(F[0, 3] - believed_x) * 1000, 2),
            "moved_at_lift_mm": round(float(np.hypot(F[0, 3] - O[0, 3], F[1, 3] - O[1, 3])) * 1000, 2), "z_g": piece["z_g"]}


def main_release(a, pieces):
    HS, BS, ES = (0.002, 0.001, 0.0, -0.001), (0.0, 0.004), (-0.001, 0.0)
    jobs = [(a.xml, p, e, h, b) for p in pieces for e in ES for h in HS for b in BS]
    with Pool(a.workers) as pool:
        res = pool.map(trial_release, jobs)
    if a.out:
        json.dump(res, open(a.out, "w"))
    print("release h mm over the board x back-off mm: rest off the belief (mm) per piece, the two aim errors; * = moved > 0.5 mm at the lift, ! = not standing")
    for p in pieces:
        row = []
        for h in HS:
            for b in BS:
                X = [x for x in res if x["ep"] == p["ep"] and x["h"] == h and x["b"] == b]
                row.append("/".join("%4.1f%s" % (x["rest_from_belief_mm"], "!" if not x["standing"] else "*" if x["moved_at_lift_mm"] > 0.5 else " ") for x in X))
        print("%s%-2d z_g %4.1f | %s" % (p["letter"], p["ep"], p["z_g"], " | ".join(row)))
    for h in HS:
        for b in BS:
            X = [x for x in res if x["h"] == h and x["b"] == b]
            d = np.array([x["rest_from_belief_mm"] for x in X]); o = np.array([x["open_from_belief_mm"] for x in X]); m = np.array([x["moved_at_lift_mm"] for x in X])
            print(f"h {h * 1000:+.0f} mm back-off {b * 1000:.0f} mm: rest off the belief median {np.median(d):.2f} p90 {np.percentile(d, 90):.2f} max {d.max():.2f} | "
                  f"after the open {np.median(o):.2f} / {np.percentile(o, 90):.2f} / {o.max():.2f} | moved at the lift median {np.median(m):.2f} max {m.max():.2f} | "
                  f"tilt after the open max {max(x['open_tilt'] for x in X):.1f} | standing {sum(x['standing'] for x in X)}/{len(X)} | dx mean {np.mean([x['rest_dx_mm'] for x in X]):+.2f}")


def _rot(axis, deg):
    a = np.radians(deg)
    c, s_ = np.cos(a), np.sin(a)
    return np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]]) if axis == "v" else np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]])


def trial_release_tilt(args):
    """trial_release with the GRIPPER TILTED off the vertical (the long arm sags: 2-5 deg in the benchmark's tiers), across the jaw
    (about v) or along the pads (about u). Where does the piece rest, against (a) the neck's own xy at the release (the piece
    ends upright under the neck) and (b) z_g along the gripper's axis below the neck (the piece ends where a rigidly held, gripper
    aligned piece has its base)?"""
    xml, piece, err, h, axis, deg = args
    b = 0.004
    Z, R = np.array(piece["z"]) / 1000, np.array(piece["r"]) / 1000
    z_g = piece["z_g"] / 1000
    r_a = r_at(z_g, Z, R)
    r_c = r_span(z_g, Z, R)
    arm = LongArm()
    W = JawWorld(xml, arm.T_g_tcp, [{"xy": (0.0, 0.0), "z": 0.0, "prof_z": Z.tolist(), "prof_r": R.tolist(), "fallen": False}], piece_mu=0.6)
    T = np.eye(4)
    T[:3, :3] = _rot(axis, deg) @ np.linalg.inv(G_FROM_TCP)
    T[:3, 3] = [-(r_a + 0.009), 0.0, z_g + 0.04]
    W.reset(T, W.q_for_gap(2 * r_a + 0.026))
    T2 = T.copy()
    T2[2, 3] = z_g
    W.move(T2)
    T3 = T2.copy()
    T3[0, 3] = -(r_c + 0.001) + err
    W.move(T3)
    qq = W.jaw_to(max(W.q_for_gap(0.0), -0.17), sec=0.6, hold=0.3)
    gap = W.gap_of(qq)
    push = (r_c + 0.001) - gap / 2
    T4 = T3.copy()
    if 0.0006 < push < 0.005:
        W.jaw_to(W.q_for_gap(gap + 0.006), sec=0.4, hold=0.3)
        T4[0, 3] += push - 0.0003
        W.move(T4)
        qq = W.jaw_to(max(W.q_for_gap(0.0), -0.17), sec=0.6, hold=0.3)
        gap = W.gap_of(qq)
    T5 = T4.copy()
    T5[2, 3] += 0.03
    W.move(T5)
    W.run(0.3)
    P = W.piece_T(0)
    held, lift_tilt = P[2, 3] > 0.02 and tilt_deg(P) < 25, tilt_deg(P)
    T6 = T4.copy()
    T6[2, 3] += h
    W.move(T6)
    W.run(0.2)
    A = W.tcp_actual()
    gx = (A[:3, :3] @ G_FROM_TCP)[:, 0]
    neck = A[:3, 3] + gap / 2 * gx
    old = neck + z_g * A[:3, 2] * (-np.sign(A[2, 2]))
    W.jaw_to(W.q_for_gap(2 * max(r_a, r_c) + 0.010), sec=0.5, hold=0.1)
    W.run(0.3)
    T7 = T6.copy()
    T7[:3, 3] -= b * gx
    W.move(T7)
    T8 = T7.copy()
    T8[2, 3] += 0.06
    W.move(T8)
    W.run(0.5)
    F = W.piece_T(0)
    return {"letter": piece["letter"], "ep": piece["ep"], "err": err, "h": h, "axis": axis, "deg": deg, "held": bool(held),
            "lift_tilt": round(lift_tilt, 1), "standing": bool(tilt_deg(F) < 10 and F[2, 3] < 0.003),
            "from_neck": ((F[:2, 3] - neck[:2]) * 1000).round(2).tolist(), "from_axis": ((F[:2, 3] - old[:2]) * 1000).round(2).tolist(),
            "z_g": piece["z_g"]}


def main_release_tilt(a, pieces):
    HS, TS, ES = (0.001, 0.0, -0.001, -0.002), (("v", 0.0), ("v", 3.0), ("v", -3.0), ("u", 3.0), ("u", -3.0)), (-0.001, 0.0)
    jobs = [(a.xml, p, e, h, ax, dg) for p in pieces for e in ES for h in HS for ax, dg in TS]
    with Pool(a.workers) as pool:
        res = pool.map(trial_release_tilt, jobs)
    if a.out:
        json.dump(res, open(a.out, "w"))
    n = lambda v: float(np.hypot(*v))
    print("gripper tilt | release height | rest from the NECK's xy: median p90 max | rest from the gripper-axis base: median p90 max | lift tilt median | held standing")
    for ax, dg in TS:
        for h in HS:
            X = [x for x in res if x["axis"] == ax and x["deg"] == dg and x["h"] == h]
            dn, da = np.array([n(x["from_neck"]) for x in X]), np.array([n(x["from_axis"]) for x in X])
            print(f"{ax} {dg:+.0f} deg | h {h * 1000:+.0f} mm | {np.median(dn):.2f} {np.percentile(dn, 90):.2f} {dn.max():.2f} | {np.median(da):.2f} {np.percentile(da, 90):.2f} "
                  f"{da.max():.2f} | {np.median([x['lift_tilt'] for x in X]):.1f} | {sum(x['held'] for x in X)} {sum(x['standing'] for x in X)}/{len(X)}")
    print("per piece at 3 deg (both axes, both signs, both errors), from the neck's xy, median / max:  h = " + ", ".join("%+.0f" % (h * 1000) for h in HS))
    for p in pieces:
        row = []
        for h in HS:
            X = [n(x["from_neck"]) for x in res if x["ep"] == p["ep"] and x["h"] == h and x["deg"] != 0]
            Y = [n(x["from_axis"]) for x in res if x["ep"] == p["ep"] and x["h"] == h and x["deg"] != 0]
            row.append("%4.2f/%4.2f (axis %4.2f/%4.2f)" % (np.median(X), max(X), np.median(Y), max(Y)))
        print("%s%-2d z_g %4.1f | %s" % (p["letter"], p["ep"], p["z_g"], " | ".join(row)))


def main_shift(a, pieces):
    jobs = [(a.xml, p, m, e, rule) for p in pieces for m in (0.009, 0.003, 0.0015, 0.0005) for e in (-0.002, 0.0, 0.002, 0.003)
            for rule in ("at", "span") if not (m == 0.009 and (e != 0.0 or rule == "span"))]
    with Pool(a.workers) as pool:
        res = pool.map(trial_shift, jobs)
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)
    print(f"{len(pieces)} pieces: " + " ".join(f"{p['letter']}{p['ep']}" for p in pieces))
    print("plunge at 9 mm, step in to m_close, close: lift tilt median / max (deg); held; slide at the step (mm, max); slide at the close (mm, median)")
    for rule in ("at", "span"):
        for m in (0.009, 0.003, 0.0015, 0.0005):
            for e in (-0.002, 0.0, 0.002, 0.003):
                X = [x for x in res if x["rule"] == (rule if m < 0.009 else "at") and x["m_close"] == m and x["err"] == e]
                if not X or (m == 0.009 and rule == "span"):
                    continue
                t = np.array([x["lift_tilt"] for x in X])
                print(f"{rule:4s} m_close {m * 1000:3.1f} err {e * 1000:+.0f} | tilt {np.median(t):4.1f} / {t.max():4.1f} | held "
                      f"{sum(x['held'] for x in X)}/{len(X)} | step slide max {max(x['slide_step_mm'] for x in X):4.1f} | close slide "
                      f"{np.median([x['slide_close_mm'] for x in X]):4.1f} | worst {max(X, key=lambda x: x['lift_tilt'])['letter']}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("xml")
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--out", default=None)
    ap.add_argument("--shift", type=int, default=0)
    a = ap.parse_args()
    pieces, seen = [], set()
    for run in a.runs:
        for l in open(os.path.join(run, "episodes.jsonl")):
            r = json.loads(l)
            if r["episode"] in seen or "prof_mm" not in r:
                continue
            seen.add(r["episode"])
            pieces.append({"ep": r["episode"], "letter": r["letter"], "z_g": r["z_g_mm"], **r["prof_mm"]})
    if a.shift == 4:
        return main_release_tilt(a, pieces)
    if a.shift == 3:
        return main_release(a, pieces)
    if a.shift == 2:
        return main_upright(a, pieces)
    if a.shift:
        return main_shift(a, pieces)
    plans = [(0.009, 0.026), (0.005, 0.016), (0.003, 0.012), (0.0015, 0.010)]
    jobs = [(a.xml, p, m, e, mu, du, rule) for p in pieces for (m, e) in plans for mu in (0.4, 0.6) for du in (0.0,) for rule in ("at", "span")]
    jobs += [(a.xml, p, m, e, 0.6, du, "span") for p in pieces for (m, e) in plans for du in (-0.002, 0.002)]
    with Pool(a.workers) as pool:
        res = pool.map(trial, jobs)
    if a.out:
        json.dump(res, open(a.out, "w"), indent=1)
    print(f"{len(pieces)} pieces: " + " ".join(f"{p['letter']}{p['ep']}" for p in pieces))
    print("tilt in the jaw after the lift (deg): median / max over the pieces; held count")
    for rule, mu, du in itertools.product(("at", "span"), (0.4, 0.6), (-0.002, 0.0, 0.002)):
        rows = [x for x in res if x["rule"] == rule and x["mu"] == mu and x["du"] == du]
        if not rows:
            continue
        line = []
        for m, e in plans:
            t = np.array([x["lift_tilt"] for x in rows if x["margin"] == m])
            h = sum(x["held"] for x in rows if x["margin"] == m)
            line.append(f"margin {m * 1000:3.1f}: {np.median(t):4.1f} / {t.max():4.1f}  held {h}/{len(t)}")
        print(f"radius {rule:4s} mu {mu} aim {du * 1000:+.0f} mm | " + " | ".join(line))
    worst = sorted([x for x in res if x["rule"] == "span" and x["mu"] == 0.6 and x["du"] == 0.0], key=lambda x: -x["lift_tilt"])[:8]
    print("worst (span, mu 0.6, on axis):", [(x["letter"] + str(x["ep"]), x["margin"] * 1000, x["lift_tilt"]) for x in worst])


if __name__ == "__main__":
    main()
