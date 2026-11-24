"""Search a CENTRED, RETRACTED parking (home) pose: pan 0 (the arm faces its own side of the board, no sideways swing to +-110 deg), folded backwards.
Issue #113 / coordinator requirement: occlusion of the fixed cameras is ACCEPTED but REPORTED (overhead, diag, a second overhead = the overhead
rotated 180 deg about the board centre, and the fused view where a point must be hidden in all of them).
    python scripts/find_center_home.py ARM SQUARE_M BORDER_M [--gap MM] [--quick] [--out FILE.json]
Hard filters (occlusion is NOT one): joint margin >= MARGIN_DEG to every real limit (incl. the spring-post stop on shoulder_lift), no self-collision,
>= 30 mm clearance, floor, camera stand, spring force, direct-or-arc planner connectivity to the ready hover pose, power-loss (limp) safety.
Reports: anti-tip base moment (static + 30 N pushes, the metric of src/robot/analysis/structural/antitip_restpose.py; and along the min-jerk retreat from
the ready pose, inverse dynamics), trip time, holding torque, per-camera squares hidden. The old pose of the same layout is evaluated the same way."""
from __future__ import annotations

import argparse
import itertools
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
sys.path.insert(0, str(HERE.parents[2] / "src/robot/analysis/structural"))
from ik_chess import restpose as R                      # noqa: E402
from ik_chess.arm import STALL                         # noqa: E402
from ik_chess.imaging import BorderOcclusion, place_camera_like   # noqa: E402
from ik_chess.motion import Skills                     # noqa: E402
from ik_chess.scene import arm_name                     # noqa: E402

MARGIN_DEG = 5.0
LO = np.array([-1.91986, R.LIFT_SOFT, -1.69, -1.658])
HI = np.array([1.91986, 1.74533, 1.69, 1.658])
GRIP = 0.3
SPRING_F_MAX = 20.0
from ik_chess.motion import MIN_CLEAR as MOTION_GATE      # 0.6 mm: the clearance the planner requires of every move


def q6(p4):
    return np.array([p4[0], p4[1], p4[2], p4[3], 0.0, GRIP])


def margins_deg(q):
    q = np.asarray(q)[:4]
    return np.rad2deg(np.minimum(q - LO, HI - q))


class Antitip:
    """Base moment about the pan axis (N.m): static wrench, plus 30 N pushes at the TCP / elbow / wrist / highest body (antitip_restpose.py), and
    inverse dynamics along a min-jerk joint path (antitip_data.traj_wrench)."""

    def __init__(self):
        import stability_whole as sw
        from antitip_data import EXT, traj_wrench
        self.sw, self.arm, self.traj_wrench = sw, sw.Arm(0.06, ext=EXT), traj_wrench
        self.U = np.array([[np.cos(t), np.sin(t), 0.0] for t in np.radians(np.arange(0, 360, 10))] + [[0, 0, 1.0], [0, 0, -1.0]])

    def static(self, q4):
        a = self.arm
        F0, M0, tau, tcp = a.eval(np.asarray(q4, float))
        d, m = a.d, a.m
        pts = {"TCP": tcp, "elbow": d.xanchor[m.body_jntadr[m.body("lower_arm").id]].copy(), "wrist": d.xanchor[m.body_jntadr[m.body("wrist").id]].copy(),
               "top": max((d.xpos[m.body(b).id] for b in ("upper_arm", "lower_arm", "wrist", "gripper")), key=lambda p: p[2]).copy()}
        worst = np.hypot(M0[0], M0[1])
        for p in pts.values():
            for u in self.U:
                f = 30.0 * u
                M = M0 + np.cross(p - a.O, f)
                worst = max(worst, float(np.hypot(M[0], M[1])))
        return dict(M_static=round(float(np.hypot(M0[0], M0[1])), 2), Mx_static=round(float(M0[0]), 2), My_static=round(float(M0[1]), 2), M_push30=round(worst, 2),
                    tcp_rel=np.round(tcp - a.O, 4).tolist(), tau=np.round(tau, 2).tolist())

    def path(self, qa4, qb4, T, n=25):
        """Min-jerk from qa to qb in T seconds: peak |M_xy| over the path, inverse dynamics (qd, qdd)."""
        qa, qb = np.asarray(qa4, float), np.asarray(qb4, float)
        t = np.linspace(0, 1, n)
        s, sd, sdd = 10 * t**3 - 15 * t**4 + 6 * t**5, (30 * t**2 - 60 * t**3 + 30 * t**4) / T, (60 * t - 180 * t**2 + 120 * t**3) / T**2
        dq = qb - qa
        Q = qa + s[:, None] * dq
        F, M, Tq = self.traj_wrench(self.arm, Q, sd[:, None] * dq, sdd[:, None] * dq)
        mxy = np.hypot(M[:, 0], M[:, 1])
        return dict(T=round(float(T), 2), M_peak=round(float(mxy.max()), 2), M_start=round(float(mxy[0]), 2), M_end=round(float(mxy[-1]), 2), tau_peak=round(float(np.abs(Tq).max()), 2))


class Squares:
    """Maps the occlusion sample points of a BorderOcclusion to the 8x8 squares: partly hidden (any sample hidden) and fully hidden (all)."""

    def __init__(self, w, cams):
        self.cams = cams
        L = w.L
        c = np.asarray(L.center, float)
        pts = cams[0].pts
        n0 = cams[0].n_surface
        self.n0 = n0
        ix = np.floor((pts[:, 0] - c[0] + 4 * L.square) / L.square).astype(int)
        iy = np.floor((pts[:, 1] - c[1] + 4 * L.square) / L.square).astype(int)
        self.sq = np.where((ix >= 0) & (ix < 8) & (iy >= 0) & (iy < 8), ix * 8 + iy, -1)
        self.inner = self.sq >= 0

    def stats(self, mask):
        part, full = 0, 0
        for s in range(64):
            sel = self.sq == s
            if mask[sel].any():
                part += 1
            if sel.any() and mask[sel].all():
                full += 1
        return part, full


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("arm")
    ap.add_argument("square", type=float)
    ap.add_argument("border", type=float)
    ap.add_argument("--gap", type=float, default=None)
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--step", type=float, default=None, help="grid step in rad for lift (elbow, wrist use 2x); default 0.1, 0.3 with --quick")
    ap.add_argument("--pan-max", type=float, default=0.35, help="local descent may swing the pan up to +-this many rad (0.35 = 20 deg) to find a feasible pose; the grid itself is at pan 0")
    ap.add_argument("--only", default=None, help="skip the search: evaluate this one pose pan,lift,elbow,wrist[,roll] (both robots) with the full report and the power-off test")
    ap.add_argument("--top", type=int, default=40, help="candidates that get the full evaluation (renders, antitip, limp)")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    t0 = time.time()
    w = R.make_world(a.arm, a.square, a.border, None if a.gap is None else a.gap / 1000.0)
    geo, spring = R.Geo(w), R.Spring(a.arm)
    ready, mos = [], []
    for k in (0, 1):
        mo = Skills(w, k)
        ready.append(mo.ready_pose())
        mos.append(mo)
    cams = [BorderOcclusion(w, "overhead"), BorderOcclusion(w, "diag")]
    place_camera_like(w, "view2", "overhead", "rot180")
    cams.append(BorderOcclusion(w, "view2"))
    cam_names = ["overhead", "diag", "overhead2"]
    sqs = Squares(w, cams)
    at = Antitip()
    print(f"world built {time.time()-t0:.0f}s ready {np.round(ready[0][:4], 3)}", file=sys.stderr, flush=True)

    def fk_check():
        out = []
        pan = np.asarray(w.L.robot_pan_axis(0))
        for q in ([0.3, -0.4, 0.9, 0.7], [0.0, 0.2, 1.2, -0.5], [0.0, -0.9, 1.4, 0.3]):
            q = np.array(q)
            _, _, _, tcp_sw = at.arm.eval(q)
            p_w = mos[0].kin.fk(q)[0]
            rs, rm = np.hypot(*(tcp_sw - at.arm.O)[:2]), float(np.hypot(p_w[0] - pan[0], p_w[1] - pan[1]))
            out.append(dict(q=q.tolist(), radius_sw=round(float(rs), 4), radius_sim=round(rm, 4), z_sw=round(float((tcp_sw - at.arm.O)[2]), 4), z_sim=round(float(p_w[2]), 4)))
        return out

    def hard(qs):
        """-> list of hard-constraint failures of the pose pair (no occlusion)."""
        R.set_poses(w, qs)
        fails = []
        viol = {}
        for k, q in enumerate(qs):
            m_ = margins_deg(q)
            viol["margin_deg"] = max(viol.get("margin_deg", 0.0), MARGIN_DEG - float(m_.min()))
            if m_.min() < MARGIN_DEG - 1e-6:
                fails.append(f"r{k} joint margin {m_.min():.1f} deg")
            if R.self_collision(w, k, geo):
                fails.append(f"r{k} self-collision")
            c, cls, hb = R.clearance_scoped(w, k, geo)       # moving links (and housings vs everything but the slab): 30 mm; housings vs the slab: the motion gate (#113)
            viol["housing_board_mm"] = max(viol.get("housing_board_mm", 0.0), (MOTION_GATE - hb) * 1000)
            if hb < MOTION_GATE:
                fails.append(f"r{k} housing {hb*1000:.1f} mm to the board slab")
            viol["clear_mm"] = max(viol.get("clear_mm", 0.0), (R.CLEAR_MIN - c) * 1000)
            viol["floor_mm"] = max(viol.get("floor_mm", 0.0), (R.FLOOR_MIN - geo.zmin(k)) * 1000)
            viol["stand_mm"] = max(viol.get("stand_mm", 0.0), (R.CLEAR_MIN - R.stand_clearance(w, geo, k)) * 1000)
            viol["self"] = max(viol.get("self", 0.0), 1.0 if R.self_collision(w, k, geo) else 0.0)
            if c < R.CLEAR_MIN:
                fails.append(f"r{k} clear {c*1000:.0f} mm to {cls}")
            if geo.zmin(k) < R.FLOOR_MIN:
                fails.append(f"r{k} underground")
            if R.stand_clearance(w, geo, k) < R.CLEAR_MIN:
                fails.append(f"r{k} stand")
            if spring.tendon(q[1])[1] > SPRING_F_MAX:
                fails.append(f"r{k} spring")
        hard.viol = viol
        return fails

    def limiting_pair(k, q):
        """Nearest (arm geom, obstacle geom) pair at pose q for robot k: names and distance (mm)."""
        import mujoco
        R.set_poses(w, [q, q])
        m, d = w.m, w.d
        best, ft = (9.0, None), np.zeros(6)
        for ga in geo.arm_col[k]:
            for go in geo.obst[k]:
                dist = mujoco.mj_geomDistance(m, d, int(ga), int(go), 0.06, ft)
                if dist < best[0]:
                    best = (dist, (m.geom(int(ga)).name or m.body(m.geom_bodyid[ga]).name, m.body(m.geom_bodyid[ga]).name, m.geom(int(go)).name or m.body(m.geom_bodyid[go]).name, m.body(m.geom_bodyid[go]).name))
        return dict(mm=round(best[0] * 1000, 2), pair=best[1])

    def planner_chains(k, q):
        """Skills.leave_home / go_home connectivity between the parked pose q and the ready pose: best chain clearance (m)."""
        mo = mos[k]
        r = ready[k].copy()
        r[5], r[4] = q[5], q[4]
        best, which = -1.0, None
        for ci, mid in enumerate([[]] + mo._mids(q, r)[1:]):
            pts, prev = [q], q
            for qq in (mid + [r]) if mid else [r]:
                pts += mo._joint_path(prev, qq)
                prev = qq
            cl = mo.check(pts)
            if cl > best:
                best, which = cl, ci
        return best, which

    def occl(qs):
        R.set_poses(w, qs)
        masks, row = [], {}
        for nm, cam in zip(cam_names, cams):
            cam.measure()
            masks.append(cam.hidden_mask.copy())
            p, f = sqs.stats(masks[-1])
            row[nm] = dict(partly=p, fully=f)
        fused = np.logical_and.reduce(masks)
        p, f = sqs.stats(fused)
        row["fused_all_cams"] = dict(partly=p, fully=f)
        return row

    def full(qs, label=""):
        r = dict(label=label, q=[np.asarray(q).tolist() for q in qs], fails=hard(qs))
        R.set_poses(w, qs)
        r["margin_deg"] = [np.round(margins_deg(q), 1).tolist() for q in qs]
        rb = []
        for k, q in enumerate(qs):
            tau = R.hold_torque(w, k, spring)
            rb.append(dict(height=round(R.height(geo, k), 3), radius=round(R.radius(w, geo, k), 3), tcp_z=round(float(w.d.site_xpos[w.meta["robots"][k]["site"]][2]), 3),
                           tau_sum=round(float(np.abs(tau).sum() / STALL), 3), tau_max=round(float(np.abs(tau).max() / STALL), 3), spring_F=round(spring.tendon(q[1])[1], 1),
                           trip=round(R.trip_time(q, ready[k]), 2), chain=planner_chains(k, q), antitip=at.static(q[:4]),
                           retreat=at.path(ready[k][:4], q[:4], max(R.trip_time(q, ready[k]), 0.3))))
            if rb[-1]["chain"][0] < mos[k].min_clear:
                r["fails"].append(f"r{k} planner: no clear chain to ready ({rb[-1]['chain'][0]*1000:.1f} mm)")
        r["robots"] = rb
        r["occlusion"] = occl(qs)
        return r

    fkc = fk_check()
    print("FK CHECK (anti-tip model vs sim; z differs by the pan-axis height):", json.dumps(fkc), file=sys.stderr, flush=True)

    # ---- the stored (old) pose of this layout, evaluated the same way -----------------------------------------------------------------
    from ik_chess.imaging import lookup
    lk = lookup(w.L, a.arm)
    rows = {}
    if lk:
        rows["old (stored)"] = full([np.asarray(lk[0]), np.asarray(lk[1])], "old")
        print("old", json.dumps(rows["old (stored)"], default=float)[:600], file=sys.stderr, flush=True)

    if a.only:
        v = [float(x) for x in a.only.split(",")]
        q = q6(v[:4])
        if len(v) > 4:
            q[4] = v[4]
        r = full([q, q], "only")
        rd = [x.copy() for x in ready]
        for x in rd:
            x[4] = q[4]                       # leave_home / go_home do not swing the roll: trip time with the roll kept
        r["trip_roll_kept_s"] = [round(R.trip_time(q, x), 2) for x in rd]
        lr = {f: R.limp_sim(w, [q, q], spring, geo, friction=f, T=5.0) for f in (0.0, 1.0)}
        r["limp_T5"] = {str(f): dict(touches=[str(t) for t in v_["touches"]], moved=round(max(v_["moved"]), 2), min_clear_mm=round(v_["min_clear"] * 1000, 1), settled=v_["settled"]) for f, v_ in lr.items()}
        line = json.dumps(dict(rows=dict(old=rows.get("old (stored)"), only=r), fk_check=fkc), default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
        if a.out:
            Path(a.out).write_text(line + "\n")
        print(line)
        return

    # ---- grid at pan 0 -----------------------------------------------------------------------------------------------------------------
    st = a.step or (0.3 if a.quick else 0.1)
    lifts = np.arange(LO[1] + np.deg2rad(MARGIN_DEG), 1.2, st)
    elbs = np.arange(LO[2] + np.deg2rad(MARGIN_DEG), HI[2] - np.deg2rad(MARGIN_DEG) + 1e-9, 2 * st)
    wrs = np.arange(LO[3] + np.deg2rad(MARGIN_DEG), HI[3] - np.deg2rad(MARGIN_DEG) + 1e-9, 2 * st)
    cand, why, closest, infeas = [], {}, None, []
    for lift, el, wr in itertools.product(lifts, elbs, wrs):
        q = q6([0.0, lift, el, wr])
        hf = hard([q, q])
        if hf:
            key = hf[0][3:] if not hf[0][3:].startswith('clear') else 'clear ' + hf[0].split(' to ')[-1]
            why[key] = why.get(key, 0) + 1
            v = hard.viol
            score = max(max(v.get('margin_deg', 0), 0) / MARGIN_DEG, max(v.get('housing_board_mm', 0), 0) / (MOTION_GATE * 1000), max(v.get('clear_mm', 0), 0) / (R.CLEAR_MIN * 1000), max(v.get('floor_mm', 0), 0) / (R.FLOOR_MIN * 1000), max(v.get('stand_mm', 0), 0) / (R.CLEAR_MIN * 1000), v.get('self', 0))
            infeas.append((score, q))
            if closest is None or score < closest[0]:
                closest = (score, q[:4].tolist(), {k_: round(x_, 2) for k_, x_ in v.items() if x_ > 0}, hf)
            continue
        k = 0
        tau = R.hold_torque(w, k, spring)
        h = R.height(geo, k)
        c = h / 0.4 + 4 * np.abs(tau).sum() / STALL + 6 * np.abs(tau).max() / STALL + 0.25 * R.trip_time(q, ready[k]) + 4 * max(0, float(w.d.site_xpos[w.meta["robots"][k]["site"]][2]) - 0.25)
        cand.append((c, q))
    def viol_score(q):
        hf = hard([q, q])
        v = hard.viol
        return (0.0 if not hf else max(max(v.get('margin_deg', 0), 0) / MARGIN_DEG, max(v.get('housing_board_mm', 0), 0) / (MOTION_GATE * 1000), max(v.get('clear_mm', 0), 0) / (R.CLEAR_MIN * 1000), max(v.get('floor_mm', 0), 0) / (R.FLOOR_MIN * 1000),
                                       max(v.get('stand_mm', 0), 0) / (R.CLEAR_MIN * 1000), v.get('self', 0), 1e-6)), hf

    lo4, hi4 = LO + np.deg2rad(MARGIN_DEG), HI - np.deg2rad(MARGIN_DEG)
    refined_from = []
    if len(cand) < 10:           # coarse grid found (almost) nothing: local descent on the violation from the closest infeasible poses (pan stays 0, margins stay >= MARGIN_DEG)
        infeas.sort(key=lambda t: t[0])
        for sc0, q in infeas[:12]:
            q, sc, step = q.copy(), sc0, 0.1
            for it in range(60):
                best = (sc, q)
                for j in (0, 1, 2, 3):
                    for sg in (-1, 1):
                        qn = q.copy()
                        qn[j] = np.clip(qn[j] + sg * step, lo4[j], hi4[j]) if j else np.clip(qn[0] + sg * step, -a.pan_max, a.pan_max)
                        sn, hfn = viol_score(qn)
                        if sn < best[0] - 1e-9 or (sn <= 1e-6 and not hfn):
                            best = (sn, qn)
                if best[0] >= sc - 1e-9 and sc > 1e-6:
                    step /= 2
                    if step < 0.005:
                        break
                    continue
                q, sc = best[1], best[0]
                if sc <= 1e-6:
                    break
            refined_from.append(dict(start=sc0, end=round(sc, 4), q4=np.round(q[:4], 4).tolist()))
            if sc <= 1e-6:       # feasible: explore its neighbourhood for more feasible poses (cost choice)
                for d in itertools.product((-0.1, 0.0, 0.1), repeat=4):
                    qn = q.copy()
                    qn[0] = np.clip(qn[0] + 0.5 * d[0], -a.pan_max, a.pan_max)
                    qn[1:4] = np.clip(qn[1:4] + np.array(d[1:]), lo4[1:], hi4[1:])
                    if not hard([qn, qn]):
                        tau = R.hold_torque(w, 0, spring)
                        h = R.height(geo, 0)
                        cand.append((h / 0.4 + 4 * np.abs(tau).sum() / STALL + 6 * np.abs(tau).max() / STALL + 0.25 * R.trip_time(qn, ready[0]) + 4 * max(0, float(w.d.site_xpos[w.meta["robots"][0]["site"]][2]) - 0.25), qn))
        print("local descent:", refined_from, file=sys.stderr, flush=True)
    # fine seed grid around the power-off equilibrium (lift on its stop, forearm folded): at pan 0 a pose far from it falls onto the board/pieces when the servos lose power (limp test)
    for lift, el, wr in itertools.product((lo4[1], lo4[1] + 0.05), np.arange(1.2, hi4[2] + 1e-9, 0.05), np.r_[np.arange(-1.57, -1.1, 0.1), np.arange(0.2, 1.3, 0.1)]):      # wrist -1.57..-1.2: gripper curled back (limp_scan.py: the only family that does not land on the pieces)
        q = q6([0.0, lift, el, wr])
        if hard([q, q]):
            continue
        tau = R.hold_torque(w, 0, spring)
        h = R.height(geo, 0)
        cand.append((h / 0.4 + 4 * np.abs(tau).sum() / STALL + 6 * np.abs(tau).max() / STALL + 0.25 * R.trip_time(q, ready[0]) + 4 * max(0, float(w.d.site_xpos[w.meta["robots"][0]["site"]][2]) - 0.25), q))
    cand.sort(key=lambda t: t[0])
    print(f"{len(cand)} cheap-feasible of {len(lifts)*len(elbs)*len(wrs)}, {time.time()-t0:.0f}s; first-failure histogram {why}", file=sys.stderr, flush=True)
    picks = []
    EQ = np.array([-0.995, 1.476, 0.782])      # the arm's power-off equilibrium (lift on its stop, forearm folded): poses near it barely move when the servos are switched off
    curled = [t for t in cand if t[1][3] <= -1.1 and t[1][2] >= 1.2 and t[1][1] <= lo4[1] + 0.06]
    pool = list(cand[: a.top]) + curled + sorted(cand, key=lambda t: float(np.linalg.norm(t[1][1:4] - EQ)))[: a.top]
    seen = set()
    for c0, q in pool:
        key = tuple(np.round(q[:4], 4))
        if key in seen:
            continue
        seen.add(key)
        if planner_chains(0, q)[0] < mos[0].min_clear or planner_chains(1, q)[0] < mos[1].min_clear:
            continue
        r = full([q, q], "grid")
        if r["fails"]:
            continue
        occ_pen = r["occlusion"]["fused_all_cams"]["partly"] / 64.0 + 0.5 * r["occlusion"]["overhead"]["partly"] / 64.0
        r["score"] = c0 + 0.05 * r["robots"][0]["antitip"]["M_push30"] + 0.1 * r["robots"][0]["retreat"]["M_peak"] + 2.0 * occ_pen
        picks.append(r)
        print(f"  q={np.round(q[:4], 3).tolist()} score {r['score']:.3f} Mpush {r['robots'][0]['antitip']['M_push30']} retreat {r['robots'][0]['retreat']['M_peak']} occl {r['occlusion']['fused_all_cams']}", file=sys.stderr, flush=True)
    picks.sort(key=lambda r: r["score"])
    n_ok = 0
    for i, r in enumerate(picks[:60]):                     # power-loss safety, best score first, until 3 pass
        qs = [np.array(x) for x in r["q"]]
        lr = {f: R.limp_sim(w, qs, spring, geo, friction=f) for f in (0.0, 1.0)}
        r["limp"] = dict(touches=sorted({str(t) for v in lr.values() for t in v["touches"]}), moved=max(max(v["moved"]) for v in lr.values()),
                         min_clear=min(v["min_clear"] for v in lr.values()), settled=all(v["settled"] for v in lr.values()))
        r["limp_ok"] = not r["limp"]["touches"] and r["limp"]["min_clear"] >= R.CLEAR_MIN / 3
        print(f"  limp q={np.round(r['q'][0][:4], 3).tolist()} ok={r['limp_ok']} {r['limp']}", file=sys.stderr, flush=True)
        n_ok += bool(r["limp_ok"])
        if n_ok >= 3:
            break
    chosen = next((r for r in picks[:60] if r.get("limp_ok")), None)
    rows["chosen (centred)"] = chosen
    if not cand:
        cq = q6(closest[1])
        closest = closest + (limiting_pair(0, cq),)
        print("NO FEASIBLE POSE. closest (normalised worst violation, q4, violations, fails):", closest, file=sys.stderr, flush=True)
    out = dict(arm=arm_name(a.arm), square=a.square, border=a.border, fk_check=fkc, closest_infeasible=closest, local_descent=refined_from, rejected_by=why, margin_deg=MARGIN_DEG, rows=rows, top=[{k: v for k, v in r.items() if k != "robots"} | dict(q4=r["q"][0][:4], robots=r["robots"][:1]) for r in picks[:60] if "limp" in r],
               ready=[np.round(x, 3).tolist() for x in ready], seconds=round(time.time() - t0))
    line = json.dumps(out, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    if a.out:
        Path(a.out).write_text(line + "\n")
    print(line)
    print("chosen", None if chosen is None else np.round(chosen["q"][0][:4], 3).tolist(), file=sys.stderr)


if __name__ == "__main__":
    main()
