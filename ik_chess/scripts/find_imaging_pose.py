"""Search the resting (parking) pose of each robot. Occlusion of the board + border + piece volume (overhead AND diagonal camera) is a HARD
constraint, as are joint/soft limits, self-collision, >= 30 mm clearance, the camera stand and power-loss safety; the cost is height,
holding torque (gravity + shoulder spring), trip time to the near-rank ready pose.
    python scripts/find_imaging_pose.py ARM SQUARE_M BORDER_M [--gap MM] [--quick] [--out FILE.json]
Writes one JSON line (the layout key, the pose per robot, metrics) to FILE (default stdout); scripts/imaging_merge.py merges them."""
from __future__ import annotations

import argparse
import itertools
import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess import restpose as R                      # noqa: E402
from ik_chess.arm import STALL                         # noqa: E402
from ik_chess.imaging import BorderOcclusion           # noqa: E402
from ik_chess.scene import arm_name                     # noqa: E402
from ik_chess.motion import Skills                     # noqa: E402

W_H, W_SUM, W_MAX, W_TRIP, W_MOVE, W_R = 1.0 / 0.40, 4.0, 6.0, 0.25, 0.6, 1.0 / 0.40      # cost: height, footprint radius,  (per 0.4 m), sum |tau|/stall, worst |tau|/stall, trip seconds, limp travel (rad)
MARGIN_PX = 6.0                                              # arm at least this many pixels (960 px wide render) from the board in the camera: calibration slack
W_TCP = 4.0                                                  # cost per metre of TCP height above 250 mm (anti-tip rule of PR 66: TCP <= 250 mm outside transit)
SPRING_F_MAX = 20.0                                          # N: hold the spring well inside its 25.8 N rating (VERIFICATION.md item 7)
GRIP = 0.3
LO = np.array([-1.91986, R.LIFT_SOFT, -1.69, -1.658])
HI = np.array([1.91986, 1.74533, 1.69, 1.658])


def cost(r, trip):
    return W_TCP * max(0.0, r["tcp_z"] - 0.25) + W_H * r["height"] + W_R * r["radius"] + W_SUM * r["tau_sum"] + W_MAX * r["tau_max"] + W_TRIP * trip


class Both:
    """Occlusion in two cameras behind one .measure()."""

    def __init__(self, w, ring_ok=False):
        self.cams = [BorderOcclusion(w, "overhead", ring_ok=ring_ok), BorderOcclusion(w, "diag", ring_ok=ring_ok)]

    def measure(self, only=None):
        a, b = (c.measure(only) for c in self.cams)
        a["diag"] = b
        a["hidden_points"] += b["hidden_points"]
        a["margin_px"] = min(a["margin_px"], b["margin_px"])
        return a


def q6(p4):
    return np.array([p4[0], p4[1], p4[2], p4[3], 0.0, GRIP])


def cheap(w, geo, spring, k, q, other_q):
    """Fast filter + cost without renders. -> (cost, height, tau) or None."""
    R.set_poses(w, [q if i == k else other_q[i] for i in range(2)])
    if R.self_collision(w, k, geo):
        return None
    if geo.zmin(k) < R.FLOOR_MIN:
        return None
    h = R.height(geo, k) + R.radius(w, geo, k) * W_R / W_H + W_TCP / W_H * max(0.0, float(w.d.site_xpos[w.meta["robots"][k]["site"]][2]) - 0.25)
    tau = R.hold_torque(w, k, spring)
    return h, tau


TEMPLATES = {      # name -> list of (lift, elbow, wrist) shapes; each is scanned over the pan angle
    "stock fold": [(-0.99, 1.5, 0.66), (-0.99, 1.3, 0.3), (-0.99, 1.0, 1.0)],
    "ready crane": [(0.0, 0.0, 1.5), (0.0, -0.4, 1.5)],
    "side tuck": [(-0.5, 1.4, 1.2), (-0.3, 1.2, 1.0)],
}


def mirror(q):
    """Reflect a pose across the board's mid line (robot 1 faces robot 0): same joints, pan negated."""
    m = q.copy()
    m[0] = -m[0]
    return m


def fold_standin(k):
    return q6([-1.8 if k == 0 else 1.8, -0.99, 1.69, 0.66])


def summarize(r):
    rs = r["robots"]
    tj = np.abs(np.array([x["tau"] for x in rs])).max(0) / R.STALL if hasattr(R, "STALL") else None
    out = dict(tau_joint=[round(float(v), 3) for v in np.abs(np.array([x["tau"] for x in rs])).max(0) / STALL], tcp_z=max(x["tcp_z"] for x in rs), zmin=min(x["zmin"] for x in rs), height=max(x["height"] for x in rs), radius=max(x["radius"] for x in rs), tau_sum=max(x["tau_sum"] for x in rs), tau_max=max(x["tau_max"] for x in rs),
               trip=max(x.get("trip", 0) for x in rs), clear=min(x["clear"] for x in rs), stand=min(x["stand"] for x in rs),
               spring_F=max(x["spring_F"] for x in rs), hidden=r["occlusion"]["hidden_points"], margin_px=r["occlusion"]["margin_px"],
               ok=r["ok"], fails=r["fails"])
    if "limp" in r:
        out["limp_touch"] = sorted({str(t) for v in r["limp"].values() for t in v["touches"]})
        out["limp_moved"] = max(max(v["moved"]) for v in r["limp"].values())
        out["limp_settled"] = all(v["settled"] for v in r["limp"].values())
        out["limp_height"] = max(v["max_height"] for v in r["limp"].values())
        out["limp_final"] = [q[:4] for q in r["limp"][0.0]["final"]]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("arm")
    ap.add_argument("square", type=float)
    ap.add_argument("border", type=float)
    ap.add_argument("--gap", type=float, default=None, help="pan axis to playing area, mm (default recommended_gap(border))")
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--arcs", action="store_true", help="planner connectivity = direct path OR a leave_home arc (needs go_home to try the reversed arcs)")
    ap.add_argument("--ring-ok", action="store_true", help="allow the outer border ring (not the playing area, pieces or board outline) to be hidden; used where no fold passes otherwise (57 mm squares, 51 mm border)")
    ap.add_argument("--cool", action="store_true", help="only compute the cool-down pose of this layout")
    ap.add_argument("--verify", action="store_true", help="evaluate the stored pose of this layout (no search); exit 1 if a hard constraint fails")
    ap.add_argument("--seeds", action="store_true", help="skip the grid search; only try the poses found at the other layouts of this arm")
    ap.add_argument("--out", default=None)
    ap.add_argument("--pan-max", type=float, default=110.0, help="largest |pan| (deg) the search may use (default 110 = the joint limit; the real servo needs a margin)")
    a = ap.parse_args()
    t0 = time.time()
    w = R.make_world(a.arm, a.square, a.border, None if a.gap is None else a.gap / 1000.0)
    geo, spring, occ = R.Geo(w), R.Spring(a.arm), Both(w, ring_ok=a.ring_ok)
    ready, mos = [], []
    for k in (0, 1):
        mo = Skills(w, k)
        try:
            ready.append(mo.ready_pose())
            mos.append(mo)
        except Exception as e:                          # noqa: BLE001  (planner finds no hover pose at this layout: generic hover for the trip metric, no planner check)
            print(f"no planner ready pose for robot {k} ({e}); generic hover used for trip time, planner connectivity not checked", file=sys.stderr)
            ready.append(np.array([0.0, -0.3, 0.9, 1.0, 0.0, 0.3]))
            mos.append(None)
    _pc = {}

    def planner_ok(k, q):
        """The IK planner (Skills.leave_home / go_home) can only use the DIRECT joint path between the parked pose and the ready hover pose
        for the way home, so that segment must be collision-free for the planner's own Clearance (arm vs board, pieces, trays, clock,
        the other robot AND the own base), and the parked pose itself must clear everything by the planner's margin."""
        mo = mos[k]
        if mo is None:
            return True
        key = (k, tuple(np.round(q, 4)))
        if key not in _pc:
            r = ready[k].copy()
            r[5], r[4] = q[5], q[4]
            ok = False
            if mo.cl.min_dist(q) >= 0.004:
                chains = [[]] + (mo._mids(q, r)[1:] if a.arcs else [])
                for mid in chains:
                    pts, prev = [q], q
                    for qq in (mid + [r]) if mid else [r]:
                        pts += mo._joint_path(prev, qq)
                        prev = qq
                    if mo.check(pts) >= mo.min_clear:
                        ok = True
                        break
            _pc[key] = ok
        return _pc[key]
    print(f"world built {time.time()-t0:.0f}s; ready {np.round(ready[0][:4], 2)}", file=sys.stderr, flush=True)

    def full(qs, label="", limp=False):
        r = R.evaluate(w, geo, spring, occ, qs, ready, limp=limp, label=label)
        for k in (0, 1):
            if r["robots"][k]["spring_F"] > SPRING_F_MAX:
                r["fails"].append(f"r{k} spring {r['robots'][k]['spring_F']:.0f} N")
        for k in (0, 1):
            if not planner_ok(k, np.asarray(qs[k])):
                r["fails"].append(f"r{k} planner: no clear direct path to the ready pose")
        if r["occlusion"]["hidden_points"] == 0 and r["occlusion"]["margin_px"] < MARGIN_PX:
            r["fails"].append(f"margin {r['occlusion']['margin_px']:.0f} px")
        r["ok"] = not r["fails"]
        return r

    def good(r, k):
        return not any(s.startswith(f"r{k} ") for s in r["fails"]) and r["occlusion"]["hidden_points"] == 0 and r["occlusion"]["margin_px"] >= MARGIN_PX

    def cooldown_search():
        # ---- COOL-DOWN pose: the arm's power-off equilibrium (lift on its stop, forearm folded onto the upper arm), reached before a break /
        # long idle, where the servos are switched OFF (zero holding heat). It may hide the board: nothing moves during a break.
        EQ = [-0.995, 1.476, 0.782]
        cool = {}
        reasons = {}
        for k in (0, 1):
            best = None
            for pan, de, dw in itertools.product(np.deg2rad(np.arange(-a.pan_max, a.pan_max + 1, 5.0)), (0.0, -0.1, -0.2, -0.3, -0.45), (0.0, 0.1, 0.2, 0.35, 0.5, -0.1, -0.25, -0.4)):
                q = q6([pan, EQ[0], EQ[1] + de, EQ[2] + dw])
                qs = [fold_standin(0), fold_standin(1)]
                qs[k] = q
                R.set_poses(w, qs)
                c, _cls = R.clearance(w, k, geo)
                why = "self" if R.self_collision(w, k, geo) else "floor" if geo.zmin(k) < -0.004 else f"clear {c*1000:.0f} mm {_cls}" if c < R.CLEAR_MIN else "stand" if R.stand_clearance(w, geo, k) < R.CLEAR_MIN else "planner" if not planner_ok(k, q) else None
                if why:
                    reasons.setdefault(why.split(' ')[0] + (' ' + _cls if why.startswith('clear') else ''), 0)
                    reasons[why.split(' ')[0] + (' ' + _cls if why.startswith('clear') else '')] += 1
                    continue
                tr = R.trip_time(q, ready[k])
                dist = abs(de) + abs(dw) + 0.002 * abs(pan)            # stay close to the equilibrium shape (little travel when the servos are switched off)
                if best is None or dist < best[2]:
                    best = (tr, q, dist)
            cool[k] = best
        cool_row = None
        if cool[0] and cool[1]:
            cq = [cool[0][1], cool[1][1]]
            lr = {f: R.limp_sim(w, cq, spring, geo, friction=f, T=8.0) for f in (0.0, 1.0)}
            R.set_poses(w, cq)
            cool_row = dict(q=[q.tolist() for q in cq], trip=max(cool[0][0], cool[1][0]), tau_joint_servo_on=[[round(float(v), 3) for v in np.abs(R.hold_torque(w, k, spring)) / STALL] for k in (0, 1)],
                            limp_moved=max(max(v["moved"]) for v in lr.values()), limp_touch=sorted({str(t) for v in lr.values() for t in v["touches"]}), limp_min_clear=min(v["min_clear"] for v in lr.values()),
                            limp_settled=all(v["settled"] for v in lr.values()), height=max(R.height(geo, k) for k in (0, 1)))
            print("cool-down", cool_row, file=sys.stderr, flush=True)
        else:
            print("no cool-down pose found", cool, reasons, file=sys.stderr, flush=True)
        return cool_row

    if a.cool:
        row = cooldown_search()
        line = json.dumps(dict(arm=arm_name(a.arm), square=a.square, border=a.border, cool_only=True, cooldown=row), default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
        print("COOL", line)
        if a.out:
            Path(a.out).write_text(line + "\n")
        raise SystemExit(0)
    if a.verify:
        tab = json.load(open(Path(__file__).resolve().parents[1] / "ik_chess/assets/imaging_poses.json"))
        e = tab.get(f"{arm_name(a.arm)}|{a.square*1000:.1f}|{a.border*1000:.0f}")
        if e is None:
            raise SystemExit("no stored pose for this layout")
        qs = [np.array(e["poses"][str(k)][0]) for k in (0, 1)]
        r = full(qs, "verify", limp=True)
        print("VERIFY", json.dumps(summarize(r), default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
        raise SystemExit(0 if r["ok"] else 1)
    rows = {}
    # ---- the old pose and the three templates, as pairs (robot 1 = mirror of robot 0 for the templates) ------------------
    try:
        old = json.load(open(Path(__file__).resolve().parents[2] / "results/ik_chess/restpose/imaging_poses_before.json"))
        key = min((v for v in old.values() if arm_name(v["arm"]) == arm_name(a.arm)), key=lambda v: abs(v["square"] - a.square) * 1000 + abs(v["border"] - a.border) * 100)
        qo = [np.array(key["poses"][str(k)][0]) for k in (0, 1)]
        rows["old tower"] = (qo, summarize(full(qo, "old", limp=True)))
        print("old", rows["old tower"][1], file=sys.stderr, flush=True)
    except Exception as e:                              # noqa: BLE001
        print("no old pose:", e, file=sys.stderr)
    try:
        ia = json.load(open(Path(__file__).resolve().parents[2] / "results/ik_chess/restpose/imaging_poses_ikagent.json"))
        key = min((v for v in ia.values() if arm_name(v["arm"]) == arm_name(a.arm)), key=lambda v: abs(v["square"] - a.square) * 1000 + abs(v["border"] - a.border) * 100)
        qi = [np.array(key["poses"][str(k)][0]) for k in (0, 1)]
        rows["IK-agent pose"] = (qi, summarize(full(qi, "ikagent", limp=True)))
        print("ikagent", rows["IK-agent pose"][1], file=sys.stderr, flush=True)
    except Exception as e:                              # noqa: BLE001
        print("no ik-agent pose:", e, file=sys.stderr)
    pans = np.deg2rad(np.arange(-a.pan_max, a.pan_max + 1, 10.0))
    for name, shapes in TEMPLATES.items():
        best = None
        for pan, shape in itertools.product(pans, shapes):
            q0 = q6([pan, *shape])
            if (q0[:4] < LO - 1e-9).any() or (q0[:4] > HI + 1e-9).any():
                continue
            qs = [q0, mirror(q0)]
            r = full(qs, name)
            nf = len(r["fails"])
            c = cost(r["robots"][0], r["robots"][0]["trip"]) + 100 * nf
            if best is None or c < best[0]:
                best = (c, qs, r)
        qs = best[1]
        rows[name] = (qs, summarize(full(qs, name, limp=True)))
        print(name, np.round(qs[0][:4], 2).tolist(), {k: v for k, v in rows[name][1].items() if k in ("height", "tau_sum", "hidden", "limp_moved", "limp_touch", "fails")}, file=sys.stderr, flush=True)

    # ---- grid search of robot 0 (robot 1 parked as the mirror fold), mirror onto robot 1, refine, power-loss ranking ----------
    step = (np.deg2rad(20), np.deg2rad(14), np.deg2rad(20), np.deg2rad(20)) if not (a.quick or a.seeds) else (np.deg2rad(30 if a.quick else 200),) * 4
    grids = [np.arange(LO[i], HI[i] + 1e-9, step[i]) for i in range(4)]
    other = fold_standin(1)
    cand = []
    for p in itertools.product(*grids):
        q = q6(p)
        res = cheap(w, geo, spring, 0, q, [q, other])
        if res is None:
            continue
        h, tau = res
        if h > 0.95:
            continue
        L_, F_ = spring.tendon(q[1])
        if F_ > SPRING_F_MAX:
            continue
        cand.append((W_H * h + W_SUM * np.abs(tau).sum() / STALL + W_MAX * np.abs(tau).max() / STALL + W_TRIP * R.trip_time(q, ready[0]), q))
    cand.sort(key=lambda c: c[0])
    if a.seeds:
        cand = []
    print(f"robot 0: {len(cand)} cheap-feasible, {time.time()-t0:.0f}s", file=sys.stderr, flush=True)

    def pair_ok(q):
        r = full([q, mirror(q)])
        return r, all(good(r, k) for k in (0, 1))

    feas = []
    for c0, q in cand[:3000]:
        if not (planner_ok(0, q) and planner_ok(1, mirror(q))):
            continue
        r, ok = pair_ok(q)
        if ok:
            feas.append((cost(r["robots"][0], r["robots"][0]["trip"]), q))
            if len(feas) >= 30:
                break
    print(f"{len(feas)} feasible mirrored pairs, {time.time()-t0:.0f}s", file=sys.stderr, flush=True)
    pairs = []                                            # (cost, q0, q1)
    if feas:
        refined = []
        for c0, q in feas[:8]:
            best_c, best_q = c0, q
            for sz in (np.deg2rad(6), np.deg2rad(3), np.deg2rad(1.5)):
                improved = True
                while improved:
                    improved = False
                    for i in range(4):
                        for sgn in (-1, 1):
                            p = best_q.copy()
                            p[i] += sgn * sz
                            if not (LO[i] - 1e-9 <= p[i] <= HI[i] + 1e-9):
                                continue
                            r, ok = pair_ok(p)
                            if ok:
                                c = cost(r["robots"][0], r["robots"][0]["trip"])
                                if c < best_c - 1e-6:
                                    best_c, best_q, improved = c, p, True
            refined.append((best_c, best_q))
        refined.sort(key=lambda c: c[0])
        pairs = [(c, q, mirror(q)) for c, q in refined]
    else:                                                # no mirrored pair: each robot on its own (occlusion counted per robot), then pair them
        print("mirrored pair infeasible: independent poses", file=sys.stderr, flush=True)
        solo = []
        for k in (0, 1):
            ck = []
            for p in itertools.product(*grids):
                q = q6(p)
                res = cheap(w, geo, spring, k, q, [q, q] if False else [fold_standin(0), fold_standin(1)])
                if res is None:
                    continue
                h, tau = res
                L_, F_ = spring.tendon(q[1])
                if F_ > SPRING_F_MAX:
                    continue
                ck.append((W_H * h + W_SUM * np.abs(tau).sum() / STALL + W_MAX * np.abs(tau).max() / STALL + W_TRIP * R.trip_time(q, ready[k]), q))
            ck.sort(key=lambda c: c[0])
            if a.seeds:
                ck = []
            good_k = []
            for c0, q in ck[:3000]:
                if not planner_ok(k, q):
                    continue
                qs = [fold_standin(0), fold_standin(1)]
                qs[k] = q
                r = R.evaluate(w, geo, spring, occ, qs, ready, limp=False, solo=k)
                rk = r["robots"][k]
                if rk["spring_F"] <= SPRING_F_MAX and not any(s_.startswith(f"r{k} ") for s_ in r["fails"]) and r["occlusion"]["hidden_points"] == 0 and r["occlusion"]["margin_px"] >= MARGIN_PX:
                    good_k.append((cost(rk, rk["trip"]), q))
                    if len(good_k) >= 6:
                        break
            print(f"  robot {k}: {len(good_k)} solo-feasible, {time.time()-t0:.0f}s", file=sys.stderr, flush=True)
            solo.append(good_k)
        for (c0, q0), (c1, q1) in itertools.product(solo[0], solo[1]):
            r = full([q0, q1])
            if r["ok"] or not any(s_.startswith(("r0 ", "r1 ", "occluded", "margin")) for s_ in r["fails"]):
                pairs.append((c0 + c1, q0, q1))
        pairs.sort(key=lambda c: c[0])
    picks = []
    for c, q0, q1 in pairs[:6]:
        r = full([q0, q1], "search", limp=True)
        s_ = summarize(r)
        tot = c + W_MOVE * s_.get("limp_moved", 9)
        print(f"  cand q0={np.round(q0[:4], 3).tolist()} q1={np.round(q1[:4], 3).tolist()} cost {c:.3f} moved {s_.get('limp_moved', 0):.2f} ok={r['ok']} {r['fails'][:2]}", file=sys.stderr, flush=True)
        if r["ok"]:
            picks.append((tot, (q0, q1), s_))
    if not picks:                                        # seed with the poses found at other layouts of this arm (robot 0 and robot 1 poses combined)
        print("search found nothing: trying the poses of the other layouts", file=sys.stderr, flush=True)
        tab = json.load(open(Path(__file__).resolve().parents[1] / "ik_chess/assets/imaging_poses.json"))
        seeds = [[np.array(e["poses"][str(k)][0]) for e in tab.values() if arm_name(e["arm"]) == arm_name(a.arm)] for k in (0, 1)]
        for q0, q1 in itertools.product(seeds[0], seeds[1]):
            r = full([q0, q1], "seed", limp=False)
            print("  seed", np.round(q0[:4], 2).tolist(), np.round(q1[:4], 2).tolist(), r["fails"][:4], file=sys.stderr, flush=True)
            if r["ok"]:
                r = full([q0, q1], "seed", limp=True)
                if r["ok"]:
                    picks.append((cost(r["robots"][0], r["robots"][0]["trip"]) + cost(r["robots"][1], r["robots"][1]["trip"]) + W_MOVE * summarize(r).get("limp_moved", 9), (q0, q1), summarize(r)))
    if not picks:
        raise SystemExit("no pose passes every hard constraint")
    picks.sort(key=lambda c: c[0])
    qbest = list(picks[0][1])
    rows["searched"] = (qbest, picks[0][2])
    final = full(qbest, "chosen", limp=True)
    cool_row = cooldown_search()
    out = dict(arm=arm_name(a.arm), square=a.square, border=a.border, cooldown=cool_row, gap=float(w.L.center[1] - 0.0388 - 4 * a.square),
               poses={str(k): [rows["searched"][0][k].tolist(), final["occlusion"]["hidden_points"], 0.0] for k in (0, 1)},
               partly=0.0, fully=0.0, final=final, rows={n: dict(q=[q.tolist() for q in qs], **sm) for n, (qs, sm) in rows.items()})
    line = json.dumps(out, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    if a.out:
        Path(a.out).write_text(line + "\n")
    print(line)
    print("verdict ok" if final["ok"] else f"FAILS {final['fails']}", file=sys.stderr)


if __name__ == "__main__":
    main()
