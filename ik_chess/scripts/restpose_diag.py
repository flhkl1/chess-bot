"""Diagnostics for the rest-pose work: python scripts/restpose_diag.py mirror|hist|cool SQUARE BORDER
 mirror: why a mirrored pair fails (which object the planner path or the clearance hits)
 hist:   histogram of the reasons that reject robot-0 grid poses (which hard constraint binds)
 cool:   equilibrium (power-off) shapes of the arm and their holding torque / clearances at every pan"""
import itertools, json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from ik_chess import restpose as R
from ik_chess.arm import STALL
from ik_chess.motion import Skills
import find_imaging_pose as F

mode, sq, bd = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
w = R.make_world("long", sq, bd)
geo, sp, occ = R.Geo(w), R.Spring("long"), F.Both(w)
mos = []
for k in (0, 1):
    try:
        m = Skills(w, k); m.ready_pose(); mos.append(m)
    except Exception as e:
        mos.append(None); print("no ready pose robot", k, e)
ready = [m.ready_pose() if m else np.array([0, -0.3, 0.9, 1.0, 0, 0.3]) for m in mos]


def planner_detail(k, q):
    m = mos[k]
    if m is None:
        return None
    r = ready[k].copy(); r[5], r[4] = q[5], q[4]
    worst, who, at = 1.0, None, None
    for i, qq in enumerate(m.densify([q] + m._joint_path(q, r))):
        d, wh = m.cl.min_dist(qq, detail=True)
        if d < worst:
            worst, who, at = d, wh, i
    return worst, who


def class_of(name):
    return "tray" if name.startswith("tray") else "board" if name in ("board_slab",) or name.startswith("lip") else "clock" if name.startswith("clock") or name.startswith("btn") else "piece" if name[:2] in ("w_", "b_") or "_c" in name else name


if mode == "mirror":
    cases = {"crane0+mirror": [-1.9199, 0.4538, 0.0553, -0.2617], "tent": [-1.9199, 0.2443, 1.5214, -1.4486], "tent2": [-1.92, 0.454, 0.055, -0.611]}
    for nm, p in cases.items():
        q0 = F.q6(p); q1 = F.mirror(q0)
        R.set_poses(w, [q0, q1])
        r = R.evaluate(w, geo, sp, occ, [q0, q1], ready, limp=False)
        print(nm, "fails", r["fails"], "hidden", r["occlusion"]["hidden_points"], "margin_px", round(r["occlusion"]["margin_px"], 1), flush=True)
        for k, q in ((0, q0), (1, q1)):
            pd_ = planner_detail(k, q)
            print("   robot", k, "planner worst clearance", None if pd_ is None else (round(pd_[0] * 1000, 1), pd_[1]), "clear", round(r["robots"][k]["clear"] * 1000), r["robots"][k]["clear_cls"], flush=True)
        for k in (0, 1):                       # occlusion of each robot on its own
            print("   solo occlusion robot", k, occ.measure(k)["hidden_points"])
if mode == "hist":
    from collections import Counter
    step = np.deg2rad(20)
    cnt, best = Counter(), []
    grids = [np.arange(F.LO[i], F.HI[i] + 1e-9, (np.deg2rad(14) if i == 1 else step)) for i in range(4)]
    other = F.fold_standin(1)
    for p in itertools.product(*grids):
        q = F.q6(p)
        R.set_poses(w, [q, other])
        if R.self_collision(w, 0, geo):
            cnt["self-collision"] += 1; continue
        if geo.zmin(0) < R.FLOOR_MIN:
            cnt["underground"] += 1; continue
        if spring_f := sp.tendon(q[1])[1] > F.SPRING_F_MAX:
            cnt["spring>20N"] += 1; continue
        c, cls = R.clearance(w, 0, geo)
        if c < R.CLEAR_MIN:
            cnt["clear<30mm to " + str(cls)] += 1; continue
        if R.stand_clearance(w, geo, 0) < R.CLEAR_MIN:
            cnt["stand"] += 1; continue
        o = occ.measure(0)
        if o["hidden_points"] > 0:
            cnt["occluded"] += 1; best.append((o["hidden_points"], p)); continue
        if o["margin_px"] < F.MARGIN_PX:
            cnt["margin<6px"] += 1; continue
        cnt["PASS geometry+occlusion"] += 1
    print(dict(cnt))
    best.sort()
    print("least occluded:", [(h, np.round(p, 2).tolist()) for h, p in best[:8]])
if mode == "cool":
    starts = {"stock fold": [-0.99, 1.5, 0.66], "fold b": [-0.99, 1.69, 0.0], "tent": [0.244, 1.521, -1.449], "crane": [0.0, 0.0, 1.5], "reach": [0.454, 0.055, -0.262], "folded fwd": [0.2, 1.4, 1.2]}
    for nm, sh in starts.items():
        for pan in (-1.9199, 1.5708):
            q0 = F.q6([pan] + sh); q1 = F.q6([-pan] + sh)
            res = R.limp_sim(w, [q0, q1], sp, geo, friction=1.0, T=10.0)
            f = res["final"][0]
            R.set_poses(w, [res["final"][0], res["final"][1]])
            tau = R.hold_torque(w, 0, sp) / STALL
            print(f"{nm:11s} pan {pan:+.2f} -> final lift/elbow/wrist {np.round(f[1:4], 3).tolist()} settled {res['settled']} touches {res['touches']} min_clear {res['min_clear']*1000:.0f} mm "
                  f"height {geo.points(0)[:, 2].max():.3f} tau/stall {np.round(tau, 2).tolist()} spring {sp.tendon(f[1])[1]:.1f} N zmin {geo.zmin(0)*1000:.0f}", flush=True)
if mode == "scan":
    # shapes (lift, elbow, wrist) scanned over the pan angle, both robots (robot 1 = same shape, pan sign as given) with solo occlusion
    shapes = {"tent(r1 of 57/25)": [-0.768, 1.103, 1.484], "tent b": [-0.6, 1.1, 1.3], "tent c": [-0.9, 1.3, 1.5], "stock fold": [-0.995, 1.452, 0.087], "tent(r0-like) up": [0.244, 1.521, -1.449]}
    other = F.fold_standin(1)
    for nm, sh in shapes.items():
        for k in (0, 1):
            row = []
            for pand in range(-110, 111, 10):
                q = F.q6([np.deg2rad(pand)] + sh)
                qs = [F.fold_standin(0), F.fold_standin(1)]; qs[k] = q
                R.set_poses(w, qs)
                o = occ.measure(k)
                c, cls = R.clearance(w, k, geo)
                pl = planner_detail(k, q)
                bad = []
                if R.self_collision(w, k, geo): bad.append("self")
                if geo.zmin(k) < R.FLOOR_MIN: bad.append("floor")
                if c < R.CLEAR_MIN: bad.append(f"clr{c*1000:.0f}{cls}")
                if o["hidden_points"]: bad.append(f"occ{o['hidden_points']}")
                elif o["margin_px"] < F.MARGIN_PX: bad.append(f"mrg{o['margin_px']:.0f}")
                if pl is not None and pl[0] < 0.0006: bad.append("plan:" + (class_of(pl[1][1] or pl[1][0]) if pl[1] else "?"))
                row.append(f"{pand}:{'OK' if not bad else ','.join(bad)}")
            print(nm, "robot", k, " | ".join(row), flush=True)
if mode == "where":
    # where do the hidden sample points of a pose lie? (usage: where SQUARE BORDER pan lift elbow wrist [robot])
    p = [float(x) for x in sys.argv[4:8]]
    k = int(sys.argv[8]) if len(sys.argv) > 8 else 0
    q = F.q6(p)
    qs = [F.fold_standin(0), F.fold_standin(1)]; qs[k] = q
    R.set_poses(w, qs)
    for cam in occ.cams:
        o = cam.measure(k)
        m = cam.hidden_mask
        P = cam.pts
        L = w.L
        c = np.asarray(L.center)
        half = 4 * L.square
        inner = (np.abs(P[:, 0] - c[0]) <= half) & (np.abs(P[:, 1] - c[1]) <= half)
        surf = np.arange(len(P)) < cam.n_surface
        z = P[:, 2] - L.board_top
        print(cam.cam, "hidden", int(m.sum()), "border ring surface", int((m & surf & ~inner).sum()), "playing-area surface", int((m & surf & inner).sum()),
              "piece volume (mid/top)", int((m & ~surf).sum()), flush=True)
        if m.any():
            h = P[m]
            print("   x range", np.round([h[:, 0].min(), h[:, 0].max()], 3), "y range", np.round([h[:, 1].min(), h[:, 1].max()], 3), "board centre", np.round(c, 3), "half", round(half + L.border, 3))
            sqs = set()
            for pt in h[inner[m]]:
                f = int(np.clip(np.floor((pt[0] - (c[0] - half)) / L.square), 0, 7)); r = int(np.clip(np.floor((pt[1] - (c[1] - half)) / L.square), 0, 7))
                sqs.add((f, r))
            print("   playing-area cells touched (col,row in world axes)", sorted(sqs))
