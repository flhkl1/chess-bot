"""#108: path length of the approach from the parked pose to the pre-grasp point (column top) versus the straight joint-space line, for every start square, and how close the approach TCP
comes to the board centre. Plans only (travel_either is intercepted, nothing executes). IK_LAZY_HOME=0 reproduces the old detour via the ready pose.
python scripts/approach_report.py [--out x.json]"""
import argparse, json, sys
from pathlib import Path
import chess
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills, LAZY_HOME, Fail
from ik_chess.player import Player
from ik_chess.world import SimWorld

ap = argparse.ArgumentParser()
ap.add_argument("--out", default=None)
a = ap.parse_args()
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "oracle")
b = chess.Board()
pl.reset(b)
cen = np.asarray(L.center, float)


class Stop(Exception):
    pass


cap = {}


def pts_clear_straight(mo, q0, qg6):
    from ik_chess.motion import PREF_CLEAR
    return mo.check_leaving(mo._joint_path(q0, qg6, n_per_rad=30)) >= PREF_CLEAR


orig = Skills.travel_either


def spy(self, top_tcp, plan, qs, g, label, held=None, rel=None):
    q0 = self.q_now().copy()
    path = orig(self, top_tcp, plan, qs, g, label, held=held, rel=rel)
    cap.update(q0=q0, path=[np.asarray(p, float) for p in path], label=label)
    raise Stop()


Skills.travel_either = spy
rows = []
for sq in chess.SQUARES:
    pc = b.piece_at(sq)
    if pc is None:
        continue
    name = pl.sq2name[chess.square_name(sq)]
    k = pl.robot_for(pc.color)
    mo = mos[k]
    cap.clear()
    try:
        mo.pick(name, w.pos(name)[:2])
    except Stop:
        pass
    except Fail as e:
        rows.append(dict(sq=chess.square_name(sq), robot=k, fail=str(e)[:80]))
        continue
    tier_ = mo.direct_log[-1] if mo.direct_log else None
    t_plan = mo.direct_times[-1] if mo.direct_times else None
    mo.at_home = True
    mo._pq, mo._pc = [], []
    q0, path = cap["q0"], np.array(cap["path"])
    straight = float(np.linalg.norm(path[-1][:5] - q0[:5]))
    plen = float(np.linalg.norm(np.diff(path[:, :5], axis=0), axis=1).sum() + np.linalg.norm(path[0][:5] - q0[:5]))
    straight_inf = float(np.abs(path[-1][:5] - q0[:5]).max())
    plen_inf = float(np.abs(np.diff(np.vstack([q0[:5], path[:, :5]]), axis=0)).max(1).sum())
    tcp = np.array([mo.kin.fk(q[:5])[0] for q in path])
    dcen = np.linalg.norm(tcp[:, :2] - cen, axis=1).min()
    pts_ = mo._joint_path(q0, np.append(path[-1][:5], q0[5]), n_per_rad=30)
    dcl, who = 1.0, None
    for qq in mo.densify(pts_):
        d_, w_ = mo.cl.min_dist(qq, None, None, detail=True)
        if d_ < dcl:
            dcl, who = d_, w_
    # fairer baselines (#108): the shortest clearance-respecting path = the straight joint line, else the shortest one-via joint path, at 15 mm and at 5 mm
    from ik_chess.motion import PREF_CLEAR, DIRECT_CLEAR
    qg6 = np.append(path[-1][:5], q0[5])
    def l2(pts_):
        a_ = np.vstack([q0[:5]] + [np.asarray(p_)[:5] for p_ in pts_])
        return float(np.linalg.norm(np.diff(a_, axis=0), axis=1).sum())
    short = {}
    for thr in (DIRECT_CLEAR, PREF_CLEAR):
        st = mo._joint_path(q0, qg6, n_per_rad=30)
        if mo.check_leaving(st) >= thr and mo._centre_ok(st, qg6):
            short[thr] = l2(st)
        else:
            vv = mo._shortest_via(q0, qg6, None, None, clear=thr, max_cands=400)
            short[thr] = None if vv is None else l2(vv)
    chosen_cl = mo.check_leaving([np.asarray(p_) for p_ in path]) * 1000
    shortest = short[PREF_CLEAR]
    rows.append(dict(tier=tier_, plan_s=t_plan, chosen_min_clear_mm=chosen_cl, shortest15=short[DIRECT_CLEAR], shortest5=short[PREF_CLEAR], ratio_to_shortest15=(plen / short[DIRECT_CLEAR] if short[DIRECT_CLEAR] else None), ratio_to_shortest5=(plen / short[PREF_CLEAR] if short[PREF_CLEAR] else None), fell_back_to_5mm=bool(short[DIRECT_CLEAR] is None), shortest_feasible_l2=shortest, ratio_to_shortest=(plen / shortest if shortest else None), direct_clear_mm=float(dcl * 1000), direct_worst=str(who), sq=chess.square_name(sq), robot=k, ratio_l2=plen / max(straight, 1e-9), ratio_inf=plen_inf / max(straight_inf, 1e-9), min_dist_to_centre_mm=float(dcen * 1000)))
ok = [r for r in rows if "ratio_l2" in r]
r15 = np.array([r["ratio_to_shortest15"] for r in ok if r.get("ratio_to_shortest15")])
if len(r15):
    print(f"ratio of the CHOSEN approach to the shortest path at 15 mm clearance: median {np.median(r15):.2f} max {r15.max():.2f}, within 15%: {(r15 <= 1.15).sum()}/{len(r15)}; squares with no 15 mm path (fell back to 5 mm): {[r['sq'] for r in ok if r['fell_back_to_5mm']]}")
pt = np.array([r["plan_s"] for r in ok if r.get("plan_s") is not None])
if len(pt):
    print(f"direct/via planning time per approach: median {np.median(pt):.2f} s, p95 {np.percentile(pt, 95):.2f} s, max {pt.max():.2f} s; squares over 1 s: {[r['sq'] for r in ok if r.get('plan_s') and r['plan_s'] > 1.0]}")
print("tiers:", sorted(set(str(r.get("tier")).split(":")[-1] for r in ok)), "not at the 15 mm tier:", [r["sq"] for r in ok if r.get("tier") and not str(r["tier"]).endswith("@15")])
print("chosen path min clearance mm: min %.1f, median %.1f" % (min(r["chosen_min_clear_mm"] for r in ok), np.median([r["chosen_min_clear_mm"] for r in ok])))
rs = np.array([r["ratio_to_shortest"] for r in ok if r.get("ratio_to_shortest")])
if len(rs):
    print(f"ratio of the current approach to the shortest feasible (one via pose, >= 5 mm): median {np.median(rs):.2f} max {rs.max():.2f}, within 15%: {(rs <= 1.15).sum()}/{len(rs)}; no feasible via found for {len(ok) - len(rs)} squares")
print(f"LAZY_HOME={LAZY_HOME}  squares {len(rows)}, planned {len(ok)}, failed {len(rows) - len(ok)}")
for r in rows:
    print(r)
if ok:
    rl = np.array([r["ratio_l2"] for r in ok]); ri = np.array([r["ratio_inf"] for r in ok])
    print(f"ratio to the straight joint-space line: L2 median {np.median(rl):.2f} max {rl.max():.2f}, within 15%: {(rl <= 1.15).sum()}/{len(rl)}; max-joint metric median {np.median(ri):.2f} max {ri.max():.2f}, within 15%: {(ri <= 1.15).sum()}/{len(ri)}")
if a.out:
    json.dump(rows, open(a.out, "w"), default=float)
