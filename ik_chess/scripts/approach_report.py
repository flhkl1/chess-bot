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
    # fairer baseline (#108, main's rule): the shortest clearance-respecting path = the straight joint line with ONE via pose, searched in joint space, shortest first, >= PREF_CLEAR
    from ik_chess.motion import PREF_CLEAR
    qg6 = np.append(path[-1][:5], q0[5])
    cands = []
    for tt in (0.3, 0.5, 0.7):
        base = q0[:5] + tt * (qg6[:5] - q0[:5])
        for d1 in np.linspace(-0.8, 0.8, 9):
            for d2 in np.linspace(-0.8, 0.8, 9):
                for d0 in (0.0, -0.3, 0.3):
                    m5 = base + np.array([d0, d1, d2, 0.0, 0.0])
                    ln = float(np.linalg.norm(m5 - q0[:5]) + np.linalg.norm(qg6[:5] - m5))
                    cands.append((ln, m5))
    cands.sort(key=lambda c: c[0])
    best = None
    lo_, hi_ = mo.srv._joint_limits()
    for ln, m5 in cands[:400]:
        if (m5 < lo_).any() or (m5 > hi_).any():
            continue
        pts_v = mo._joint_path(q0, np.append(m5, q0[5]), n_per_rad=30) + mo._joint_path(np.append(m5, q0[5]), qg6, n_per_rad=30)
        if mo.check_leaving(pts_v) >= PREF_CLEAR:
            best = ln
            break
    shortest = min(straight, best) if (best is not None and pts_clear_straight(mo, q0, qg6)) else best
    rows.append(dict(shortest_feasible_l2=shortest, ratio_to_shortest=(plen / shortest if shortest else None), direct_clear_mm=float(dcl * 1000), direct_worst=str(who), sq=chess.square_name(sq), robot=k, ratio_l2=plen / max(straight, 1e-9), ratio_inf=plen_inf / max(straight_inf, 1e-9), min_dist_to_centre_mm=float(dcen * 1000)))
ok = [r for r in rows if "ratio_l2" in r]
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
