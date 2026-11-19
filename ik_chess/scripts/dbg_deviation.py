"""Executed vs planned TCP path in one ply of a trace, and actuator saturation, around the first knock.
python dbg_deviation.py TRACE.npz PLY [piece_knocked]"""
import json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
z = np.load(sys.argv[1], allow_pickle=True)
allp = sys.argv[2] == "all"; ply = None if allp else int(sys.argv[2]); knocked = sys.argv[3] if len(sys.argv) > 3 else None
q, tau, plyarr = z["q"], np.abs(z["qfrc_actuator"]), z["ply"]
plans = [p for p in json.loads(str(z["plan"])) if allp or p.get("ply") == ply]
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=7, arm="long", offset_frac=0.25, knight_tidy=True)
fr = np.flatnonzero(plyarr == (ply if ply else 1))
print("segments", len(plans))
first_move = None
if knocked:
    a = w.qadr[knocked]
    base = q[fr[0]][a:a + 3]
    for f in fr:
        if np.linalg.norm(q[f][a:a + 3] - base) > 0.003:
            first_move = f; break
    print(knocked, "first moves > 3 mm at frame", first_move)
tot_dev = []
ALL = []
LOC = []
for p in plans:
    k = p["robot"]; kin = w.kins[k]; qa = w.meta["robots"][k]["qadr"][:5]
    f0, f1 = p["f0"], p["f1"]
    pts = np.array(p["pts"])
    if f1 <= f0:
        continue
    ex = np.array([kin.fk(q[f][qa])[0] for f in range(f0, min(f1, len(q)))])
    # distance of every executed TCP sample to the planned polyline (path deviation, independent of timing)
    d = []
    for e in ex:
        seg = np.linalg.norm(pts - e, axis=1)
        d.append(seg.min())
    d = np.array(d) * 1000
    qq = np.array([q[f][qa] for f in range(f0, min(f1, len(q)))]); dtf = float(z['frame_period_s'])
    jerk = float(np.sqrt(np.mean(np.diff(qq, 3, axis=0) ** 2)) / dtf ** 3) if len(qq) > 5 else 0.0
    cols = list(range(6 * k, 6 * k + 5))
    sat = (tau[f0:f1][:, cols] >= 0.99 * 2.94).any(axis=1).mean()
    near = ""
    if first_move is not None and f0 <= first_move < f1:
        i = first_move - f0
        near = f"  <-- first contact in this segment: deviation at contact {d[max(0,i-2):i+3].max():.1f} mm"
    if allp:
        n_ = len(d); LOC.append((d[: max(1, n_ // 5)].mean(), d[n_ // 5: max(n_ // 5 + 1, 4 * n_ // 5)].mean(), d[4 * n_ // 5:].mean(), float(np.argmax(d)) / n_, p['kind']))
        ALL.append((d.max(), np.percentile(d, 95), sat, jerk)); continue
    print(f"{p['kind']:9s} robot {k} frames {f0}-{f1}: planned pts {len(pts)}, max deviation {d.max():.1f} mm, median {np.median(d):.1f}, saturated {sat*100:.0f}% of frames{near}")
    tot_dev.append(d.max())

if allp and ALL:
    A = np.array(ALL)
    print(f"ALL SEGMENTS n={len(A)}: max deviation over the game {A[:,0].max():.1f} mm, median of segment maxima {np.median(A[:,0]):.1f} mm, p95 of deviation (median over segments) {np.median(A[:,1]):.1f} mm; frames saturated: mean {A[:,2].mean()*100:.1f}%, max {A[:,2].max()*100:.0f}%; rms jerk (median over segments) {np.median(A[:,3]):.0f} rad/s^3")

if allp and LOC:
    import collections
    byk = collections.defaultdict(list)
    for a, b, c, pos, k in LOC:
        byk[k].append((a, b, c, pos))
    for k, v in byk.items():
        v = np.array(v)
        print(f"{k:9s} n={len(v)}: mean deviation first 20% {v[:,0].mean():.1f} mm, middle {v[:,1].mean():.1f} mm, last 20% {v[:,2].mean():.1f} mm; position of the max along the segment (0-1) median {np.median(v[:,3]):.2f}")
