"""Rest stability of the start position: A) 30 s of sim time with both arms parked, B) 30 s with the arms moving near the pieces (ready pose hover) and pressing
the clock, nothing touched.  Max displacement (mm) and tilt change (deg) of every piece relative to t = 0 (after 1 s of settling).  Expect < 0.1 mm, < 0.2 deg.
   python stability_test.py [--set polyhaven_staunton] [--border 0.025]"""
import sys
from pathlib import Path
import numpy as np, mujoco, chess
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
from ik_chess.motion import Skills
from ik_chess.player import Player
pset = sys.argv[sys.argv.index("--set") + 1] if "--set" in sys.argv else "polyhaven_staunton"
border = float(sys.argv[sys.argv.index("--border") + 1]) if "--border" in sys.argv else 0.025
L = layout_for(0.057, "long", two_robots=True, border=border, piece_set=pset)
w = SimWorld(L, seed=3, arm="long", offset_frac=0.05, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "oracle")
pl.reset(chess.Board())
srv = w.servos[0]
def hold(secs):
    for _ in range(int(secs / srv.dt)):
        for k in (0, 1):
            w.servos[k].tick(w.servos[k].q_cmd)
def snap():
    return {n: (w.pos(n).copy(), w.mat(n).copy()) for n in w.names if w.where.get(n, ("",))[0] != "off"}
def report(tag, base, track):
    worst = max(track.items(), key=lambda kv: kv[1][0])
    wt = max(track.items(), key=lambda kv: kv[1][1])
    mm = np.array([v[0] for v in track.values()]); dg = np.array([v[1] for v in track.values()])
    print(f"{tag}: max displacement {mm.max():.3f} mm ({worst[0]}), median {np.median(mm):.3f}; max tilt change {dg.max():.3f} deg ({wt[0]}), median {np.median(dg):.3f}; "
          f"pieces over 0.1 mm: {int((mm > 0.1).sum())}, over 0.2 deg: {int((dg > 0.2).sum())} of {len(mm)}", flush=True)
def run(tag, secs, act=None):
    hold(1.0)
    base = snap()
    track = {n: [0.0, 0.0] for n in base}
    t_end = w.clock.t + secs
    step = 0
    while w.clock.t < t_end:
        if act is not None:
            act(step)
        else:
            hold(0.5)
        step += 1
        for n, (p0, R0) in base.items():
            p, R = w.pos(n), w.mat(n)
            d = np.linalg.norm(p - p0) * 1000
            c = np.clip((np.trace(R0.T @ R) - 1) / 2, -1, 1)
            track[n][0] = max(track[n][0], d); track[n][1] = max(track[n][1], float(np.degrees(np.arccos(c))))
    report(tag, base, {n: tuple(v) for n, v in track.items()})
run("A parked, nothing happens, 30 s", 30.0)
def moving(step):
    k = step % 2
    mo = mos[k]
    try:
        mo.leave_home()                       # hover above the board (ready pose)
        mo.press(w.L.button_xy(k == 1), "w" if k == 1 else "b")
        mo.go_home()
    except Exception as e:                    # a failed press is not the test
        print("  (arm action failed:", type(e).__name__, str(e)[:60], ")", flush=True)
        hold(2.0)
run("B arms hover near the pieces and press the clock, 30 s", 30.0, moving)
