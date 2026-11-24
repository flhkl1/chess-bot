"""#111 probe: play a few moves with the time law named by IK_TIME_LAW and print, per executed trajectory, the new time, the min-jerk time of the same path (IK_LAW_COMPARE=1),
the binding limits, plus a check that the shoulder spring is in the torque model.
python scripts/law_probe.py [uci ...]   (FEN via --fen)"""
import argparse, json, os, sys
from pathlib import Path
import chess
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.motion import Skills
from ik_chess.player import Player
from ik_chess.vision import Refiner
from ik_chess.world import SimWorld

ap = argparse.ArgumentParser()
ap.add_argument("moves", nargs="*", default=["e2e4"])
ap.add_argument("--fen", default=chess.STARTING_FEN)
ap.add_argument("--out", default=None)
a = ap.parse_args()
L = layout_for(0.057, "long", two_robots=True, border=0.025, piece_set="polyhaven_staunton")
w = SimWorld(L, seed=4, arm="long", offset_frac=0.02, knight_tidy=True)
w.reset_arms()
mos = [Skills(w, k) for k in range(2)]
pl = Player(w, mos, "wrist", refiner=Refiner(w, 0.0, 0.0, seed=4))
b = chess.Board(a.fen)
pl.reset(b)
tm = mos[0].srv._torque_model()
q = np.array([0.0, -0.3, 0.9, 1.0, 0.0])
t_with = tm.tau(q, np.zeros(5), np.zeros(5))
st = tm.m.tendon_stiffness.copy()
tm.m.tendon_stiffness[:] = 0
t_wo = tm.tau(q, np.zeros(5), np.zeros(5))
tm.m.tendon_stiffness[:] = st
print("SPRING check: ntendon", tm.m.ntendon, "static torque with spring", np.round(t_with, 3), "without", np.round(t_wo, 3), flush=True)
rows = []
for u in a.moves:
    mv = chess.Move.from_uci(u)
    pl.touch, pl.handled = {}, set()
    for m in mos:
        m.srv.law_log.clear()
    r = pl.play(b, mv)
    print(u, "OK" if r.ok else f"FAIL {r.phase} {r.why}", f"t={r.sim_s:.2f}s err={r.err_mm:.1f} knocked={r.knocked}", flush=True)
    for k, m in enumerate(mos):
        for e in m.srv.law_log:
            if "error" in e:
                print("  LAW ERROR", e); continue
            print(f"  robot {k} {e['kind']:8s} held={int(e['held'])} T={e['T']:.2f}s (min-jerk {e['T_minjerk'] if e['T_minjerk'] is None else round(e['T_minjerk'],2)}) tcp {e['tcp_len']:.2f}m iters {e['iters']} tq {e['torque_util']:.2f} "
                  f"bind {json.dumps({k_: round(v_, 2) for k_, v_ in e['binding'].items() if k_ != '_peak_util'})} peak {json.dumps({k_: round(v_, 2) for k_, v_ in e['binding']['_peak_util'].items()})}", flush=True)
            rows.append(e)
    for k, m in enumerate(mos):
        if m.place_log:
            print(f"  SLIP robot {k} {m.place_log[-1]['piece']} tilt_in_jaws {m.place_log[-1]['tilt_in_jaws']} err_in_jaws_mm {m.place_log[-1]['err_in_jaws_mm']} err_released_mm {m.place_log[-1]['err_released_mm']}", flush=True)
            m.place_log.clear()
    if r.ok:
        b.push(mv)
if a.out:
    json.dump(rows, open(a.out, "w"), default=float)
