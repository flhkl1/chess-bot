"""Hold the closed jaw straight (vertical) over a square at a chosen FK TCP height above the board model, then leave the arm there with torque
ON (no finish, no park), for a ruler reading of the real jaw-tip-to-board gap. The runner's own hover (collision-checked) and TCP jog.
  hold_at.py SQUARE MM_ABOVE_MODEL_TOP [--execute]"""
import sys, time
import numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
import real.cli as C
import chess
sq, above = sys.argv[1], float(sys.argv[2]) / 1000.0
execute = "--execute" in sys.argv
cap = {}
C.build_orig = C.build
argv = ["probe", "--config", "calib/ik_real_long.json", "--spots", sq, "--fen", "8/8/8/8/8/8/8/8 w - - 0 1", "--no-cameras"] + (["--execute"] if execute else [])
def grab(a, need_arm=False):
    cap["a"] = a
    raise SystemExit(0)
C.build = grab
try:
    C.main(argv)
except SystemExit:
    pass
s = C.build_orig(cap["a"])
tw = s.twin
board = chess.Board(None)
xy = np.asarray(tw.L.square_xy(sq), float)
top = float(tw.from_scene(np.r_[xy, tw.L.top_at(xy)])[2])
z = top + above
if not s.at_home():
    s.open_jaw_here()
s.snap_home(board)
s.go_ready(board)
s.set_jaw_here(cap["a"].jaw_deg)
q = s.q_now()
hov = tw.plan_hover(board, ["probe"], q, 0.08, xy={"probe": xy})
s.execute(hov, lock=q[5])
q = s.q_now() if execute else hov.traj[-1]
t0, yaw = tw.kin.tilt_yaw_deg(q[:5])
jog = tw.plan_tcp_jog(q, s.to_scene(np.r_[xy, z]), tilt=0.0, yaw=yaw)
print(f"jog to TCP {z*1000:.1f} mm (model board top {top*1000:.1f} mm + {above*1000:.0f}): ok={jog.ok} {getattr(jog, 'why', '')}")
s.execute(jog, lock=q[5])
if execute:
    time.sleep(1.0)
    qm = np.median(np.array([s.q_now() for _ in range(5)]), 0)
    zt = float(tw.tcp_of(qm[:5])[2])
    print(f"HOLDING over {sq}: TCP by FK (measured joints) {zt*1000:.1f} mm = {(zt-top)*1000:.1f} mm above the model's board top; jaw {np.degrees(qm[5]):.1f} deg; tilt {tw.kin.tilt_yaw_deg(qm[:5])[0]:.1f} deg")
s.close()          # NEVER cuts torque: the arm holds this pose
