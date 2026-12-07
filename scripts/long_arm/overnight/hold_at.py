"""Hold the closed jaw straight (vertical) over a square at a chosen FK TCP height above the board model, then leave the arm there with torque
ON (no finish, no park), for a ruler reading of the real jaw-tip-to-board gap. The runner's own hover (collision-checked) and TCP jog.
  hold_at.py SQUARE MM_ABOVE_MODEL_TOP [--execute] [--settle SECONDS]
--settle: the jog ends with a hold of that length (kind "move"), so the replayer's droop trim integrates the way it does in a grasp's
pre-close hold (12-07: without it the shoulder lift stuck 1.3 deg short at b1/f1 and the tip hung ~20 mm low)."""
import sys, time
import numpy as np
sys.path.insert(0, "ik_chess")
from real import paths  # noqa
import real.cli as C
import chess
sq, above = sys.argv[1], float(sys.argv[2]) / 1000.0
execute = "--execute" in sys.argv
settle = float(sys.argv[sys.argv.index("--settle") + 1]) if "--settle" in sys.argv else 0.0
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
if settle > 0 and jog.ok:
    n = int(round(settle / jog.dt))
    jog.traj = np.vstack([jog.traj, np.repeat(jog.traj[-1:], n, 0)])
    jog.kinds = ["move"] * len(jog.traj)                      # free space: the hold trim runs (the jog's own kinds may be None: then no trim at all)
    if jog.clear_m is not None:
        jog.clear_m = np.r_[jog.clear_m, np.full(n, np.nan)]
    print(f"settle: {settle:.1f} s hold at the target ({n} ticks), droop trim " + (f"on (max {np.degrees(s.replayer.hold_correction):.1f} deg per joint)" if s.replayer is not None else "(dry run: no replayer)"))
s.execute(jog, lock=q[5])
if settle > 0 and s.replayer is not None and s.replayer.trim_log:
    print("trim log (last):", s.replayer.trim_log[-3:])
if execute:
    time.sleep(1.0)
    qm = np.median(np.array([s.q_now() for _ in range(5)]), 0)
    zt = float(tw.tcp_of(qm[:5])[2])
    print(f"HOLDING over {sq}: TCP by FK (measured joints) {zt*1000:.1f} mm = {(zt-top)*1000:.1f} mm above the model's board top; jaw {np.degrees(qm[5]):.1f} deg; tilt {tw.kin.tilt_yaw_deg(qm[:5])[0]:.1f} deg")
s.close()          # NEVER cuts torque: the arm holds this pose
