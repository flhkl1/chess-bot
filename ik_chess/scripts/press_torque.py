"""Static (gravity + spring) joint torque of every clock-press candidate pose, as a fraction of the 2.94 N.m stall, at a given trace state.
python press_torque.py TRACE.npz FRAME ROBOT [border] [set]   -> table + plots of the executed joints and torques around the press (png in results/ik_chess/)"""
import sys
from pathlib import Path
import numpy as np, mujoco
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.geometry import layout_for
from ik_chess.world import SimWorld
from ik_chess.motion import Skills, YAWS
from ik_chess.arm import STALL
z = np.load(sys.argv[1], allow_pickle=True)
f0, k = int(sys.argv[2]), int(sys.argv[3])
border = float(sys.argv[4]) if len(sys.argv) > 4 else 0.015
pset = sys.argv[5] if len(sys.argv) > 5 else "dgt_plastic_95"
L = layout_for(0.057, "long", two_robots=True, border=border, piece_set=pset)
w = SimWorld(L, seed=4, arm="long", offset_frac=0.25, knight_tidy=True)
q = z["q"][f0]
w.d.qpos[:len(q)] = q
mujoco.mj_forward(w.m, w.d)
mos = [Skills(w, i) for i in range(2)]
mo = mos[k]
qa = w.meta["robots"][k]["qadr"]
mo.srv.q_cmd = np.array([w.d.qpos[a] for a in qa])
tm = mo.srv._torque_model()
def ratio(q6):
    return np.abs(tm.tau(np.asarray(q6)[:5], np.zeros(5), np.zeros(5))) / STALL
q_now = mo.q_now()
print("static torque / stall at the current (press) pose [pan lift elbow wrist roll]:", np.round(ratio(q_now), 2).tolist())
xy = L.button_xy(k == 1 if False else (k != 0))       # white presses the white button; robot 1 is white in this layout
zt = L.button_top
z_lo = zt - L.button_travel + 0.0063 - 0.007
z_hi = zt + 0.045
rows = []
for tilt in mo.tilts:
    for yaw in mo.yaw_order(YAWS[::3], xy):
        qs = mo.column(np.asarray(xy), z_hi, z_lo, yaw, tilt, q_now[:5])
        if qs is None:
            continue
        rb, rt = ratio(qs[-1]), ratio(qs[0])
        rows.append((float(max(rb.max(), rt.max())), tilt, float(np.degrees(yaw)), rb.round(2).tolist(), rt.round(2).tolist()))
rows.sort()
print(f"{len(rows)} reachable press poses (tilt deg, yaw deg): worst joint static torque / stall at the pressed pose and at the column top; best 8 and worst 3:")
for r in rows[:8] + rows[-3:]:
    print(f"  max {r[0]:.2f}  tilt {r[1]:+.0f} yaw {r[2]:.0f}  pressed {r[3]}  top {r[4]}")
# plots: executed joints + torque% around the press
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
fr = np.arange(f0 - 4, min(f0 + 120, len(z["q"])))
fp = float(z["frame_period_s"])
J = np.array([[z["q"][f][a] for a in qa[:5]] for f in fr])
T = np.abs(z["qfrc_actuator"][fr][:, 6 * k:6 * k + 5]) / STALL * 100
fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
for j, nm in enumerate(["pan", "shoulder lift", "elbow", "wrist flex", "wrist roll"]):
    ax[0].plot((fr - fr[0]) * fp, J[:, j], label=nm)
    ax[1].plot((fr - fr[0]) * fp, T[:, j], label=nm)
ax[0].set_ylabel("executed joint angle (rad)"); ax[0].legend(ncol=5, fontsize=8)
ax[1].axhline(100, color="r", ls="--"); ax[1].axhline(80, color="orange", ls=":")
ax[1].set_ylabel("actuator torque (% of stall)"); ax[1].set_xlabel("time after the press (s)")
ax[0].set_title("after the clock press: the pan swings while shoulder lift sits at 100% of stall and does not move")
out = Path(sys.argv[1]).with_name("press_torque_plot.png")
fig.tight_layout(); fig.savefig(out, dpi=110)
print("plot:", out)
