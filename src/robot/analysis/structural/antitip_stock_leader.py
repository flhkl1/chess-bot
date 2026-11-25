"""Stock SO-101 leader (user decision: the leader stays stock, no spring) with realistic operator loads in its usual setup: base (87 x 110 mm footprint) clamped to the table with 2 clamps.
Operator force 10 N (reachable: the stock leader handle is a light plastic handle) and 30 N (fault envelope) at the handle (= the gripper frame), any direction, full joint grid.
python antitip_stock_leader.py"""
import sys, json
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
import stability_whole as sw, stability_fix as sf, loads
from common import RESULTS

class StockArm(sw.Arm):
    def __init__(self):
        import mujoco
        self.ext = "stock"; self.spring_spec = loads.SPRING
        m = self.m = loads.build_model("stock", payload=0.0, camera=False); self.d = mujoco.MjData(m)
        self.dof = [int(m.joint(j).dofadr[0]) for j in loads.JOINTS]; self.qadr = [int(m.joint(j).qposadr[0]) for j in loads.JOINTS]
        self.sh, self.base = m.body("shoulder").id, m.body("base").id; self.sid = m.site("gripperframe").id
        self.jid = [int(m.body_jntadr[m.body(b).id]) for b in ("shoulder", "upper_arm", "lower_arm", "wrist")]
        self.arm_I = np.full(4, sw.ARMATURE)
        for k in self.dof: m.dof_armature[k] = sw.ARMATURE
        mujoco.mj_kinematics(m, self.d); self.O = self.d.xanchor[self.jid[0]].copy(); self.base_com = self.d.xipos[self.base].copy(); self.base_mass = float(m.body_mass[self.base])
        self.names = ("upper_arm", "lower_arm", "wrist", "gripper")

arm = StockArm(); Q = sw.filter_poses(arm, sw.pose_grid((9, 9, 9, 7)), spring=False); U = sw.sphere(162)
robot = dict(zO=float(arm.O[2]), base_mass=arm.base_mass, base_rel=arm.base_com - arm.O)
res = {}
for f in (10.0, 30.0):
    W = sw.hand_data(arm, Q, U, f, spring=False)
    for nm, holds, mass in (("free base only (0.15 kg)", [], 0.0), ("2 clamps on the base flanges 250 N (y +-50, x -20 behind the axis)", [dict(x=-0.02 + 0.0175, y=y, cap_pull=250.0, cap_lat=75.0, clamp=True) for y in (-0.05, 0.05)], 0.0),
                            ("2 clamps 100 N", [dict(x=-0.02 + 0.0175, y=y, cap_pull=100.0, cap_lat=30.0, clamp=True) for y in (-0.05, 0.05)], 0.0),
                            ("base on the 250x250x12 plate + 2 rear clamps 250 N", None, 0.45)):
        if holds is None:
            sh = sf.Sheet(0.25, 0.25, 0.012, 0.45, [dict(x=0.08, y=0.0, yaw=0.0)], robot, (), [dict(x=-0.105, y=y, cap_pull=250.0, cap_lat=75.0, clamp=True) for y in (-0.08, 0.08)], 0.3)
        else:
            sh = sf.Sheet(0.087, 0.110, 0.002, 0.02, [dict(x=0.0175, y=0.0, yaw=0.0)], robot, (), holds, 0.3)
        r = sf.assess(sh, [(0, W)], 2.0)
        row = dict(free_tip_SF=r["free"]["tip_SF"], free_slide_SF=r["free"]["slide_SF"])
        if sh.holds:
            h = r["holds"]; row.update(req_pull_N=h["req_pull_per_fastener_N"], cap_N=h["cap_pull_N"], SF_at_cap=h["tip_SF_at_capacity"], PASS=h["PASS"])
        res[f"{f:.0f} N | {nm}"] = row; print(f"hand {f:.0f} N | {nm:62s}", {k: (round(v, 2) if isinstance(v, float) else v) for k, v in row.items()})
json.dump(res, open(RESULTS / "stability" / "antitip_stock_leader.json", "w"), indent=1, default=float)
