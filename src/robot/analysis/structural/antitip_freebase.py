"""MuJoCo FREE-BASE simulation (independent check of the quasi-static wrench model, issue #61).

The base (+ plate or sheet, carrying extra mass) is a free body standing on four corner feet on a table with friction mu; hold-downs (screws / clamps /
bolts) are connect (ball) constraints to the world whose reaction force is logged and compared with the capacity; the long arm (+140/+150) has its
real shoulder spring (spatial tendon, k = 0.302 N/mm, free length 70 mm), position servos with forcerange +-2.94 N.m (kp 998, kv 2.73, damping, friction
loss and rotor armature of the STS3215 class) and joint limits.  Scenarios: joint-space trajectories (e7-e5, AlphaZero trace), force ramps at the TCP
(stall / human / hand) and power loss (all servos off).  Logged: minimum normal force of the feet, lift-off, plate slip, fastener tension / shear.
"""
from __future__ import annotations

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import loads                                                 # noqa: E402
from common import ARMS                                      # noqa: E402

G = 9.81
KV_OVER_KP = 2.731 / 998.22
TCP_IN_GRIPPER = loads.TCP_IN_GRIPPER


class FreeBase:
    def __init__(self, ext=(140.0, 150.0), payload=0.06, X=0.25, Y=0.25, t=0.012, mass=0.45, pan_from_front=0.045, pan_y=0.0, holds=(), mu=0.3,
                 servo_force=2.94, spring=True, dt=0.0005, extra_mass=0.0, extra_xy=(0.0, 0.0)):
        """holds: [dict(x, y, cap_pull, cap_lat, clamp)] with (x, y) relative to the plate centre (x toward the front)."""
        root = ET.fromstring(loads.model_xml(ext).read_text())
        root.find("compiler").set("meshdir", str(ARMS / "assets"))
        opt = ET.Element("option", timestep=str(dt), integrator="implicitfast", gravity="0 0 -9.81", cone="elliptic"); root.insert(1, opt)
        names = {b.get("name"): b for b in root.iter("body")}
        base = names["base"]; base.set("pos", f"0 0 {t}")
        ET.SubElement(base, "freejoint", name="free")
        px = 0.0388353 - (X / 2 - pan_from_front)                        # plate centre in the base frame (x forward)
        pl = ET.SubElement(base, "body", name="plate", pos=f"{px} {-pan_y} {-t / 2}")
        I = lambda m, a, b: m * (a * a + b * b) / 12
        ET.SubElement(pl, "inertial", pos="0 0 0", mass=str(mass), diaginertia=f"{I(mass, Y, t)} {I(mass, X, t)} {I(mass, X, Y)}")
        ET.SubElement(pl, "geom", name="plate_vis", type="box", size=f"{X / 2} {Y / 2} {t / 2}", contype="0", conaffinity="0", rgba="0.8 0.65 0.4 1")
        if extra_mass > 0:
            ex = ET.SubElement(pl, "body", name="extra", pos=f"{extra_xy[0]} {extra_xy[1]} {t / 2 + 0.01}")
            ET.SubElement(ex, "inertial", pos="0 0 0", mass=str(extra_mass), diaginertia="1e-3 1e-3 1e-3")
        self.feet = []
        for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
            ET.SubElement(pl, "geom", name=f"foot{i}", type="sphere", size="0.004", pos=f"{sx * (X / 2 - 0.004)} {sy * (Y / 2 - 0.004)} {-t / 2 + 0.004}",
                          friction=f"{mu} 0.005 0.0001", condim="3", solref="0.01 1", priority="1")
            self.feet.append((sx, sy))
        import pla_masses                                   # the follower's wrist camera: the one source (pla_masses.distal_point_masses)
        pla_masses.add_distal_point_masses(root)
        # payload as in loads.build_model
        for b in root.iter("body"):
            if b.get("name") == "gripper":
                pb = ET.SubElement(b, "body", name="payload", pos=TCP_IN_GRIPPER)
                ET.SubElement(pb, "inertial", pos="0 0 0", mass=str(max(payload, 1e-6)), diaginertia="1e-7 1e-7 1e-7")
        # spring tendon
        sp = loads.spring_for(ext)
        for bn, key in (("shoulder", "base_pt"), ("upper_arm", "arm_pt")):
            p = sp[key]; ET.SubElement(names[bn], "site", name=f"spr_{bn}", pos=f"{p[0]} {p[1]} {p[2]}", size="0.002")
        if spring:
            ten = root.find("tendon")
            if ten is None:
                ten = ET.SubElement(root, "tendon")
            sd = ET.SubElement(ten, "spatial", name="shoulder_spring", stiffness=str(sp["k"] * 1000.0), springlength=f"0 {sp['L0'] / 1000.0}", damping="0.0")
            ET.SubElement(sd, "site", site="spr_shoulder"); ET.SubElement(sd, "site", site="spr_upper_arm")
        # floor
        wb = root.find("worldbody")
        ET.SubElement(wb, "geom", name="floor", type="plane", size="3 3 0.1", friction=f"{mu} 0.005 0.0001", condim="3", priority="1")
        self.holds = list(holds)
        for a in root.iter("position"):
            if a.get("forcerange"):
                a.set("forcerange", f"-{servo_force} {servo_force}")
        self.m = m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        m.geom_contype[:] = 0; m.geom_conaffinity[:] = 0
        fl = m.geom("floor").id
        m.geom_contype[fl] = 1; m.geom_conaffinity[fl] = 1
        self.foot_ids = [m.geom(f"foot{i}").id for i in range(4)]
        for g in self.foot_ids:
            m.geom_contype[g] = 1; m.geom_conaffinity[g] = 1
        self.d = mujoco.MjData(m)
        self.jn = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex")
        self.qadr = [int(m.joint(j).qposadr[0]) for j in self.jn]; self.dof = [int(m.joint(j).dofadr[0]) for j in self.jn]
        self.grip = m.body("gripper").id; self.site = m.site("gripperframe").id
        self.mu, self.t, self.px = mu, t, px

    def reset(self, q4):
        d, m = self.d, self.m
        mujoco.mj_resetData(m, d)
        d.qpos[self.qadr] = q4
        d.ctrl[:4] = q4
        mujoco.mj_forward(m, d)
        self.p0 = d.qpos[:3].copy()

    def contact_loads(self):
        fn = np.zeros(4); ft = np.zeros(4); f6 = np.zeros(6)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            for k, g in enumerate(self.foot_ids):
                if c.geom1 == g or c.geom2 == g:
                    mujoco.mj_contactForce(self.m, self.d, i, f6); fn[k] += f6[0]; ft[k] += np.hypot(f6[1], f6[2])
        return fn, ft

    K_Z, K_XY, C_XY, C_Z = 5.0e4, 5.0e4, 300.0, 200.0       # fastener stiffness (N/m): screw / clamp pad; lateral damping

    def apply_holds(self):
        """Unilateral hold-downs as explicit forces on the plate body: pull-down only when the point rises above its anchor (saturating at the pull capacity:
        pull-out), lateral spring-damper saturating at the shear (or pad friction) capacity: slip.  Returns (tension, shear) per hold."""
        d = self.d; pb = self.m.body("plate").id; out = np.zeros((len(self.holds), 2))
        R = d.xmat[pb].reshape(3, 3)
        for i, h in enumerate(self.holds):
            if "a0" not in h:
                h["a0"] = d.xpos[pb] + R @ np.array([h["x"], h["y"], self.t / 2])
            loc = np.array([h["x"], h["y"], self.t / 2]); p = d.xpos[pb] + R @ loc
            res = np.zeros(6); mujoco.mj_objectVelocity(self.m, d, mujoco.mjtObj.mjOBJ_BODY, pb, res, 0)
            v = res[3:] + np.cross(res[:3], p - d.xpos[pb])
            pre = h.get("preload", 0.0)
            fz = min(max(pre + self.K_Z * (p[2] - h["a0"][2]) + self.C_Z * max(v[2], 0.0), 0.0), h["cap_pull"]) if p[2] >= h["a0"][2] else pre
            flat = -self.K_XY * (p[:2] - h["a0"][:2]) - self.C_XY * v[:2]
            n = np.linalg.norm(flat); cap = h["cap_lat"]
            if n > cap:
                flat *= cap / n; h["a0"][:2] = p[:2] + flat / self.K_XY          # slip: the anchor follows (spring at the cap)
            F = np.array([flat[0], flat[1], -fz])
            d.xfrc_applied[pb, :3] += F; d.xfrc_applied[pb, 3:] += np.cross(p - d.xipos[pb], F)
            out[i] = fz, np.linalg.norm(flat)
        return out

    def run(self, steps, ctrl_fn=None, force_fn=None, log_every=5, servo_on=True):
        """ctrl_fn(i) -> q4 target (+ velocity feed-forward applied here); force_fn(i) -> world force on the TCP.  Returns the log dict."""
        d, m = self.d, self.m
        log = dict(t=[], fn=[], ft=[], hold=[], disp=[], lift=[])
        for i in range(steps):
            if ctrl_fn is not None:
                q, qd = ctrl_fn(i); d.ctrl[:4] = q + KV_OVER_KP * qd
            d.xfrc_applied[:] = 0
            if force_fn is not None:
                F = force_fn(i)
                p = d.site_xpos[self.site]; d.xfrc_applied[self.grip, :3] = F; d.xfrc_applied[self.grip, 3:] = np.cross(p - d.xipos[self.grip], F)
            hl = self.apply_holds()
            mujoco.mj_step(m, d)
            if i % log_every == 0:
                fn, ft = self.contact_loads(); log["t"].append(d.time); log["fn"].append(fn); log["ft"].append(ft); log["hold"].append(hl)
                log["disp"].append(d.qpos[:2] - self.p0[:2]); log["lift"].append((d.geom_xpos[self.foot_ids][:, 2].max() - 0.004) * 1e3)
        for k in log:
            log[k] = np.array(log[k])
        return log

    def power_off(self):
        self.m.actuator_gainprm[:, 0] = 0; self.m.actuator_biasprm[:, :] = 0
