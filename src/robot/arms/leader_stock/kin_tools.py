"""Kinematics of the stock and long SO-101 straight from their MJCF (dynamics-only meshes), no scene needed."""
from __future__ import annotations

import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402

sys.path.insert(0, str(common.ARM_DIR_MAIN))
import make_arm  # noqa: E402

ARM_RAISE = 0.0055
TICK_RAD = 2 * np.pi / 4096


class Arm:
    def __init__(self, name, upper_ext, fore_ext):
        out = Path(tempfile.gettempdir()) / "leader_stock_arms"
        xml, _ = make_arm.build(upper_ext, fore_ext, name, out, dynamics_only=True)
        self.name = name
        self.m = mujoco.MjModel.from_xml_path(str(xml))
        self.d = mujoco.MjData(self.m)
        self.site = self.m.site("gripperframe").id
        self.gb = self.m.body("gripper").id
        self.qa = [self.m.joint(n).qposadr[0] for n in common.ARM_JOINTS + ["gripper"]]
        self.lo = np.array([self.m.joint(n).range[0] for n in common.ARM_JOINTS])
        self.hi = np.array([self.m.joint(n).range[1] for n in common.ARM_JOINTS])
        mujoco.mj_forward(self.m, self.d)
        self.pan_xy = self.d.xpos[self.m.body("shoulder").id][:2].copy()      # pan axis in the arm's base frame (x forward)
        self.reach_stretched = None

    def fk(self, q5, full=False):
        for a, v in zip(self.qa[:5], q5):
            self.d.qpos[a] = v
        mujoco.mj_kinematics(self.m, self.d)
        p = self.d.site_xpos[self.site].copy()
        if full:
            return p, self.d.xmat[self.gb].reshape(3, 3).copy()
        return p

    def rel(self, q5):
        """TCP relative to the pan axis: (forward radial distance in the pan plane r, height z above the base plane, pan angle) in metres/rad."""
        p = self.fk(q5)
        return np.array([p[0] - self.pan_xy[0], p[1] - self.pan_xy[1], p[2]])

    def jac(self, q5):
        for a, v in zip(self.qa[:5], q5):
            self.d.qpos[a] = v
        mujoco.mj_forward(self.m, self.d)
        jp = np.zeros((3, self.m.nv)); jr = np.zeros((3, self.m.nv))
        mujoco.mj_jacSite(self.m, self.d, jp, jr, self.site)
        cols = [self.m.joint(n).dofadr[0] for n in common.ARM_JOINTS]
        return jp[:, cols]

    def tilt_deg(self, q5):
        p, R = self.fk(q5, full=True)
        a = -R[:, 2]
        return float(np.degrees(np.arccos(np.clip(-a[2], -1, 1))))

    def solve(self, target, max_tilt=14.0, seeds=None):
        """IK of the TCP to `target` (arm base frame) with the approach axis within `max_tilt` deg of vertical (small pull toward 0), wrist_roll 0. -> (q5, pos_err_m, tilt_deg)."""
        pan = -np.arctan2(target[1] - self.pan_xy[1], target[0] - self.pan_xy[0])      # +pan turns toward -y in the MJCF base frame
        best = None
        for s in (seeds or [(-0.3, 0.5, 0.9), (0.2, 0.9, 0.5), (0.5, 0.6, 0.3), (0.0, 0.0, 1.0), (0.8, 0.2, 0.6)]):
            def res(x):
                q = np.array([pan, x[0], x[1], x[2], 0.0])
                p, R = self.fk(q, full=True)
                a = -R[:, 2]
                tilt = np.arccos(np.clip(-a[2], -1, 1))
                return np.concatenate([(p - target) * 1000.0, [3000.0 * max(0.0, tilt - np.radians(max_tilt)), 2.0 * np.degrees(tilt)]])
            lo = np.array([max(self.lo[1], -1.0), self.lo[2], self.lo[3]]); hi = np.array([self.hi[1], self.hi[2], self.hi[3]])
            r = least_squares(res, np.clip(s, lo, hi), bounds=(lo, hi))
            if best is None or r.cost < best[0]:
                best = (r.cost, np.array([pan, *r.x, 0.0]))
        q = best[1]
        return q, float(np.linalg.norm(self.fk(q) - target)), self.tilt_deg(q)


def stock():
    return Arm("stock", 0, 0)


def long_arm():
    return Arm("long", 140, 150)
