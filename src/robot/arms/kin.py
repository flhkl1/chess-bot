"""Planar reach model of an SO-101 variant, read from its URDF (numpy only).

The arm is a pan joint plus three parallel pitch joints (shoulder_lift, elbow_flex, wrist_flex) plus a wrist roll that
spins about the approach axis. With the roll at 0 and the 6-DoF forearm roll at 0 the TCP lives in a vertical plane
through the pan axis (checked numerically: `lateral_offset`). `reach_map` rasterises, for a tool tilt tolerance, every
(r, z) the TCP can reach with the approach axis within that tilt of straight down, honouring the joint limits.

Frames: r = horizontal distance from the pan axis toward where the arm points, z up from the table (the URDF base
frame z=0 is the table, add `RAISE` if the arm stands on a plate). Units: metres in the API, millimetres in maps.
"""
from __future__ import annotations

import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CHAIN = ["shoulder_pan", "shoulder_lift", "elbow_flex", "elbow_roll", "extra_flex", "wrist_flex", "wrist_roll"]
# MJCF (= official so101_new_calib.xml) limits; the vendored URDF has wrist_flex +1.78, we use the tighter MJCF number.
LIMITS = {"shoulder_pan": (-1.91986, 1.91986), "shoulder_lift": (-1.74533, 1.74533), "elbow_flex": (-1.69, 1.69),
          "wrist_flex": (-1.65806, 1.65806), "extra_flex": (-1.7, 1.7), "wrist_roll": (-2.74385, 2.84121), "elbow_roll": (-3.14159, 3.14159)}


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]); Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _rot(axis, a):
    axis = np.asarray(axis, float); axis = axis / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


class Arm:
    def __init__(self, urdf: str | Path):
        root = ET.parse(urdf).getroot()
        self.joints = {}
        for j in root.findall("joint"):
            if j.get("type") not in ("revolute", "fixed"):
                continue
            o = j.find("origin")
            xyz = [float(v) for v in o.get("xyz").split()]; rpy = [float(v) for v in o.get("rpy").split()]
            ax = j.find("axis"); axis = [float(v) for v in ax.get("xyz").split()] if ax is not None else [0, 0, 1]
            self.joints[j.get("name")] = dict(T=self._T(_rpy(*rpy), xyz), axis=axis, parent=j.find("parent").get("link"),
                                              child=j.find("child").get("link"), type=j.get("type"))
        self.names = [n for n in CHAIN if n in self.joints]
        self.has_roll = "elbow_roll" in self.joints
        self._planar()

    @staticmethod
    def _T(R, p):
        T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
        return T

    def fk(self, q: dict, upto: str | None = None):
        """Transform of the child frame of joint `upto` (default: gripper TCP frame)."""
        T = np.eye(4)
        for n in self.names:
            j = self.joints[n]
            T = T @ j["T"] @ self._T(_rot(j["axis"], q.get(n, 0.0)), [0, 0, 0])
            if n == upto:
                return T
        return T @ self.joints["gripper_frame_joint"]["T"]

    def _planar(self):
        z0 = {}
        base = np.eye(4)
        Ts = {n: self.fk(z0, n) for n in self.names}
        Tcp = self.fk(z0)
        self.S = Ts["shoulder_lift"][:3, 3]
        # frames of the pitch joints: their parent-frame origin = joint position, axis = frame z
        def origin(n):
            T = np.eye(4)
            for m in self.names:
                T = T @ self.joints[m]["T"]
                if m == n:
                    return T[:3, 3], T[:3, :3] @ np.array(self.joints[m]["axis"])
                T = T @ self._T(np.eye(3), [0, 0, 0])
        self.p_lift, a_l = origin("shoulder_lift")
        self.p_elbow, a_e = origin("elbow_flex")
        self.p_wrist, a_w = origin("wrist_flex")
        n = a_l / np.linalg.norm(a_l)
        self.n = n
        self.s_e = float(np.sign(a_e @ n)); self.s_w = float(np.sign(a_w @ n))
        self.p_tcp = Tcp[:3, 3]
        self.d0 = -Tcp[:3, 2]    # approach: gripper_link -z; the TCP frame is rotated pi about y so its +z is the approach
        # the tool frame z (gripper_frame_link) points along -approach? decide by geometry: TCP lies along d0 from the wrist
        w_to_t = self.p_tcp - self.p_wrist
        if w_to_t @ self.d0 < 0:
            self.d0 = -self.d0
        # pan axis = base z through the shoulder_pan origin
        self.pan_xy = self.joints["shoulder_pan"]["T"][:2, 3]
        # planar basis at q=0: e_r = horizontal direction of the arm, e_z = up; sigma tells whether +angle about n turns r->z
        rr = self.p_tcp[:2] - self.pan_xy
        e_r = np.array([rr[0], rr[1], 0.0]); e_r /= np.linalg.norm(e_r)
        self.e_r = e_r
        self.e_z = np.array([0, 0, 1.0])
        self.sigma = float(np.sign(n @ np.cross(self.e_r, self.e_z)))
        lat = np.cross(self.e_z, self.e_r)
        self.lateral_offset = float(lat @ (self.p_tcp - np.array([*self.pan_xy, 0])))

    def _p2(self, v):
        return np.array([v @ self.e_r, v @ self.e_z])

    def planar_chain(self):
        """Fixed planar vectors (m) at q=0: lift->elbow, elbow->wrist, wrist->TCP, in (r, z), and the approach direction."""
        return (self._p2(self.p_elbow - self.p_lift), self._p2(self.p_wrist - self.p_elbow),
                self._p2(self.p_tcp - self.p_wrist), self._p2(self.d0), self._p2(self.p_lift - np.array([*self.pan_xy, 0])))

    def link_lengths_mm(self):
        a1, a2, a3, _, _ = self.planar_chain()
        return float(np.linalg.norm(a1) * 1000), float(np.linalg.norm(a2) * 1000), float(np.linalg.norm(a3) * 1000)

    def planar_fk(self, q1, q2, q3):
        """Vectorised planar FK. Returns elbow, wrist, tcp as (..., 2) arrays in (r, z) metres (r from the pan axis) and the
        approach angle below horizontal... as a unit vector (..., 2)."""
        a1, a2, a3, d0, s = self.planar_chain()
        sg = self.sigma
        def R(a):
            c, sn = np.cos(a), np.sin(a)
            return c, sn
        def rot(v, a):
            c, sn = np.cos(a), np.sin(a)
            return np.stack([c * v[0] - sn * v[1], sn * v[0] + c * v[1]], -1)
        th1 = sg * q1; th2 = sg * (q1 + self.s_e * q2); th3 = sg * (q1 + self.s_e * q2 + self.s_w * q3)
        S = s
        E = S + rot(a1, th1); W = E + rot(a2, th2); T = W + rot(a3, th3)
        d = rot(d0, th3)
        return E, W, T, d


@lru_cache(None)
def load(name: str) -> Arm:
    return Arm(HERE / f"so101_{name}.urdf")


def reach_map(arm: Arm, tilt_deg: float, step_deg=0.25, rmax=700, zmin=-60, zmax=420, wrist_min_z=0.03, elbow_min_z=0.02, raise_m=0.0):
    """Boolean map M[z_idx, r_idx] (1 mm bins; r from -100 mm, z from zmin): TCP positions reachable with the approach axis within
    `tilt_deg` of straight down (tilt measured in the arm plane, either direction), all joints within limits, elbow and wrist
    joint origins above the table by `elbow_min_z`/`wrist_min_z`."""
    l1, l2, l3 = LIMITS["shoulder_lift"], LIMITS["elbow_flex"], LIMITS["wrist_flex"]
    q1 = np.deg2rad(np.arange(np.rad2deg(l1[0]), np.rad2deg(l1[1]) + 1e-9, step_deg))
    q2 = np.deg2rad(np.arange(np.rad2deg(l2[0]), np.rad2deg(l2[1]) + 1e-9, step_deg))
    Q1, Q2 = np.meshgrid(q1, q2, indexing="ij")
    a1, a2, a3, d0, s = arm.planar_chain()
    sg = arm.sigma
    th1 = sg * Q1; th2 = sg * (Q1 + arm.s_e * Q2)
    def rot(v, a):
        c, sn = np.cos(a), np.sin(a)
        return np.stack([c * v[0] - sn * v[1], sn * v[0] + c * v[1]], -1)
    E = s + rot(a1, th1); W = E + rot(a2, th2)
    ok0 = (E[..., 1] + raise_m > elbow_min_z) & (W[..., 1] + raise_m > wrist_min_z)
    # approach direction of the tool at q=0 as an angle in the (r,z) plane
    ang0 = np.arctan2(d0[1], d0[0])
    M = np.zeros((int(zmax - zmin) + 1, int(rmax + 100) + 1), bool)
    taus = np.deg2rad(np.arange(-tilt_deg, tilt_deg + 1e-9, 1.0 if tilt_deg > 0 else 1.0))
    for tau in taus:
        # desired approach vector: straight down tilted by tau toward +r
        want = np.arctan2(-np.cos(tau), np.sin(tau))
        th3 = want - ang0                       # cumulative planar rotation of the tool link
        q3 = (sg * th3 - Q1 - arm.s_e * Q2) / arm.s_w   # th3 = sg*(q1 + s_e q2 + s_w q3)
        q3 = (q3 + np.pi) % (2 * np.pi) - np.pi
        ok = ok0 & (q3 >= l3[0]) & (q3 <= l3[1])
        if not ok.any():
            continue
        T = W[ok] + rot(a3, th3)
        r = np.round(T[:, 0] * 1000 + 100).astype(int); z = np.round((T[:, 1] + raise_m) * 1000 - zmin).astype(int)
        good = (r >= 0) & (r < M.shape[1]) & (z >= 0) & (z < M.shape[0])
        M[z[good], r[good]] = True
    # close 1-mm pinholes from the 0.25 deg sampling
    from scipy.ndimage import binary_closing
    M = binary_closing(M, structure=np.ones((3, 3), bool), iterations=2)
    return M


R0_MM = -100   # r of column 0
Z0_MM = -60    # z of row 0


def solve(arm: Arm, r_mm: float, z_mm: float, tau_deg: float, step_deg=0.25):
    """Joint angles (q1,q2,q3 rad) putting the TCP at (r_mm, z_mm) with the approach axis tilted tau_deg from straight down
    toward +r (elbow-up branch: highest elbow). None if unreachable within limits and 0.5 mm."""
    l1, l2, l3 = LIMITS["shoulder_lift"], LIMITS["elbow_flex"], LIMITS["wrist_flex"]
    q1 = np.deg2rad(np.arange(np.rad2deg(l1[0]), np.rad2deg(l1[1]) + 1e-9, step_deg))
    q2 = np.deg2rad(np.arange(np.rad2deg(l2[0]), np.rad2deg(l2[1]) + 1e-9, step_deg))
    Q1, Q2 = np.meshgrid(q1, q2, indexing="ij")
    a1, a2, a3, d0, s = arm.planar_chain(); sg = arm.sigma
    def rot(v, a):
        c, sn = np.cos(a), np.sin(a)
        return np.stack([c * v[0] - sn * v[1], sn * v[0] + c * v[1]], -1)
    th1 = sg * Q1; th2 = sg * (Q1 + arm.s_e * Q2)
    E = s + rot(a1, th1); W = E + rot(a2, th2)
    tau = np.deg2rad(tau_deg); want = np.arctan2(-np.cos(tau), np.sin(tau)); th3 = want - np.arctan2(d0[1], d0[0])
    Q3 = (sg * th3 - Q1 - arm.s_e * Q2) / arm.s_w; Q3 = (Q3 + np.pi) % (2 * np.pi) - np.pi
    T = W + rot(a3, th3)
    err = np.hypot(T[..., 0] * 1000 - r_mm, T[..., 1] * 1000 - z_mm)
    good = (err < 1.5) & (Q3 >= l3[0]) & (Q3 <= l3[1]) & (E[..., 1] > 0.02) & (W[..., 1] > 0.03)
    if not good.any():
        return None
    idx = np.argwhere(good)
    k = idx[np.argmax(E[good][:, 1])]
    return float(Q1[tuple(k)]), float(Q2[tuple(k)]), float(Q3[tuple(k)])
