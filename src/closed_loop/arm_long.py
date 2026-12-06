"""The long SO-101 follower (upper arm +140 mm, forearm +150 mm: src/robot/arms/so101_long.urdf, 254 / 285 mm links) for the closed-loop
pick simulation: forward kinematics of the TCP and the wrist camera, an IK, and a model of how the real arm misses its commands.

Frames (metres): R = robot base (URDF base_link, z up from the table). gripper_link: the jaw closes along its x axis (the moving jaw
pivots about y at x = +20 mm, so it sits on +x; the fixed jaw is on -x), the pads extend along y, the fingers point along -z. The TCP
(gripper_frame_link) sits 98 mm down -z, between the pads. Wrist camera: T_R_cam = T_R_gripper(q) @ T_gripper_cam, OpenCV axes
(calib/wrist_hand_eye_long.json: Jack's long-arm fit of 2026-12-03, cb-407).

Joints q (radians, 5): shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll; the URDF's zero and signs (kin.py). The real
arm's calibration mapping is not needed: the simulation commands and perturbs joints in this model's own space.
"""
import json
import os
import sys

import numpy as np
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(REPO, "src", "robot", "arms"))
import kin  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]


class LongArm:
    def __init__(self, urdf=None, hand_eye=None):
        self.arm = kin.Arm(urdf or os.path.join(REPO, "src", "robot", "arms", "so101_long.urdf"))
        he = hand_eye or os.path.join(REPO, "calib", "wrist_hand_eye_long.json")
        self.T_gc = np.array(json.load(open(he))["T_gripper_cam"], float)
        self.T_g_tcp = self.arm.joints["gripper_frame_joint"]["T"]
        self.lo = np.array([kin.LIMITS[j][0] for j in JOINTS])
        self.hi = np.array([kin.LIMITS[j][1] for j in JOINTS])

    def T_gripper(self, q):
        return self.arm.fk(dict(zip(JOINTS, q)), upto="wrist_roll")

    def T_tcp(self, q):
        return self.T_gripper(q) @ self.T_g_tcp

    def T_cam(self, q, T_gc=None):
        return self.T_gripper(q) @ (self.T_gc if T_gc is None else T_gc)

    def tilt_deg(self, q):
        """Angle of the finger axis (gripper -z) from straight down."""
        a = -self.T_gripper(q)[:3, 2]
        return float(np.degrees(np.arccos(np.clip(-a[2], -1, 1))))

    def ik(self, p, q0, roll=None, w_tilt=0.3):
        """Joints that put the TCP at p (R, metres) with the fingers as close to vertical as the arm allows; wrist_roll fixed to `roll`
        (default: keep q0's). Least squares over pan, lift, elbow, wrist_flex within the joint limits: position in mm (weight 1),
        tilt in degrees (weight w_tilt). Returns (q, position error mm, tilt deg)."""
        q0 = np.asarray(q0, float)
        r = q0[4] if roll is None else roll

        def f(x):
            q = np.r_[x, r]
            T = self.T_gripper(q)
            tcp = (T @ self.T_g_tcp)[:3, 3]
            a = -T[:3, 2]
            return np.r_[(tcp - p) * 1000.0, w_tilt * np.degrees(np.arccos(np.clip(-a[2], -1, 1)))]

        pan = np.clip(-np.arctan2(p[1], p[0]), self.lo[0], self.hi[0])          # pan +90 deg turns the arm from +x to -y
        seeds = [np.clip(q0[:4], self.lo[:4] + 1e-6, self.hi[:4] - 1e-6)]
        seeds += [np.r_[pan, np.radians(s_)] for s_ in ((10, 30, 50), (30, 10, 50), (-10, 60, 40), (20, 50, 20), (40, 40, 10))]
        best = None
        for x0 in seeds:                    # the warm start first; the cold seeds only if it did not reach the point
            sol = least_squares(f, x0, bounds=(self.lo[:4], self.hi[:4]), xtol=1e-10, ftol=1e-10)
            if best is None or sol.cost < best.cost:
                best = sol
            if np.linalg.norm(best.fun[:3]) < 0.05:
                break
        q = np.r_[best.x, r]
        return q, float(np.linalg.norm(self.T_tcp(q)[:3, 3] - p) * 1000.0), self.tilt_deg(q)

    def jacobian(self, q, eps=1e-5):
        """d(TCP position)/dq, 3 x 5, metres per radian."""
        p0 = self.T_tcp(q)[:3, 3]
        J = np.zeros((3, 5))
        for j in range(5):
            e = np.zeros(5)
            e[j] = eps
            J[:, j] = (self.T_tcp(q + e)[:3, 3] - p0) / eps
        return J


class ArmError:
    """How the real long arm misses a command (all in joint space, radians), drawn once per episode:
      bias      a fixed offset per joint (what the joint-residual fit leaves: calibration, horn play under a steady load);
      sag       the gravity sag that the controller's compensation (Jack's sag_gain_rad_per_nm) gets wrong by a random factor:
                (gain_true - gain_nominal) * torque(q), torque from a lumped load at the TCP; it changes with the pose, so it is
                not a constant offset;
      backlash  half-play per joint on the joints whose load can reverse (pan, wrist_flex, wrist_roll); lift and elbow are held on
                one side by gravity (folded into bias). play_model "gap" (default): the gear gap as it is, a play operator: the
                output stays where it is until the motor has crossed the gap, then follows `play` behind (a small correction
                against the last motion is LOST, a long move ends `play` short). "jump" (the first benchmark's model): the output
                always sits `play` behind the last motion direction, so any reversal, however small, moved the output by
                2 x play the other way: right for long moves only, it made the TCP jump 3.5-7 mm on a 1 mm correction;
      noise     per command, plus the 4096-count encoder step (0.088 deg)."""

    SAG_NOM = np.array([0.0, 0.0227, 0.0325, 0.0582, 0.0])        # rad per N m (calib/ik_real_long.json, jack/long-arm-bringup)

    def __init__(self, rng, arm, bias_deg=0.5, sag_frac=0.3, play_deg=0.25, noise_deg=0.03, load_n=3.0, play_model="gap"):
        self.play_model = play_model
        self.q_gear = None
        self.arm = arm
        self.bias = np.radians(rng.normal(0, bias_deg, 5))
        self.sag_err = self.SAG_NOM * rng.normal(0, sag_frac, 5)
        self.play = np.radians(play_deg) * np.array([1, 0, 0, 1, 1.0])
        self.noise = np.radians(noise_deg)
        self.load = load_n
        self.rng = rng
        self.last_dir = np.zeros(5)
        self.q_prev = None

    def torque(self, q):
        """Gravity torque (N m) on each pitch joint from `load` N hanging at the TCP: load x horizontal lever, signed so that a positive
        sag lowers the TCP."""
        tcp = self.arm.T_tcp(q)[:3, 3]
        J = self.arm.jacobian(q)
        tau = np.zeros(5)
        for j, name in enumerate(JOINTS):
            if j in (1, 2, 3):
                Tj = self.arm.arm.fk(dict(zip(JOINTS, q)), upto=name)
                lever = np.linalg.norm((tcp - Tj[:3, 3])[:2])
                tau[j] = self.load * lever * (-np.sign(J[2, j]) or 1.0)
        return tau

    def true_q(self, q_cmd):
        q_cmd = np.asarray(q_cmd, float)
        if self.q_prev is not None:
            d = np.sign(np.round((q_cmd - self.q_prev) / 1e-5))
            self.last_dir = np.where(d != 0, d, self.last_dir)
        self.q_prev = q_cmd.copy()
        if self.play_model == "jump":
            lag = -self.play * self.last_dir
        else:
            if self.q_gear is None:
                self.q_gear = q_cmd.copy()
            self.q_gear = np.clip(self.q_gear, q_cmd - self.play, q_cmd + self.play)
            lag = self.q_gear - q_cmd
        q = q_cmd + self.bias + self.sag_err * self.torque(q_cmd) + lag + self.rng.normal(0, self.noise, 5)
        step = 2 * np.pi / 4096
        return np.round(q / step) * step
