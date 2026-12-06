"""The long-arm runner as a world for controller.WristServo: the closed loop on the real robot.

Written against the runner on jack/long-arm-bringup (ik_chess/real, read only; nothing there is edited). It uses only:
  session.q_now()                      measured joints (6: arm + gripper)
  session.cam_pose(q5)                 T_real<-wrist camera from forward kinematics and the hand-eye mount: the PRIOR only
  session.twin.tcp_of(q5)              the TCP (site `gripperframe`, between the pads) in the real frame
  session.twin.kin.fk(q5) -> (p, R)    scene-frame TCP and gripper-body rotation (jaw closing axis local -X, approach local -Z,
                                       moving pad toward +X: the same axes as the URDF gripper_link the simulation uses)
  session.to_scene(p) / twin.from_scene(p)    real <-> board-tilted scene frame
  session.twin.plan_tcp_jog(q, xyz_scene, tilt, yaw, speed)   a short straight Cartesian move (IK-checked)
  session.execute(plan, floor=, lock=)        the runner's own safety layer, timing and streaming
  session.rig["wrist"].latest()        an undistorted RGB frame; K = session.wrist_K or the camera's undistort.newK
  session.mount                        T_gripper<-camera (the hand-eye)

The controller's "TCP" is the GRASP POINT once set_grasp_offset(off) is called: the runner's TCP (site gripperframe) lies ON the
fixed pad's inner face (checked on the model: x = -7.9 mm in the gripper frame, the fixed jaw from there outward), so the loop must
bring the point `off` = piece radius + stand-off toward the moving jaw over the piece axis, as the runner's own planner does
(Motion.tcp_from_center); aiming the TCP itself at the piece would put the fixed jaw on the crown. The runner's hover puts the TCP
over the square, so the first move after the offset is set may be `off` longer than max_step_mm.

Safety, on top of the runner's: every move_tcp is refused if it would put the TCP more than max_total_mm from where the loop
started (the planner's hover over the piece), more than max_step_mm from where the TCP is now, or below the board top + floor_mm;
a refusal raises LoopAbort and the caller falls back to its open-loop grasp. Moves finish with the same short Cartesian approach
(approach_mm in the jaw frame) so the gear play always sits on the same flank (the simulation's anti-backlash, here in Cartesian
form because the runner plans Cartesian jogs, not joint targets).

Never run this against the real arm without a person at the robot (power switch in reach). run_real.py goes through its stages
(dry, check, then pick with --execute --i-am-at-the-robot), as the team's other real-arm tools do.
"""
import json
import os
import time

import cv2
import numpy as np

from controller import G_FROM_TCP
from perceive import inv


class LoopAbort(RuntimeError):
    pass


def board_frame_real(board_model_path):
    """T_real<-B from board_model_long.json (the four outer corners in the real robot frame, mm; tilted boards included): a rigid fit
    of the corners at (+-4, +-4) squares, z = 0, to the measured ones. Unlike the simulation no turn is applied: the runner's real
    frame is the frame the board model is written in. -> (T_RB, square m, rms of the fit m)."""
    d = json.load(open(board_model_path))
    s = d["square_mm"] / 1000.0
    keys = ["a1", "h1", "h8", "a8"]
    Bc = {"a1": (-4, -4), "h1": (4, -4), "h8": (4, 4), "a8": (-4, 4)}
    X = np.array([[*Bc[k], 0.0] for k in keys]) * s
    Y = np.array([d["corners_mm"][k] for k in keys], float) / 1000.0
    mx, my = X.mean(0), Y.mean(0)
    U, _, Vt = np.linalg.svd((X - mx).T @ (Y - my))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, my - R @ mx
    rms = float(np.sqrt(np.mean(np.sum(((R @ X.T).T + T[:3, 3] - Y) ** 2, 1))))
    return T, s, rms


class RealWorld:
    def __init__(self, session, board_model_path, out_dir=None, max_step_mm=8.0, max_total_mm=15.0, floor_mm=4.0, approach_mm=1.5,
                 settle_s=0.4, speed=0.15, log=print):
        self.ses, self.out_dir, self.log = session, out_dir, log
        self.T_RB, self.s, fit = board_frame_real(board_model_path)
        if fit > 0.003:
            raise ValueError(f"board model corners do not fit a square board ({fit * 1000:.1f} mm rms)")
        self.max_step, self.max_total, self.floor = max_step_mm / 1000, max_total_mm / 1000, floor_mm / 1000
        self.approach, self.settle, self.speed = approach_mm / 1000, settle_s, speed
        cam = session.rig.get("wrist")
        if cam is None or session.mount is None:
            raise ValueError("the closed loop needs the wrist camera and its hand-eye mount")
        self.cam = cam
        K = session.wrist_K if session.wrist_K is not None else getattr(getattr(cam, "undistort", None), "newK", None)
        if K is None:
            raise ValueError("no wrist intrinsics (session.wrist_K or the camera's undistort.newK)")
        self.K = np.asarray(K, float)
        self.anchor = None
        self.n = 0
        self.g_off, self.first_after_offset, self.step_extra = 0.0, False, 0.0
        self.gentle_on = False

    # ---------------------------------------------------------------- geometry
    def T_R_tcp(self, q5):
        """TCP pose in the real frame with the controller's TCP axes (R_tcp @ G_FROM_TCP = gripper body axes)."""
        tw = self.ses.twin
        p, Rg = tw.kin.fk(np.asarray(q5, float)[:5])[:2]
        L = tw.L
        if L.scene_tilt:
            Rg = np.asarray(L.scene_tilt, float).reshape(3, 3).T @ Rg
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = Rg @ G_FROM_TCP, tw.tcp_of(q5)
        return T

    def T_off(self):
        T = np.eye(4)
        T[0, 3] = -self.g_off                       # toward the moving jaw (TCP x = -gripper x)
        return T

    def set_grasp_offset(self, off):
        self.g_off = float(off)
        self.first_after_offset = True

    @property
    def T_cam_tcp(self):
        """The grasp point in the camera frame: constant (camera and jaws ride on the same gripper body); evaluated at the current joints."""
        q5 = np.asarray(self.ses.q_now(), float)[:5]
        return inv(self.ses.cam_pose(q5)) @ self.T_R_tcp(q5) @ self.T_off()

    def cam_prior(self):
        return inv(self.T_RB) @ self.ses.cam_pose(np.asarray(self.ses.q_now(), float)[:5])

    def use_jaw_mesh(self, npz):
        """Switch on the camera-to-jaw correction read off the jaw's own outline in the wrist frames (controller.jaw_cal_step,
        jaw_cal.py): npz = `python jaw_cal.py export SO101_XML OUT.npz` (the fixed gripper body in gripper_link, metres, and the TCP
        site). EXPERIMENTAL on the arm: checked on simulated frames and, without ground truth, on 29 real hand-eye frames."""
        from jaw_cal import JawMesh
        m = JawMesh.load(npz)
        if m.T_g_tcp is None:
            raise ValueError("the jaw mesh file has no T_g_tcp (export it with jaw_cal.py export)")
        self.jaw_mesh, self._T_tcp_g = m, inv(np.asarray(m.T_g_tcp, float))

    @property
    def T_cam_gripper(self):
        """gripper_link in the camera frame as calibrated (hand-eye and kinematics)."""
        q5 = np.asarray(self.ses.q_now(), float)[:5]
        return inv(self.ses.cam_pose(q5)) @ self.T_R_tcp(q5) @ self._T_tcp_g

    def R_tcp_nominal(self):
        return (inv(self.T_RB) @ self.T_R_tcp(np.asarray(self.ses.q_now(), float)[:5]))[:3, :3]

    def tcp_B(self, raw=False):
        """The grasp point (raw: the runner's TCP) in B from forward kinematics."""
        T = inv(self.T_RB) @ self.T_R_tcp(np.asarray(self.ses.q_now(), float)[:5])
        return T if raw else T @ self.T_off()

    # ---------------------------------------------------------------- motion
    def start(self):
        """Call when the planner has put the arm over the piece (or the square): the loop may not wander far from here."""
        self.anchor = [self.tcp_B(raw=True)[:3, 3].copy(), self.tcp_B()[:3, 3].copy()]   # the runner's TCP and the grasp point: either
        # may be the one the runner's hover put over the piece

    def _jog(self, p_B, heading_from_q):
        """Move the grasp point to p_B (B): the runner's TCP goes to p_B minus the offset along the (kept) jaw axis."""
        tw, ses = self.ses.twin, self.ses
        q = np.asarray(ses.q_now(), float)
        R_B = (inv(self.T_RB) @ self.T_R_tcp(q[:5]))[:3, :3]
        p_B = np.asarray(p_B, float) - R_B @ self.T_off()[:3, 3]
        p_real = (self.T_RB @ np.r_[p_B, 1.0])[:3]
        tilt, yaw = tw.kin.tilt_yaw_deg(q[:5])        # keep the planner's tilt and jaw heading: the loop only translates the TCP
        plan = tw.plan_tcp_jog(q, ses.to_scene(p_real), tilt, yaw, self.speed)
        floor_real = (self.T_RB @ np.r_[p_B[:2], self.floor, 1.0])[2]
        ses.execute(plan, floor=min(floor_real, p_real[2] - 0.001), lock=q[5])

    def move_tcp(self, xy, z):
        if self.anchor is None:
            self.start()
        p = np.r_[np.asarray(xy, float), float(z)]
        if p[2] < self.floor:
            raise LoopAbort(f"target {p[2] * 1000:.1f} mm above the board is under the {self.floor * 1000:.0f} mm floor")
        dd = min(np.linalg.norm(p[:2] - an[:2]) for an in self.anchor)
        if dd > self.max_total:
            raise LoopAbort(f"target {dd * 1000:.1f} mm sideways from the start (max {self.max_total * 1000:.0f})")
        T = self.tcp_B()
        lat = np.linalg.norm(p[:2] - T[:2, 3])
        lim = self.max_step + (self.g_off if self.first_after_offset else 0.0) + self.step_extra
        if lat > lim:
            raise LoopAbort(f"step {lat * 1000:.1f} mm sideways (max {lim * 1000:.0f})")
        self.first_after_offset, self.step_extra = False, 0.0
        # finish every move with the same short approach in the jaw frame (-u, -v, from above), so the play sits on one flank
        # (gentle: from the fixed pad's side instead, so the pad never stands closer to the piece than its target on the way)
        d = T[:3, :3] @ G_FROM_TCP @ np.array([1.0 if self.gentle_on else -1.0, -1.0, 0.0]) * (self.approach / np.sqrt(2))
        pre = p - d + np.array([0.0, 0.0, self.approach])
        if self.approach > 0:
            self._jog(pre, True)
        self._jog(p, True)
        time.sleep(self.settle)                    # still arm: the frame must show where the arm is

    def gentle(self, on):
        """The controller is bringing the fixed pad next to the piece (WristServo.step_in): the approach that ends every move would
        first put the pad about 1 mm NEARER the piece than the target (it comes from the moving jaw's side); while this is on it comes
        from the fixed pad's side."""
        self.gentle_on = bool(on)

    def expect_offset(self, d, back=False):
        """The controller is about to move the grasp point by d (B, m) on purpose (a look from a point toward the board centre when
        the view over an edge square holds too few board corners): allow that one step and, going out, targets near the shifted
        point (coming back, back=True, the start's own limit applies again)."""
        d = np.r_[np.asarray(d, float)[:2], 0.0]
        if np.linalg.norm(d) > 0.05:
            raise LoopAbort(f"declared offset {np.linalg.norm(d) * 1000:.0f} mm is over 50 mm")
        if self.anchor is None:
            self.start()
        if not back:
            self.anchor = self.anchor[:2] + [an + d for an in self.anchor[:2]]
        self.step_extra = float(np.linalg.norm(d))

    def no_measurement(self, why):
        """The controller found no board pose where it needs one (before the plunge, before the release): stop the loop."""
        raise LoopAbort(why)

    def lift_clear(self, z):
        """Straight up to z above the board where the TCP is (after a refusal, before the runner parks the arm): no lateral limit."""
        T = self.tcp_B()
        if T[2, 3] < z:
            self._jog(np.r_[T[:2, 3], z], True)

    # ---------------------------------------------------------------- camera
    def frame(self, tag):
        for _ in range(2):                          # a fresh frame: the arm has just settled
            self.cam.latest()
            time.sleep(0.05)
        img = cv2.cvtColor(self.cam.latest(), cv2.COLOR_RGB2BGR)
        self.n += 1
        if self.out_dir:
            os.makedirs(self.out_dir, exist_ok=True)
            cv2.imwrite(os.path.join(self.out_dir, f"loop_{self.n:03d}_{tag}.jpg"), img)
        return img

    def on_look(self, rec, img, bp, T_raw, ctrl):
        rec["q"] = np.round(np.asarray(self.ses.q_now(), float), 5).tolist()
        if self.out_dir and T_raw is not None and np.isfinite(bp["T"]).all():
            from perceive import project
            v = img.copy()
            for p in bp["pts"] * 2:
                cv2.circle(v, (int(p[0]), int(p[1])), 5, (0, 220, 0), 2, cv2.LINE_AA)
            (tx, ty), = project(bp["T"], self.K, ctrl.last_T_tcp[:3, 3][None])[0]
            cv2.drawMarker(v, (int(tx), int(ty)), (0, 0, 255), cv2.MARKER_CROSS, 28, 3, cv2.LINE_AA)
            if not ctrl.held:
                (px, py), = project(bp["T"], self.K, np.r_[ctrl.piece_est, ctrl.last_T_tcp[2, 3]][None])[0]
                cv2.circle(v, (int(px), int(py)), 14, (0, 230, 255), 3, cv2.LINE_AA)
            cv2.imwrite(os.path.join(self.out_dir, f"loop_{self.n:03d}_{rec['tag']}_ann.jpg"), v)
