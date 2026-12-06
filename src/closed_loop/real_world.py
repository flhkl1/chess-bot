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
        self.base_B = inv(self.T_RB)[:3, 3].copy()          # the arm's base axis in the board frame (the reach of a square)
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
        self.last_cmd = None
        self.tilt_yaw = None            # the gripper orientation every jog keeps (scene frame: tilt deg, jaw heading rad)
        self.last_plan_end = None       # the joints the last jog COMMANDED at its end (the servos' goals minus the sag feed-forward)
        self.last_settle = None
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
    def start(self, keep_orientation=False):
        """Call when the planner has put the arm over the piece (or the square): the loop may not wander far from here."""
        self.anchor = [self.tcp_B(raw=True)[:3, 3].copy(), self.tcp_B()[:3, 3].copy()]   # the runner's TCP and the grasp point: either
        # may be the one the runner's hover put over the piece
        self.last_cmd = None                        # the runner moved the arm: the next step is measured from where it stands
        if not keep_orientation:
            self.tilt_yaw = None                    # ... and the orientation to keep is the one its move ended in
            self.last_plan_end = None

    def _jog(self, p_B, heading_from_q):
        """Move the grasp point to p_B (B): the runner's TCP goes to p_B minus the offset along the (kept) jaw axis."""
        tw, ses = self.ses.twin, self.ses
        q = self.q_plan()
        p_in = np.asarray(p_B, float).copy()
        R_B = (inv(self.T_RB) @ self.T_R_tcp(q[:5]))[:3, :3]
        p_B = np.asarray(p_B, float) - R_B @ self.T_off()[:3, 3]
        p_real = (self.T_RB @ np.r_[p_B, 1.0])[:3]
        # Keep ONE orientation for the whole pick: the one the arm had at the first jog, or the one reorient() chose. Reading it from
        # the measured joints at every jog (as this did) made each step adopt the previous step's error: first real pick, the wrist
        # flex reached its stop on the way down, the tilt went 3 -> 24 deg in nine steps and, the jaw axis not being tangential, one
        # pad ended 14 mm lower than the other and touched the board.
        if self.tilt_yaw is None:
            self.tilt_yaw = tuple(float(v) for v in tw.kin.tilt_yaw_deg(q[:5]))
        tilt, yaw = self.tilt_yaw
        plan = tw.plan_tcp_jog(q, ses.to_scene(p_real), tilt, yaw, self.speed)
        if not getattr(plan, "ok", True):
            raise LoopAbort(f"jog not reachable at tilt {tilt:.0f} deg: {getattr(plan, 'why', '')}")
        floor_real = (self.T_RB @ np.r_[p_B[:2], self.floor, 1.0])[2]
        try:
            ses.execute(plan, floor=min(floor_real, p_real[2] - 0.001), lock=q[5])
        except Exception as e:
            if self.last_plan_end is None or "rejected, nothing was moved" not in str(e):
                raise
            self.log(f"  the plan from the last command was refused ({str(e)[:120]}): once more from the measured joints")
            self.last_plan_end = None
            return self._jog(p_in, heading_from_q)
        self.last_plan_end = np.asarray(plan.traj[-1], float).copy()

    def q_plan(self, tol_deg=3.3):
        """The joints the next plan starts from: the END OF THE LAST COMMAND while the arm stands within 3 deg of it (the runner accepts
        a start 3.4 deg from the arm), else the measured joints.
        Why (third real pick, 2026-12-05): under gravity this arm rests a standing error short of its goal (shoulder 1.2 deg, elbow
        3 deg at table level, on top of the runner's sag feed-forward). A plan that starts from the MEASURED joints sets the goals back
        to where the arm stands: the holding torque goes and the arm sinks and draws back toward the base, then creeps out again as
        the error builds up. Seen at the rig as 'moves, stops, corrects, extends slowly, snaps back'."""
        q = np.asarray(self.ses.q_now(), float)
        e = self.last_plan_end
        if e is not None:
            d = e[:5] - q[:5]
            if np.abs(d).max() < np.radians(tol_deg):
                q = np.r_[e[:5], q[5]]
            elif np.abs(d).max() < np.radians(8.0):
                # Farther than the runner takes, but still the same pose: start as near the last command as the runner allows, not
                # from the measured joints. At a long reach the command and the encoders differ by the sag feed-forward alone
                # (shoulder 3.4 deg at e3, 3.7 at h2, the servo within 0.2 deg of its goal); starting from the measured joints
                # applied the feed-forward a second time: the goal jumped 3.2-3.4 deg and the gripper 4-7 mm in 0.1 s, right
                # after the grasp (h2) and right after the release (e3), 2026-12-06. Clipped, the jump is the excess only (0.1-0.5 deg).
                lim = np.radians(tol_deg - 0.1)
                q = np.r_[q[:5] + np.clip(d, -lim, lim), q[5]]
        return q

    def jaw_here(self, deg, seconds=1.0):
        """Open or close the jaw where the arm stands, WITHOUT moving the arm's goals. The runner's set_jaw_here re-sends the arm
        joints 'as measured': that drops the sag feed-forward (shoulder 1.4 deg here) and the standing error, and the arm falls
        8-10 mm down and toward the base at the very moment the jaw closes (three real picks closed on nothing that way; the user
        saw 'it was just right, then it snapped back to a wrong place'). Here the arm joints keep the goal of the last command
        (or, after a move of the runner's own, the measured joints WITH the feed-forward, as the first tick of any plan sends)."""
        ses = self.ses
        if ses.driver is None or str(getattr(ses, "mode", "")) == "dry-run":
            return None
        q = np.asarray(ses.q_now(), float)
        arm = self.q_plan(8.0)          # no plan to validate here: the goals stay where the last command left them (without the spring the
        comp = getattr(getattr(ses, "replayer", None), "comp", None)        # shoulder alone stands 2.3 deg under its goal)
        goal, n = np.radians(deg), max(2, int(seconds * 30))
        for k in range(1, n + 1):
            cmd = arm.copy()
            cmd[5] = q[5] + (goal - q[5]) * k / n
            send = np.asarray(cmd if comp is None else comp(cmd), float).copy()
            send[5] = cmd[5]
            ses.driver.send_q(send)
            time.sleep(seconds / n)
        time.sleep(0.3)
        q1 = np.asarray(ses.q_now(), float)
        ses.event("jaw_here", from_deg=round(float(np.degrees(q[5])), 1), to_deg=deg)
        return {"deg_cmd": deg, "deg_read": round(float(np.degrees(q1[5])), 2), "arm_moved_deg": np.degrees(q1[:5] - q[:5]).round(2).tolist(),
                "goal_minus_meas_deg": np.degrees(arm[:5] - q[:5]).round(2).tolist(), "q": np.round(q1, 5).tolist()}

    def wait_still(self, t_max=1.5, eps=0.0003, win=0.15):
        """Wait until the arm stands still by its own encoders (the TCP moved under eps over the last win seconds), at least the
        settle time and at most t_max: the frame must show where the arm is, and a fixed pause is too long for a small step and
        too short after a long descent."""
        t0, hist = time.time(), []
        while True:
            t = time.time() - t0
            p = self.tcp_B(raw=True)[:3, 3].copy()
            old = [h for h in hist if h[0] <= t - win]
            hist.append((t, p))
            if (t >= self.settle and old and np.linalg.norm(p - old[-1][1]) < eps) or t >= t_max:
                break
            time.sleep(0.03)
        self.last_settle = (round(t, 2), round(float(np.linalg.norm(p - hist[0][1])) * 1000, 2))

    def hold_upright(self, xy, z_lo, z_hi, wrist_max_deg=88.0, margin_deg=4.0):
        """Keep the jaw heading the runner's hover arrived with and hold the gripper VERTICAL for the whole pick: with the approach
        axis vertical the jaw axis is level at any heading, so no turn is needed (the turn to a tangential jaw cost 17 s of the third
        real pick). Where the arm cannot stay vertical down to z_lo over xy (B), falls back to reorient(). True when it turned."""
        from ik_chess import arm as ARM
        tw, ses = self.ses.twin, self.ses
        q0 = np.asarray(ses.q_now(), float)
        t0, y0 = (float(v) for v in tw.kin.tilt_yaw_deg(q0[:5]))
        lo, hi = ARM.LO + np.radians(margin_deg), ARM.HI - np.radians(margin_deg)
        hi[3], lo[3] = min(hi[3], np.radians(wrist_max_deg)), max(lo[3], -np.radians(wrist_max_deg))
        qa, ea, ta, ha = tw.kin.solve(self.scene_of(xy, z_hi), y0, 0.0, q0[:5], iters=80)
        qb, eb, tb, hb = tw.kin.solve(self.scene_of(xy, z_lo), y0, 0.0, qa, iters=80)
        ok = (max(ea, eb) < 6e-4 and max(ta, tb) < 1.0 and max(abs(ha), abs(hb)) < 0.035
              and not ((qa < lo).any() or (qa > hi).any() or (qb < lo).any() or (qb > hi).any()))
        if not ok:
            self.reorient(xy, z_lo, z_hi, wrist_max_deg, margin_deg, step_deg=20.0)
            return True
        self.tilt_yaw = (0.0, y0)
        rec = {"tag": "upright", "t": round(time.time(), 3), "tilt_deg": 0.0, "yaw_deg": round(float(np.degrees(y0)), 1), "tilt_now_deg": round(t0, 1),
               "wrist_flex_deg_at": [round(float(np.degrees(qa[3])), 1), round(float(np.degrees(qb[3])), 1)], "q": np.round(q0, 5).tolist()}
        self.record(rec)
        self.log(f"  gripper held vertical at the hover's heading ({rec['yaw_deg']:.0f} deg; tilt now {t0:+.1f}); wrist flex "
                 f"{rec['wrist_flex_deg_at'][0]:.0f} deg at the hover, {rec['wrist_flex_deg_at'][1]:.0f} at the grasp")
        return False

    def scene_of(self, xy, z):
        return self.ses.to_scene((self.T_RB @ np.r_[np.asarray(xy, float), float(z), 1.0])[:3])

    def level_err(self, q5):
        """How far the jaw axis is from parallel to the board (rad, signed) at joints q5."""
        return float(np.arcsin(np.clip((np.linalg.inv(self.T_RB) @ self.T_R_tcp(q5))[2, 0], -1, 1)))

    def reorient(self, xy, z_lo, z_hi, wrist_max_deg=88.0, margin_deg=4.0, step_deg=8.0):
        """Turn the gripper, where it stands, to the orientation of the grasp and keep it for the rest of the pick.
        Jaw axis TANGENTIAL (perpendicular to the arm's vertical plane): only then are the two pads at the same height when the
        gripper is not vertical, and near the board this arm cannot hold it vertical (the wrist flex reaches its stop: e5, 26 mm up,
        24 deg). Approach tilt: the one nearest vertical that the arm reaches at BOTH z_lo and z_hi over xy (B) with the wrist flex
        under wrist_max_deg, every other joint margin_deg inside its range and the wrist roll inside the cable's window.
        The turn is made in steps of step_deg with the TCP held, so nothing swings."""
        from ik_chess import arm as ARM
        tw, ses = self.ses.twin, self.ses
        q0 = np.asarray(ses.q_now(), float)
        lo, hi = ARM.LO + np.radians(margin_deg), ARM.HI - np.radians(margin_deg)
        hi[3] = min(hi[3], np.radians(wrist_max_deg))
        lo[3] = max(lo[3], -np.radians(wrist_max_deg))
        rw = float(getattr(ses.cfg, "table_roll_window_deg", 0.0) or 0.0)
        if rw > 0:
            lo[4], hi[4] = max(lo[4], -np.radians(rw - 3)), min(hi[4], np.radians(rw - 3))
        p_hi, p_lo = self.scene_of(xy, z_hi), self.scene_of(xy, z_lo)
        rad = p_lo[:2] - np.asarray(tw.kin.pan_xy, float)[:2]
        phi = float(np.arctan2(rad[1], rad[0]))
        best = None
        for tilt in sorted(np.arange(-44.0, 44.1, 4.0), key=abs):
            for yaw in (phi + np.pi / 2, phi - np.pi / 2):
                qa, ea, ta, ha = tw.kin.solve(p_hi, yaw, tilt, q0[:5], iters=80)
                qb, eb, tb, hb = tw.kin.solve(p_lo, yaw, tilt, qa, iters=80)
                if max(ea, eb) > 6e-4 or max(ta, tb) > 1.0 or max(abs(ha), abs(hb)) > 0.035:
                    continue
                if (qa < lo).any() or (qa > hi).any() or (qb < lo).any() or (qb > hi).any():
                    continue
                turn = abs(qa[4] - q0[4])
                if best is None or turn < best[0]:
                    best = (turn, float(tilt), float(yaw), qa, qb)
            if best is not None:
                break
        if best is None:
            raise LoopAbort("no orientation with level jaws reaches the grasp height here")
        _, tilt, yaw, qa, qb = best
        t0, y0 = tw.kin.tilt_yaw_deg(q0[:5])
        dy = (yaw - y0 + np.pi) % (2 * np.pi) - np.pi
        n = int(max(1, np.ceil(abs(np.degrees(dy)) / step_deg), np.ceil(abs(tilt - t0) / step_deg)))
        p_keep = ses.to_scene(np.asarray(tw.tcp_of(q0[:5]), float))
        floor_real = (self.T_RB @ np.r_[np.asarray(xy, float), self.floor, 1.0])[2]
        for k in range(1, n + 1):
            q = np.asarray(ses.q_now(), float)
            plan = tw.plan_tcp_jog(q, p_keep, t0 + (tilt - t0) * k / n, y0 + dy * k / n, self.speed)
            if not getattr(plan, "ok", True):
                raise LoopAbort(f"the turn to the grasp orientation is not reachable (step {k} of {n})")
            ses.execute(plan, floor=floor_real, lock=q[5])
        self.tilt_yaw = (tilt, yaw)
        self.first_after_offset, self.last_cmd = True, None        # the grasp point swung with the jaw axis (up to two offsets for a
        self.step_extra = 2.0 * self.g_off                         # half turn), on top of the corrections made so far: second real run, 33.7 mm against 31
        q = np.asarray(ses.q_now(), float)
        t1, y1 = tw.kin.tilt_yaw_deg(q[:5])
        rec = {"tag": "reorient", "t": round(time.time(), 3), "tilt_deg": tilt, "yaw_deg": round(float(np.degrees(yaw)), 1), "steps": n,
               "from": [round(float(t0), 1), round(float(np.degrees(y0)), 1)], "reached": [round(float(t1), 1), round(float(np.degrees(y1)), 1)],
               "level_deg": round(float(np.degrees(self.level_err(q[:5]))), 2),
               "wrist_flex_deg_at": [round(float(np.degrees(qa[3])), 1), round(float(np.degrees(qb[3])), 1)],
               "roll_deg_at": [round(float(np.degrees(qa[4])), 1), round(float(np.degrees(qb[4])), 1)], "q": np.round(q, 5).tolist()}
        self.record(rec)
        self.log(f"  grasp orientation: tilt {tilt:+.0f} deg, jaw axis tangential ({n} steps); reached tilt {t1:+.1f}, jaws {abs(rec['level_deg']):.1f} deg "
                 f"from level; wrist flex {rec['wrist_flex_deg_at'][0]:.0f} deg at the hover, {rec['wrist_flex_deg_at'][1]:.0f} at the grasp")
        self.wait_still()
        return rec

    def carry(self, xy, z, seg=0.2):
        """A short carry with the piece in the jaw: straight up to z, then straight over xy (B, the grasp point), in the orientation
        of the grasp (the runner's own hover would turn the gripper back and forth and plans from the ready pose). For neighbouring
        squares: at most 100 mm."""
        T = self.tcp_B()
        d = np.asarray(xy, float) - T[:2, 3]
        if np.linalg.norm(d) > 0.10:
            raise LoopAbort(f"carry of {np.linalg.norm(d) * 1000:.0f} mm is over 100 mm")
        if T[2, 3] < z - 0.002:
            self._jog(np.r_[T[:2, 3], z], True)
        n = int(max(1, np.ceil(np.linalg.norm(d) / seg)))
        for k in range(1, n + 1):
            self._jog(np.r_[T[:2, 3] + d * k / n, z], True)
        self.wait_still()
        self.record({"tag": "carry", "t": round(time.time(), 3), "to_mm": (np.asarray(xy, float) * 1000).round(1).tolist(), "z_mm": round(z * 1000, 1),
                     "q": np.round(np.asarray(self.ses.q_now(), float), 5).tolist()})
        self.start(keep_orientation=True)
        self.first_after_offset = True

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
        # the step is how far the COMMAND moves. The real arm stands 4-5 mm short of its command (first real pick: a 40 mm jog
        # ended 4.5 mm short by its own encoders), and the loop's corrections add up on top of that: measured from where the arm
        # stands, a 7 mm correction read as 17.6 mm and stopped the run. The first move after the runner's own is still measured
        # from where the arm stands.
        ref = T[:2, 3] if self.last_cmd is None else self.last_cmd[:2]
        lat = np.linalg.norm(p[:2] - ref)
        lim = self.max_step + (self.g_off if self.first_after_offset else 0.0) + self.step_extra
        if lat > lim:
            raise LoopAbort(f"step {lat * 1000:.1f} mm sideways (max {lim * 1000:.0f})")
        self.first_after_offset, self.step_extra = False, 0.0
        self.last_cmd = p.copy()
        # finish every move with the same short approach in the jaw frame (-u, -v, from above), so the play sits on one flank
        # (gentle: from the fixed pad's side instead, so the pad never stands closer to the piece than its target on the way)
        d = T[:3, :3] @ G_FROM_TCP @ np.array([1.0 if self.gentle_on else -1.0, -1.0, 0.0]) * (self.approach / np.sqrt(2))
        pre = p - d + np.array([0.0, 0.0, self.approach])
        if self.approach > 0:
            self._jog(pre, True)
        self._jog(p, True)
        self.wait_still()                          # still arm: the frame must show where the arm is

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
        self.last_frame = f"loop_{self.n:03d}_{tag}.jpg"
        if self.out_dir:
            os.makedirs(self.out_dir, exist_ok=True)
            cv2.imwrite(os.path.join(self.out_dir, self.last_frame), img)
        return img

    def record(self, rec):
        """One line per event in OUT/looks.jsonl, written at once (a run that dies keeps everything up to there)."""
        if self.out_dir:
            os.makedirs(self.out_dir, exist_ok=True)
            with open(os.path.join(self.out_dir, "looks.jsonl"), "a") as f:
                f.write(json.dumps(rec, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x)) + "\n")

    def on_look(self, rec, img, bp, T_raw, ctrl):
        rec["q"] = np.round(np.asarray(self.ses.q_now(), float), 5).tolist()
        # everything needed to redo this look offline: the frame's name, the time, the command and where FK puts the arm, every
        # corner the model fired on (half-size px, with its score), the labelled ones, and every piece detection of the frame
        rec.setdefault("frame", getattr(self, "last_frame", None))
        rec["t"] = round(time.time(), 3)
        rec["cmd_mm"] = None if self.last_cmd is None else (self.last_cmd * 1000).round(2).tolist()
        rec["grasp_point_fk_mm"] = (self.tcp_B()[:3, 3] * 1000).round(2).tolist()
        rec["tcp_fk_mm"] = (self.tcp_B(raw=True)[:3, 3] * 1000).round(2).tolist()
        rec["g_off_mm"] = round(self.g_off * 1000, 2)
        rec["cmd_xy_mm"], rec["cmd_dz_mm"] = (np.asarray(ctrl.cmd_xy, float) * 1000).round(2).tolist(), round(float(ctrl.cmd_dz) * 1000, 2)
        rec["piece_est_mm"] = (np.asarray(ctrl.piece_est, float) * 1000).round(2).tolist()
        if bp.get("det") is not None:
            rec["corners_det"] = np.asarray(bp["det"], float).round(2).tolist()
        if bp.get("ok") and bp.get("X") is not None and bp.get("pts") is not None:
            rec["corners_X"], rec["corners_px"] = np.asarray(bp["X"], float).round(2).tolist(), np.asarray(bp["pts"], float).round(2).tolist()
        if self.last_settle is not None:
            rec["settle_s"], rec["settle_drift_mm"] = self.last_settle
        rec["q"] = np.round(np.asarray(self.ses.q_now(), float), 5).tolist()
        if self.last_plan_end is not None:
            rec["q_cmd"] = np.round(self.last_plan_end, 5).tolist()
        for k in ("pred_err_mm", "pred_err_deg", "gap", "colours", "colour_squares", "parity"):
            if bp.get(k) is not None:
                rec[k] = round(float(bp[k]), 3)
        ld = getattr(ctrl.per, "last_det", None)
        if ctrl.last_read is not None and ld is not None:
            rec["pieces"] = {"cls": list(ld["cls"]), "conf": np.asarray(ld["conf"], float).round(3).tolist(),
                             "kp_px": np.asarray(ld["kp"], float).round(1).tolist(), "xy_mm": (np.asarray(ld["xy"], float) * 1000).round(2).tolist()}
        self.record(rec)
        if self.out_dir and T_raw is not None and np.isfinite(bp["T"]).all():
            from perceive import project
            v = img.copy()
            for p in np.asarray(bp.get("pts", np.zeros((0, 2))), float).reshape(-1, 2) * 2:
                cv2.circle(v, (int(p[0]), int(p[1])), 5, (0, 220, 0), 2, cv2.LINE_AA)
            (tx, ty), = project(bp["T"], self.K, ctrl.last_T_tcp[:3, 3][None])[0]
            cv2.drawMarker(v, (int(tx), int(ty)), (0, 0, 255), cv2.MARKER_CROSS, 28, 3, cv2.LINE_AA)
            if not ctrl.held:
                (px, py), = project(bp["T"], self.K, np.r_[ctrl.piece_est, ctrl.last_T_tcp[2, 3]][None])[0]
                cv2.circle(v, (int(px), int(py)), 14, (0, 230, 255), 3, cv2.LINE_AA)
            cv2.imwrite(os.path.join(self.out_dir, (rec.get("frame") or f"loop_{self.n:03d}_{rec['tag']}.jpg")[:-4] + "_ann.jpg"), v)
