"""Closed-loop pick and place on the long SO-101, in simulation: Blender renders the wrist camera, the real models measure, and a model
of the long arm's errors moves the camera where the real arm would.

  python sim_pick.py --out OUT --episodes 30 [--conditions open,hover,loop] --corner_ckpt C.pt --pose_weights P.pt --blender CMD...

Per episode: a random position (render_web's scene: web meshes, random board look, lights, clutter; pieces displaced as on a real
board), the target piece moved up to --offset squares further off its square, the real board placement of Jack's long rig
(calib/board_model_long.json: squares 27.25 mm, 290-530 mm from the base), a destination square. Every condition runs on the same
scene with the same arm errors (paired):
  open   the arm goes where FK says, from the prior (the overhead camera's estimate of the piece: truth + noise) and the board model;
  hover  one wrist look at hover (92 mm): the piece is measured and the TCP moved over it, then a blind descent; same for the place;
  loop   the staged loop: hover latch (piece position averaged over the high frames), descent steps each measuring the TCP against the
         board and correcting xy and height (gain 0.8, dead band 0.5 mm, corrections added to the command), converge at a pre-grasp
         height 12 mm above the grasp height, then a straight plunge; the place runs the same loop with the square centre as target.
What the controller knows: the nominal long-arm model, the board model with an error, the hand-eye with an error, the camera intrinsics,
the square size. What it never sees: the arm's true joints. Truth logged per episode: the piece axis in the gripper frame at the moment
of closing (u: closing axis, + toward the moving jaw; v: along the pads), the place error, frames used, perception failures.
The jaw and the pieces (--physics 1, default): a MuJoCo contact world (grasp_world.JawWorld) holds the real gripper (fixed and moving
jaw, their convex collision parts), every piece of the scene (convex frustums from its rendered profile) and the board; the gripper
follows the arm's TRUE TCP through a stiff weld, so a jaw landing on a crown is stopped by it, the push grasp, the lift, the carry and
the release are physical, and neighbours can be hit. Blender renders the gripper meshes and the pieces where the physics has them.
The arm aims the GRASP POINT (Jack's planner: the TCP lies on the fixed pad's face, 9 mm + the piece radius from the piece axis).
Truth per episode: the alignment at closing (u, v of the piece axis from the grasp point, gripper axes), whether the piece really
left the board in the jaws (and stayed upright), the neighbours' displacement, the place error and whether the piece stands.
--physics 0 keeps the old geometric rule (fixed-pad / moving-jaw strike, pad miss) and the pasted 2D jaw.
"""
import argparse
import json
import os
import random
import subprocess
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from arm_long import ArmError, LongArm  # noqa: E402
from perceive import Perception, inv, project  # noqa: E402
from controller import LoopConfig, RobotState, WristServo  # noqa: E402
from grasp_world import JawShape, JawWorld, tilt_deg  # noqa: E402

FRAC = {"P": 0.6, "N": 0.45, "B": 0.55, "R": 0.6, "Q": 0.6, "K": 0.75}   # grasp height / piece height
GRIP_RGBA = {"wrist_roll_follower": (0.86, 0.85, 0.82, 1), "moving_jaw": (0.92, 0.50, 0.25, 1), "sts3215": (0.07, 0.07, 0.07, 1)}
STANDOFF, MOVE_SIDE, PAD_HALF = 0.009, 0.017, 0.007
G_FROM_TCP = np.diag([-1.0, 1.0, -1.0])     # gripper_frame_link is gripper_link turned 180 deg about y: R_gripper = R_tcp @ G_FROM_TCP
PIECE_IN_TCP = np.diag([1.0, -1.0, -1.0])   # a held piece stands along -z of the TCP frame (the TCP z axis points down the fingers)


def rot(rv):
    return cv2.Rodrigues(np.asarray(rv, float).reshape(3, 1))[0]


def board_frame(path):
    d = json.load(open(path))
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
    # The board model's robot frame has the board straight ahead along +y (centre at x 14, y 409 mm); the URDF base faces +x at pan 0
    # (pan +90 deg turns it to -y). Turn the board into the URDF frame (+y -> +x), as the arm sees it straight ahead.
    Rz = np.eye(4)
    Rz[:2, :2] = [[0, 1], [-1, 0]]
    return Rz @ T, s


def fen_pieces(fen):
    out = []
    for i, row in enumerate(fen.split()[0].split("/")):
        r, f = 7 - i, 0
        for ch in row:
            if ch.isdigit():
                f += int(ch)
            else:
                out.append((f, r, ch))
                f += 1
    return out


class Scene:
    def __init__(self, cmd, port, log):
        self.log = log
        self.p = subprocess.Popen(cmd, stdout=open(log, "w"), stderr=subprocess.STDOUT)
        t0 = time.time()
        while "LOOP_SCENE_READY" not in open(log).read():
            if self.p.poll() is not None or time.time() - t0 > 600:
                raise RuntimeError("blender did not start: " + open(log).read()[-2000:])
            time.sleep(1)
        from multiprocessing.connection import Client
        self.c = Client(("127.0.0.1", port), authkey=b"loop")

    def call(self, **req):
        # plain Python types only: the controller's numpy 2 pickles do not load in Blender's numpy 1
        self.c.send(json.loads(json.dumps(req, default=lambda x: x.tolist() if hasattr(x, "tolist") else float(x))))
        r = self.c.recv()
        if not r.get("ok"):
            raise RuntimeError(f"scene {req.get('op')}: {r.get('why')}")
        return r

    def close(self):
        try:
            self.call(op="quit")
        except Exception:  # noqa: BLE001
            pass
        self.p.wait(timeout=30)


class Blind(RuntimeError):
    """The loop stopped because it could not see the board where it had to (as real_world.LoopAbort on the arm)."""


class Episode:
    """One scene, one set of arm errors; run() plays one condition on it."""

    def __init__(self, a, k, scene, arm, per, T_RB, s, K, jaws, fens, robot, shape=None):
        self.a, self.k, self.scene, self.arm, self.per, self.s, self.K = a, k, scene, arm, per, s, K
        self.shape = shape                 # JawShape (physics on): the jaws' outline, and the gripper meshes for the renderer
        self.world, self.world_on, self.g_off, self.roll = None, False, 0.0, 0.0
        self.gentle_on, self.ev = False, 0.0
        self.robot = robot               # what persists from move to move on one robot (--game): the learnt seat correction
        rng = np.random.default_rng(a.seed * 1000 + k)
        self.seed = int(rng.integers(1 << 30))
        self.T_RB = T_RB
        pcs = []
        while not pcs:
            fen = fens[int(rng.integers(len(fens)))]
            if a.bench:
                # benchmark: the piece type cycles P N B R Q K with the episode number, any square (edges included)
                want = "PNBRQK"[k % 6]
                pcs = [p for p in fen_pieces(fen) if p[2].upper() == want]
            else:
                pcs = [p for p in fen_pieces(fen) if 1 <= p[0] <= 6 and 1 <= p[1] <= 6] or fen_pieces(fen)
        self.fen = fen
        f, r, self.letter = pcs[int(rng.integers(len(pcs)))]
        occ = {(p[0], p[1]) for p in fen_pieces(fen)}
        empty = [(i, j) for i in range(8) for j in range(8) if (i, j) not in occ and abs(i - f) + abs(j - r) >= 2]
        self.dest = empty[int(rng.integers(len(empty)))]
        ang, rad = rng.uniform(0, 2 * np.pi), a.offset * np.sqrt(rng.uniform())
        self.out = os.path.join(a.out, f"ep{k:03d}")
        os.makedirs(os.path.join(self.out, "img"), exist_ok=True)
        self.jaw = jaws[int(rng.integers(len(jaws)))]
        # controller's knowledge: board model, hand-eye, the overhead prior
        e = rng.normal(0, 1, 6)
        self.T_RB_est = T_RB @ self._pert(np.r_[0, 0, np.radians(a.board_yaw_deg) * e[0]], np.r_[a.board_mm * e[1:3] / 1000, 0])
        self.T_gc_est = arm.T_gc @ self._pert(np.radians(a.he_deg) * rng.normal(0, 1, 3), a.he_mm / 1000 * rng.normal(0, 1, 3))
        self.prior_noise = a.prior_mm / 1000 * rng.normal(0, 1, 2)
        self.err_rng_seed = int(rng.integers(1 << 30))
        if a.game:
            # one robot for the whole game: the same board-model, hand-eye and joint errors in every episode
            rr = np.random.default_rng(a.seed * 1000 + 999)
            e = rr.normal(0, 1, 6)
            self.T_RB_est = T_RB @ self._pert(np.r_[0, 0, np.radians(a.board_yaw_deg) * e[0]], np.r_[a.board_mm * e[1:3] / 1000, 0])
            self.T_gc_est = arm.T_gc @ self._pert(np.radians(a.he_deg) * rr.normal(0, 1, 3), a.he_mm / 1000 * rr.normal(0, 1, 3))
            self.err_rng_seed = int(rr.integers(1 << 30))
        # the scene: built with the camera over the target's square
        q0 = self.arm.ik((self.T_RB @ np.r_[(f - 3.5) * s, (r - 3.5) * s, 0.092, 1])[:3], np.radians([0, 0, 30, 60, 0]))[0]
        T_B_cam = inv(T_RB) @ arm.T_cam(q0)
        gm = None
        if shape is not None:
            gm = [[f_, next((v for kk, v in GRIP_RGBA.items() if kk in os.path.basename(f_)), rgba)] for _, f_, _, rgba in shape.W.visuals]
        self.truth = scene.call(op="scene", idx=a.seed * 100000 + k, fen=fen, cam=self.cam(T_B_cam), out_dir=self.out, target=[f, r],
                                offset=[rad * np.cos(ang), rad * np.sin(ang)], hinge=bool(rng.uniform() < 0.5), samples=a.samples,
                                grip_meshes=gm)
        self.T_piece0 = np.array(self.truth["target_pose"])
        prof = self.truth["profile"]
        self.h_piece = prof["height"] * s
        self.z_g = FRAC[self.letter.upper()] * self.h_piece
        z_waist = self.z_g
        if getattr(a, "zg_rule", "frac") in ("low", "trust"):
            # Where the pads sit decides whether the piece tilts in the jaw. Physics alone (work/zg_study.py, zg_feat.py: 60 pieces
            # of all six types, nine heights, the controller's grasp with small aim errors): where the piece is wider in the pad's
            # LOWER part (the slope above the base) the tilt at the lift is 0.1 deg median, 0.3-0.8 p90; where it is as wide or
            # wider in the upper part (a collar, the crown's flare) 0.8-1.3 median, 2.2-3.7 p90. The per-type fractions put the
            # pads at 0.45-0.75 of the height: tilt 0.4 / 2.5 / 4.9 deg (median / p90 / max), over 2 deg in 18% of the grasps; at
            # 0.40 of the height but not under 12 mm: 0.1 / 0.5 / 4.4, 1%. (The lowest grasp was 11 mm before, too.)
            self.z_g = max(a.zg_frac * self.h_piece, a.zg_min_mm / 1000)
        zz, rr = np.array(prof["z"]) * s, np.array(prof["r"]) * s
        self._prof_m, z_low = (zz, rr), self.z_g
        self.grips = {"low": self.grip_at(z_low), "waist": self.grip_at(z_waist)}
        self.zg_rule = getattr(a, "zg_rule", "frac")
        self.use_grip("low")
        self.piece_xy = self.T_piece0[:2, 3] * s
        self.sq = (f, r)
        pcs = self.truth["pieces"]
        self.ti = next(i for i, p in enumerate(pcs) if p["target"])
        self.phys = [{"xy": (np.array(p["xy"]) * s).tolist(), "z": p["z"] * s, "prof_z": (np.array(p["profile"]["z"]) * s).tolist(),
                      "prof_r": (np.array(p["profile"]["r"]) * s).tolist(), "fallen": p["fallen"]} for p in pcs]
        # what the controller knows of the neighbours: the board state (the squares' pieces, the piece set's profiles) with the overhead
        # camera's position error
        # (ALL the standing pieces: the place needs the destination's neighbours as the pick needs the source's. Until 12-05 only
        # those within 10 cm of the SOURCE were given, and a place heading chosen for its view put a jaw on a pawn two ranks from
        # nowhere: moved 10.7 mm. The near ones keep their own generator, so the picks' plans are the earlier runs'.)
        on, on2 = np.random.default_rng(self.seed + 5), np.random.default_rng(self.seed + 8)
        near = [i != self.ti and not q["fallen"] and np.linalg.norm(np.array(q["xy"]) - self.piece_xy) < 0.10 for i, q in enumerate(self.phys)]
        self.others_est = [((np.array(q["xy"]) + a.prior_mm / 1000 * on.normal(0, 1, 2)).tolist(), q["prof_z"], q["prof_r"])
                           for i, q in enumerate(self.phys) if near[i]]
        self.others_est += [((np.array(q["xy"]) + a.prior_mm / 1000 * on2.normal(0, 1, 2)).tolist(), q["prof_z"], q["prof_r"])
                            for i, q in enumerate(self.phys) if not near[i] and i != self.ti and not q["fallen"]]
        self.others_idx = [i for i, q in enumerate(self.phys) if near[i]] + \
                          [i for i, q in enumerate(self.phys) if not near[i] and i != self.ti and not q["fallen"]]   # others_est's order

    def grip_at(self, z_g):
        """What a grasp at this height meets: the piece's radius there, the widest above it, the radius the fixed jaw meets first,
        and what the controller is told of the first and the last (the known piece set, 0.3 mm)."""
        zz, rr = self._prof_m
        r_g = float(rr[np.searchsorted(zz, z_g).clip(0, len(rr) - 1)])
        g = {"z_g": float(z_g), "r_g": r_g, "r_crown": float(rr[zz >= z_g].max()) if (zz >= z_g).any() else r_g}
        g["r_g_est"] = r_g + np.random.default_rng(self.seed + 6).normal(0, 0.0003)
        # the radius the fixed jaw meets first coming sideways at the grasp height: per jaw height band, the piece's widest radius there
        # plus how far the fixed jaw's face stands forward of the pad face in that band (0 over the pads, negative above them)
        r_pad = r_g
        if self.shape is not None:
            lo = np.r_[0.0, zz[:-1]]
            for (za, zb), fb in zip(self.shape.bands(), self.shape.fixed):
                sel = (zz >= z_g + za) & (lo <= z_g + zb)
                if fb is not None and sel.any():
                    r_pad = max(r_pad, float(rr[sel].max()) + min(float(fb[1]), 0.0))
        g["r_pad"] = r_pad
        g["r_pad_est"] = r_pad + np.random.default_rng(self.seed + 7).normal(0, 0.0003)
        return g

    def use_grip(self, which):
        g = self.grips[which]
        self.grip_now = "waist" if abs(g["z_g"] - self.grips["waist"]["z_g"]) < 1e-9 else which
        self.z_g, self.r_g, self.r_crown, self.r_pad = g["z_g"], g["r_g"], g["r_crown"], g["r_pad"]
        self.r_g_est, self.r_pad_est = g["r_g_est"], g["r_pad_est"]

    def on_height(self, alt):
        """The controller went over to the other grasp height (pick's alt)."""
        self.use_grip("waist")

    @staticmethod
    def _pert(rv, t):
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = rot(rv), t
        return T

    def cam(self, T_B_cam):
        """Blender camera (board units) from a metric camera pose in B."""
        R = T_B_cam[:3, :3].T
        C = T_B_cam[:3, 3] / self.s
        return [self.K.tolist(), R.tolist(), (-R @ C).tolist()]

    # ---------------------------------------------------------------- the world (truth)
    def move(self, q_cmd):
        q_cmd = np.asarray(q_cmd, float)
        if self.cond == "loop" and self.a.antibacklash > 0 and self.q_cmd is not None:
            # approach every joint from the same side (from below): a joint about to turn back first goes past its target by
            # antibacklash degrees, then forward to it, so the gear play always sits on the same flank and a small correction moves
            # the arm by what was asked (without this a reversal jumped the TCP by 2 x play: about 3.5 mm at the pan, 40 cm out)
            back = q_cmd < self.q_cmd - 1e-9
            if back.any() and not self.gentle_on:
                q_over = self.err.true_q(np.where(back, q_cmd - np.radians(self.a.antibacklash), q_cmd))
                if self.world is not None and self.world_on and self.a.phys_overshoot:
                    self.world.move(inv(self.T_RB) @ self.arm.T_tcp(q_over), speed=self.a.arm_speed)   # the arm really goes there
        self.q_true = self.err.true_q(q_cmd)
        self.q_cmd = q_cmd
        if self.world is not None:
            T = inv(self.T_RB) @ self.arm.T_tcp(self.q_true)
            if not self.world_on:
                self.world.reset(T, self.jaw_q_cmd)
                self.world_on = True
            else:
                self.world.move(T, speed=self.a.arm_speed)

    def T_B_tcp_true(self):
        """The TCP where it really is: the physics gripper (it gives when a jaw pushes on something) or the arm's true kinematics."""
        if self.world is not None and self.world_on:
            return self.world.tcp_actual()
        return inv(self.T_RB) @ self.arm.T_tcp(self.q_true)

    def T_B_cam_true(self):
        if self.world is not None and self.world_on:
            return self.world.gripper_T() @ self.arm.T_gc
        return inv(self.T_RB) @ self.arm.T_cam(self.q_true)

    def T_off(self):
        """The grasp point in the TCP frame: g_off toward the moving jaw (TCP x = -gripper x)."""
        T = np.eye(4)
        T[0, 3] = -self.g_off
        return T

    def T_B_G_true(self):
        return self.T_B_tcp_true() @ self.T_off()

    @property
    def truth_xy(self):
        """The target piece's base centre now (it moves when pushed, carried, released)."""
        if self.world is not None and self.world_on:
            return self.world.piece_T(self.ti)[:2, 3]
        return self._truth_xy

    @truth_xy.setter
    def truth_xy(self, v):
        self._truth_xy = np.asarray(v, float)

    # ---------------------------------------------------------------- the jaw (controller.WristServo's optional world calls)
    def set_grasp_offset(self, off):
        self.g_off = float(off)

    def set_roll(self, roll):
        self.roll = float(roll)

    @property
    def jaw_mesh(self):
        if self.shape is None or not self.a.jaw_cal:
            raise AttributeError("jaw_mesh")
        if getattr(self.shape, "mesh", None) is None:
            from jaw_cal import JawMesh
            self.shape.mesh = JawMesh.from_world(self.shape.W)
        return self.shape.mesh

    def no_measurement(self, why):
        """The controller has no board pose where it needs one. The real arm stops here (real_world.LoopAbort): so does this one."""
        if self.a.blind_stop:
            raise Blind(why)

    def gentle(self, on):
        """The fixed pad is about to stand next to the piece: no overshooting approach moves (they could run into it)."""
        self.gentle_on = bool(on)

    @property
    def jaw_shape(self):
        return self.shape

    def _heading(self, q):
        return (inv(self.T_RB_est) @ self.arm.T_gripper(q))[:2, 0]

    def headings(self, xy, z):
        q0 = self.q_cmd if self.q_cmd is not None else np.radians([0, 0, 30, 60, 0])
        out = []
        for r in np.radians(np.arange(-90, 91, 15)):
            p = self.T_RB_est @ np.r_[xy, max(z, 0.0) + 0.06, 1.0]
            q, perr, _ = self.arm.ik(p[:3], q0, roll=r)
            if perr < 2.0:
                h = self._heading(q)
                out.append((float(r), h / np.linalg.norm(h)))
        return out

    def cam_at(self, xy, z, roll):
        """The camera pose (B, the nominal model) with the TCP over xy, z above the board, at wrist roll `roll`."""
        q0 = self.q_cmd if self.q_cmd is not None else np.radians([0, 0, 30, 60, 0])
        q, _, _ = self.arm.ik((self.T_RB_est @ np.r_[xy, z, 1.0])[:3], q0, roll=roll)
        return inv(self.T_RB_est) @ self.arm.T_cam(q, self.T_gc_est)

    def heading_now(self, xy, z):
        q0 = self.q_cmd if self.q_cmd is not None else np.radians([0, 0, 30, 60, 0])
        q, _, _ = self.arm.ik((self.T_RB_est @ np.r_[xy, z + 0.06, 1.0])[:3], q0, roll=self.roll)
        h = self._heading(q)
        return h / np.linalg.norm(h)

    def jaw_open(self, gap, tag="released"):
        """tag "reopened": the opening between the two closes of close twice (not a release)."""
        self.jaw_gap_open = gap
        self.jaw_q_cmd = self.world.q_for_gap(gap) if self.world is not None else 0.0
        if self.world is not None and self.world_on:
            self.world.jaw_to(self.jaw_q_cmd, sec=0.5, hold=0.1)
            if self.jaw_closed:
                self.jaw_closed, self.ev_moves = False, 1 if tag == "released" else 0
                self.event(tag)

    def jaw_close(self, gap, again=False):
        """again: the second close of close twice: the try's alignment stays the first close's (pre_close), the event is closed2."""
        al = self.alignment_truth()
        if not again:
            self.pre_close.append(al)
        if self.world is None:
            return {"gap": gap + 0.003, "stalled": True}
        q = max(self.world.q_for_gap(gap), -0.17)
        qq = self.world.jaw_to(q, sec=0.6, hold=0.3)
        g = self.world.gap_of(qq) + self.jaw_rng.normal(0, 0.0002)          # the servo's position reading
        st = g > self.world.gap_of(q) + 0.0015
        self.closes.append({"gap_mm": round(g * 1000, 2), "stop_mm": round(self.world.gap_of(q) * 1000, 2), "stalled": bool(st),
                            "touch": self.world.touch(self.ti), "align": al, "again": bool(again)})
        self.jaw_closed, self.ev_moves = True, 2
        self.event("closed2" if again else "closed")
        return {"gap": g, "stalled": st, "stop": self.world.gap_of(q)}

    def jaw_reading(self):
        return self.world.gap() + self.jaw_rng.normal(0, 0.0002) if self.world is not None else 0.0

    def alignment_truth(self):
        """The piece axis at the grasp height from the grasp point, gripper axes (u toward the moving jaw, v along the pads)."""
        T = self.T_B_tcp_true()
        G = T @ self.T_off()
        if self.world is not None and self.world_on:
            P = self.world.piece_T(self.ti)
            p = (P @ np.r_[0, 0, self.z_g, 1.0])[:3]
        else:
            p = np.r_[self.piece_xy, self.z_g]
        eg = (T[:3, :3] @ G_FROM_TCP).T @ (p - G[:3, 3])
        return {"u_mm": float(eg[0] * 1000), "v_mm": float(eg[1] * 1000), "xy_mm": float(np.hypot(eg[0], eg[1]) * 1000),
                "dz_mm": float(-eg[2] * 1000), "tcp_h_mm": float(T[2, 3] * 1000)}

    def side_cam(self):
        """A fixed third-person camera for the figures (never seen by the controller): across the jaw, looking along the pads at the
        piece from about 35 degrees up, on the side with fewer pieces in the line of sight."""
        if self._side is None:
            G = self.world.gripper_T()
            y = G[:3, 1].copy()
            y[2] = 0.0
            y /= np.linalg.norm(y)
            P = np.r_[self.piece_xy, self.z_g]
            others = [np.array(q["xy"]) for i, q in enumerate(self.phys) if i != self.ti]
            def blocked(sg):
                d_ = [q - P[:2] for q in others]
                return sum(1 for e in d_ if np.dot(e, sg * y[:2]) > 0 and abs(y[0] * e[1] - y[1] * e[0]) < 0.035)
            sg = 1.0 if blocked(1.0) <= blocked(-1.0) else -1.0
            C = P + sg * y * 0.15 + np.array([0, 0, 0.11])
            L = P + np.array([0, 0, 0.012])
            z = (L - C) / np.linalg.norm(L - C)
            x = np.cross(z, [0, 0, 1.0])
            x /= np.linalg.norm(x)
            T = np.eye(4)
            T[:3, :3], T[:3, 3] = np.c_[x, np.cross(z, x), z], C
            W_, H_ = int(round(2 * self.K[0, 2])), int(round(2 * self.K[1, 2]))
            K = np.array([[1.5 * W_, 0, W_ / 2], [0, 1.5 * W_, H_ / 2], [0, 0, 1.0]])
            R = T[:3, :3].T
            self._side = [K.tolist(), R.tolist(), (-R @ (T[:3, 3] / self.s)).tolist()]
        return self._side

    def event(self, tag):
        """A wrist and a side frame of the grasp itself (open, close, lift, release) for the figures: --side_frames only."""
        if self.a.side_frames and self.world is not None and self.world_on:
            self.shoot(tag, event=True)

    def shoot(self, tag, event=False):
        T_B_cam = self.T_B_cam_true()
        held, grip, moved = None, None, None
        if self.world is not None:
            S = np.diag([1 / self.s] * 3 + [1.0])
            grip = [[k, (S @ Tw).tolist()] for k, (_, Tw, _) in enumerate(self.world.visual_poses())]
            moved = []
            for i in self.world.pieces:
                D = self.world.piece_T(i) @ inv(self.T0[i])          # rigid delta in B (perceive.inv is a RIGID inverse: never give it S)
                D[:3, 3] /= self.s
                moved.append([i, D.tolist()])
        elif self.held is not None:
            T = self.T_B_tcp_true() @ self.held_T
            sc = np.linalg.norm(self.T_piece0[:3, 0])
            M = np.eye(4)
            M[:3, :3] = T[:3, :3] * sc
            M[:3, 3] = T[:3, 3] / self.s
            held = M.tolist()
        if event:
            path = os.path.join(self.out, "img", f"{self.cond}_e{len(self.shots):02d}_{tag}.jpg")
        else:
            path = os.path.join(self.out, "img", f"{self.cond}_{len(self.frames):02d}_{tag}.jpg")
        self.scene.call(op="render", cam=self.cam(T_B_cam), out=path, held=held, samples=self.a.samples, grip=grip, moved=moved, ev=self.ev)
        if self.a.auto_exposure:
            # the wrist camera's auto exposure, highlights only: the scenes draw their light at random and render with a fixed
            # exposure, so some boards come out burnt white (40-70% of the frame at 255 in every channel), which a real camera
            # would not leave so. While more than ae_sat of the frame is burnt, one stop down and shoot again; the setting stays.
            for _ in range(4):
                burnt = float((cv2.imread(path).min(2) >= 250).mean())
                if burnt <= self.a.ae_sat:
                    break
                self.ev -= 1.0
                self.scene.call(op="render", cam=self.cam(T_B_cam), out=path, held=held, samples=self.a.samples, grip=grip, moved=moved, ev=self.ev)
        side = None
        if self.a.side_frames and self.world is not None and self.world_on:
            side = path.replace(".jpg", "_side.jpg")
            self.scene.call(op="render", cam=self.side_cam(), out=side, samples=self.a.samples, grip=grip, moved=moved, ev=self.ev)
            P = self.world.piece_T(self.ti)
            self.shots.append({"kind": "event" if event else "look", "tag": tag, "wrist": os.path.relpath(path, self.out),
                               "side": os.path.relpath(side, self.out), "gap_mm": round(self.world.gap() * 1000, 1),
                               "tcp_h_mm": round(self.T_B_tcp_true()[2, 3] * 1000, 1), "lift_mm": round((P[2, 3] - self.T0[self.ti][2, 3]) * 1000, 1),
                               "tilt_deg": round(tilt_deg(P), 1), **{k: round(v, 1) for k, v in self.alignment_truth().items()}})
        if event:
            return None
        img = cv2.imread(path)
        if self.world is None:
            jaw = cv2.resize(self.jaw, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_LINEAR).astype(np.float32)
            al = jaw[:, :, 3:4] / 255.0
            img = (img * (1 - al) + jaw[:, :, :3] * al).astype(np.uint8)
            cv2.imwrite(path, img)
        self.frames.append(path)
        return img

    # ---------------------------------------------------------------- the world as the controller sees it (controller.WristServo)
    def cmd_at(self, xy_B, z_B):
        """Joints that put the GRASP POINT at (xy, z) in B (the nominal model): the TCP goes g_off back along the jaw axis."""
        q0 = self.q_cmd if self.q_cmd is not None else np.radians([0, 0, 30, 60, 0])
        target = np.r_[xy_B, z_B]
        p = target.copy()
        for _ in range(3 if self.g_off else 1):
            q, perr, tilt = self.arm.ik((self.T_RB_est @ np.r_[p, 1.0])[:3], q0, roll=self.roll)
            R = (inv(self.T_RB_est) @ self.arm.T_tcp(q))[:3, :3]
            p = target - R @ self.T_off()[:3, 3]
        self.ik_err = max(self.ik_err, perr)
        return q

    def move_tcp(self, xy, z):
        self.move(self.cmd_at(xy, z))
        if self.ev_moves > 0:
            self.ev_moves -= 1
            self.event("lift" if self.jaw_closed else "away")

    def cam_prior(self):
        return inv(self.T_RB_est) @ self.arm.T_cam(self.q_cmd, self.T_gc_est)

    def frame(self, tag):
        img = self.shoot(tag)
        if self.a.a1_known and self.per.colour_sign is None and self._a1_tries < 4:
            # which colour a1 has is the operator's knowledge of the board (run_real.py --a1 dark|light), not something to measure:
            # read it here from the true pose and hand it to the perception as configured
            self._a1_tries += 1
            sc, n = self.per.square_colours(img, self.T_B_cam_true())
            if n >= 8 and abs(sc) >= 0.3:
                self.per.colour_sign = float(np.sign(sc))
        return img

    @property
    def T_cam_tcp(self):
        return inv(self.T_gc_est) @ self.arm.T_g_tcp @ self.T_off()

    @property
    def T_cam_gripper(self):
        """gripper_link in the camera frame as calibrated (jaw_cal corrects it from the jaw's outline in the frames)."""
        return inv(self.T_gc_est)

    def R_tcp_nominal(self):
        return (inv(self.T_RB_est) @ self.arm.T_tcp(self.q_cmd))[:3, :3]

    def on_look(self, rec, img, bp, T_raw, ctrl):
        """The truth next to what the controller measured (never read by the controller)."""
        T_true = self.T_B_cam_true()
        pred = np.array(rec["T_cam_pred"])
        rec.update(T_cam_true=T_true.round(6).tolist(), pred_err_mm=round(float(np.linalg.norm(pred[:3, 3] - T_true[:3, 3])) * 1000, 2))
        al = self.alignment_truth()
        rec["true_uv_mm"] = [round(al["u_mm"], 2), round(al["v_mm"], 2)]     # the piece from the grasp point now (gripper axes), truth
        if self.world is not None and self.world_on:
            rec["nb_mm"] = self.neighbour_truth()["moved_mm"]              # how far any neighbour has been pushed by now
            if self.world.watch:                                             # --touch_log: what has touched a neighbour since the last look
                pcs = self.truth["pieces"]
                nm = lambda i: f"{pcs[i]['t']}@{'abcdefgh'[pcs[i]['f']]}{pcs[i]['r'] + 1}"
                rec["nb_touch"] = [[nm(i), ("held " + nm(self.ti)) if body == f"p{self.ti}" else body, g] + v
                                   for (i, body, g), v in self.world.watch.items() if i != self.ti]
                self.world.watch.clear()
        if T_raw is None:
            return
        Ttrue = self.T_B_G_true()
        R_g = T_raw[:3, :3] @ G_FROM_TCP
        rec["beta_g_mm"] = (R_g.T @ (T_raw[:3, 3] - Ttrue[:3, 3]) * 1000).round(2).tolist()   # the hand-eye bias, gripper axes
        rec["tcp_err_mm"] = ((ctrl.last_T_tcp[:3, 3] - Ttrue[:3, 3]) * 1000).round(2).tolist()
        t_true = (inv(self.arm.T_gc) @ self.arm.T_g_tcp @ self.T_off())[:3, 3]           # the grasp point in the camera frame, truth
        rec["he_err_mm"] = [round(float(np.linalg.norm(self.T_cam_tcp[:3, 3] - t_true)) * 1000, 2),
                            round(float(np.linalg.norm((ctrl.robot.he_fix @ self.T_cam_tcp)[:3, 3] - t_true)) * 1000, 2)]
        key = "rot" if ctrl.c.pp_rot180 else "raw"
        if rec.get("piece_xy_meas") is not None:
            rec[f"piece_err_mm_{key}"] = ((np.array(rec["piece_xy_meas"]) - self.truth_xy) * 1000).round(2).tolist()
            if not rec.get("read_only"):
                rec["piece_err_mm"] = rec[f"piece_err_mm_{key}"]
        self.annotate(img, bp, ctrl.last_T_tcp, ctrl)

    def on_piece(self, rec, ctrl):
        if rec.get("fused_xy") is not None:
            rec["fused_err_mm"] = ((np.array(rec["fused_xy"]) - self.truth_xy) * 1000).round(2).tolist()

    def annotate(self, img, bp, T_tcp, ctrl):
        """What the controller saw: lattice corners it used (green), its TCP (red cross) and its piece estimate at the grasp height
        (yellow ring), all drawn from its own measurement; the true piece axis at the grasp height (white dot)."""
        v = img.copy()
        if not (np.isfinite(bp["T"]).all() and np.isfinite(T_tcp).all()):
            return
        for p in bp["pts"] * 2:
            cv2.circle(v, (int(p[0]), int(p[1])), 5, (0, 220, 0), 2, cv2.LINE_AA)
        T = bp["T"]
        (tx, ty), = project(T, self.K, T_tcp[:3, 3][None])[0]
        cv2.drawMarker(v, (int(tx), int(ty)), (0, 0, 255), cv2.MARKER_CROSS, 28, 3, cv2.LINE_AA)
        if not ctrl.held:
            (px, py), = project(T, self.K, np.r_[ctrl.piece_est, self.z_g][None])[0]
            cv2.circle(v, (int(px), int(py)), 14, (0, 230, 255), 3, cv2.LINE_AA)
            T_true = self.T_B_cam_true()
            (gx, gy), = project(T_true, self.K, np.r_[self.truth_xy, self.z_g][None])[0]
            cv2.circle(v, (int(gx), int(gy)), 5, (255, 255, 255), -1, cv2.LINE_AA)
        cv2.imwrite(self.frames[-1].replace(".jpg", "_ann.jpg"), v, [cv2.IMWRITE_JPEG_QUALITY, 85])

    def grasp_truth(self):
        T = self.T_B_tcp_true()
        p = np.r_[self.piece_xy, self.z_g]
        eg = (T[:3, :3] @ G_FROM_TCP).T @ (p - T[:3, 3])          # gripper_link axes: x toward the moving jaw, y along the pads
        u, v = float(eg[0]), float(eg[1])
        over = self.r_crown - self.r_g
        why = []
        if u < -(STANDOFF - over):
            why.append("fixed pad strike")
        if u > MOVE_SIDE - over:
            why.append("moving jaw strike")
        if abs(v) > PAD_HALF:
            why.append("pad miss")
        if T[2, 3] < 0.004:
            why.append("jaw on the board")
        return {"u_mm": u * 1000, "v_mm": v * 1000, "xy_mm": float(np.hypot(u, v) * 1000), "tcp_h_mm": T[2, 3] * 1000,
                "dz_mm": (T[2, 3] - self.z_g) * 1000, "ok": not why, "why": why}

    def run(self, cond):
        a, s = self.a, self.s
        self.cond, self.frames, self.log, self.ik_err = cond, [], [], 0.0
        self.err = ArmError(np.random.default_rng(self.err_rng_seed), self.arm, bias_deg=a.bias_deg, sag_frac=a.sag_frac, play_deg=a.play_deg,
                            play_model=a.play_model)
        self.held, self.q_cmd = None, None
        self.roll, self.g_off, self.pre_close, self.closes = 0.0, 0.0, [], []
        self.use_grip("waist" if (self.zg_rule == "trust" and cond != "loop") else "low")     # ("low" is the only one unless --zg_rule)
        self.shots, self._side, self.jaw_closed, self.ev_moves = [], None, False, 0
        self.gentle_on, self.ev = False, 0.0
        self.jaw_rng = np.random.default_rng(self.err_rng_seed + 3)
        self.world, self.world_on = None, False
        self.scene.call(op="put", T=self.T_piece0.tolist())
        if a.physics:
            self.world = JawWorld(a.so101_xml, self.arm.T_g_tcp, self.phys, jaw_mu=a.jaw_mu, piece_mu=a.piece_mu, density=a.density)
            self.T0 = {i: self.world.piece_T(i) for i in self.world.pieces}
            if getattr(a, "touch_log", 0):
                self.world.watch = {}
            self.jaw_q_cmd = self.world.q_for_gap(0.040)
        self.prior = self.piece_xy + self.prior_noise
        self.truth_xy = self.piece_xy
        self.h_est = self.h_piece + np.random.default_rng(self.err_rng_seed + 2).normal(0, 0.0005)   # height by type, calipers
        self.per.new_board()                  # every scene has its own board (colours included)
        self._a1_tries = 0
        if not a.game:
            self.robot = RobotState()             # benchmark: every run is a new robot, nothing learnt carries over
        ctrl = WristServo(self, self.per, self.K, LoopConfig.from_args(a), self.robot, self.log)
        t0 = time.time()
        if a.physics:
            return self._run_physics(cond, ctrl, t0)
        # ---- pick (the old geometric grasp rule)
        pk = ctrl.pick(self.prior, self.letter, self.h_est, self.z_g, mode=cond)
        if cond == "open":
            self.shoot("final")
        g = self.grasp_truth()
        # ---- close (push grasp: the piece ends on the fixed pad and keeps its v)
        rng = np.random.default_rng(self.err_rng_seed + 1)
        v_true = g["v_mm"] / 1000 + rng.normal(0, 0.0003)
        u_true = -STANDOFF + rng.normal(0, 0.0003)
        self.held_T = np.eye(4)                                  # held piece in the TCP frame: TCP x = -gripper x
        self.held_T[:3, :3] = PIECE_IN_TCP
        self.held_T[:3, 3] = [-u_true, v_true, self.z_g]
        self.held = True if g["ok"] else None
        out = {"cond": cond, "letter": self.letter, "square": self.sq, "dest": self.dest, "grasp": g, "z_g_mm": self.z_g * 1000,
               "r_g_mm": self.r_g * 1000, "r_crown_mm": self.r_crown * 1000, "ik_err_mm": self.ik_err, "v_est_mm": pk["v_est"] * 1000}
        if not g["ok"]:
            out.update(place=None, frames=len(self.frames), fails=ctrl.fails, sec=time.time() - t0, log=self.log)
            return out
        # ---- place
        centre = (np.array(self.dest, float) - 3.5) * s
        pl = ctrl.place(centre, self.z_g, pk["v_est"], mode=cond)
        if cond != "loop":
            self.shoot("pfinal")
        T = self.T_B_tcp_true()
        base = T @ np.r_[self.held_T[:3, 3], 1.0]
        drop = rng.normal(0, 0.0003, 2)
        pxy = base[:2] + drop
        perr = (pxy - centre) * 1000
        put = self.T_piece0.copy()
        put[:2, 3] = pxy / s
        self.held = None
        self.scene.call(op="put", T=put.tolist())
        place = {"err_mm": perr.tolist(), "dist_mm": float(np.linalg.norm(perr)), "tcp_h_mm": T[2, 3] * 1000}
        if cond == "loop" and ctrl.c.post_look:
            self.truth_xy = pxy
            post = ctrl.post_look(centre, pl["z_carry"])
            if post is not None:
                post["read_err_mm"] = ((np.array(post["seen_xy"]) - pxy) * 1000).round(2).tolist()
            place["post"] = post
        out.update(place=place, frames=len(self.frames), fails=ctrl.fails, sec=time.time() - t0, log=self.log)
        return out

    # ---------------------------------------------------------------- physics
    def clear_truth(self, ctrl, xy, margin, extra):
        """The jaw plan's clearance (mm) at its heading, with the neighbours where they truly stood at the start and as the
        controller was told they stand: [truth, told]. None without a plan."""
        jp = ctrl.jaw_plan
        if not jp or jp.get("roll") is None or margin is None or extra is None:
            return None
        xh = [x for r_, x in self.headings(xy, self.z_g) if abs(r_ - jp["roll"]) < 1e-3]
        if not xh:
            return None
        true = [(q["xy"], q["prof_z"], q["prof_r"]) for i, q in enumerate(self.phys) if i != self.ti and not q["fallen"]]
        return [round(float(ctrl.clearance(xy, self.z_g, self.r_g, xh[0], margin, extra, o)) * 1000, 2) for o in (true, self.others_est)]

    def nb_errs(self, ctrl, xy, r=0.07):
        """The neighbours within r of xy: [name, told position's error (mm), the controller's estimate's error (mm), reads]."""
        pcs, out = self.truth["pieces"], []
        if len(getattr(ctrl, "others", [])) != len(self.others_idx):
            return out
        for j, i in enumerate(self.others_idx):
            t = np.array(self.phys[i]["xy"], float)
            if np.linalg.norm(t - np.asarray(xy, float)) < r:
                out.append([f"{pcs[i]['t']}@{'abcdefgh'[pcs[i]['f']]}{pcs[i]['r'] + 1}",
                            round(float(np.linalg.norm(np.array(self.others_est[j][0]) - t)) * 1000, 2),
                            round(float(np.linalg.norm(np.array(ctrl.others[j][0]) - t)) * 1000, 2),
                            len(ctrl.nb_reads[j]) if j < len(ctrl.nb_reads) else 0])
        return out

    def neighbour_truth(self):
        d, t, who = [0.0], [0.0], [None]
        pcs = self.truth["pieces"]
        for i in self.world.pieces:
            if i == self.ti:
                continue
            P, P0 = self.world.piece_T(i), self.T0[i]
            d.append(float(np.linalg.norm(P[:2, 3] - P0[:2, 3]) * 1000))
            t.append(tilt_deg(P))
            who.append(f"{pcs[i]['t']}@{'abcdefgh'[pcs[i]['f']]}{pcs[i]['r'] + 1}")
        k = int(np.argmax(d))
        return {"moved_mm": round(max(d), 2), "n_moved": int(sum(x > 2.0 for x in d)), "tipped": int(sum(x > 20 for x in t)),
                "worst": who[k], "excluded_pairs": len(self.world.excluded)}

    def _run_physics(self, cond, ctrl, t0):
        a, s = self.a, self.s
        stop = None
        try:
            gw = self.grips["waist"]
            alt = {"z_g": gw["z_g"], "r_g": gw["r_g_est"], "r_pad": gw["r_pad_est"]} if (self.zg_rule == "trust" and cond == "loop") else None
            pk = ctrl.pick(self.prior, self.letter, self.h_est, self.z_g, mode=cond, r_g=self.r_g_est, others=self.others_est,
                           r_pad=self.r_pad_est, prof=(self.phys[self.ti]["prof_z"], self.phys[self.ti]["prof_r"]), alt=alt)
            self.nb_log = {"pick": self.nb_errs(ctrl, self.piece_xy)}
            if cond == "open":
                self.shoot("final")
            gr = ctrl.grasp()
        except Blind as e:
            # the loop refused to go down without a board pose: the arm stops above the piece, nothing was touched
            stop = str(e)
            gr = {"ok": False, "tries": 0, "why": f"stopped: {stop}"}
        al = self.pre_close[-1] if self.pre_close else self.alignment_truth()
        P, P0 = self.world.piece_T(self.ti), self.T0[self.ti]
        lift, tilt = (P[2, 3] - P0[2, 3]) * 1000, tilt_deg(P)
        held = lift > 20 and tilt < 25
        why = [] if held else ["knocked over" if tilt > 45 else ("left on the board" if lift < 5 else "dropped or tilted in the jaw")]
        if stop:
            why = [f"stopped: {stop}"]
        g = dict(al, ok=held, why=why, stopped=stop, lift_mm=round(lift, 1), tilt_deg=round(tilt, 1), tries=gr["tries"], believed=gr["ok"],
                 ctrl_why=gr["why"], first=self.pre_close[0] if self.pre_close else al, nb_pick=self.neighbour_truth(),
                 jaw_plan=ctrl.jaw_plan, closes=self.closes)
        g["clear_true_mm"] = self.clear_truth(ctrl, self.piece_xy, (ctrl.jaw_plan or {}).get("margin"), (ctrl.jaw_plan or {}).get("extra"))
        pr = self.truth["profile"]
        out = {"cond": cond, "letter": self.letter, "square": self.sq, "dest": self.dest, "grasp": g, "z_g_mm": self.z_g * 1000,
               "prof_mm": {"z": np.round(np.array(pr["z"]) * s * 1000, 2).tolist(), "r": np.round(np.array(pr["r"]) * s * 1000, 2).tolist()},
               "r_g_mm": self.r_g * 1000, "r_crown_mm": self.r_crown * 1000, "ik_err_mm": self.ik_err, "v_est_mm": getattr(ctrl, "v_est", 0.0) * 1000,
               "g_off_mm": self.g_off * 1000, "r_pad_mm": self.r_pad * 1000, "grip": self.grip_now}
        if not gr["ok"]:
            out.update(place=None, neighbours=self.neighbour_truth(), frames=len(self.frames), fails=ctrl.fails, sec=time.time() - t0,
                       log=self.log, shots=self.shots)
            return out
        centre = (np.array(self.dest, float) - 3.5) * s
        try:
            pl = ctrl.place(centre, self.z_g, ctrl.v_est, mode=cond)          # ends with the jaw open at the release height
        except Blind as e:
            # no board pose before the release: the arm stops with the piece in the jaw (a person takes it); not placed
            P = self.world.piece_T(self.ti)
            place = {"err_mm": [float("nan")] * 2, "dist_mm": float("nan"), "tilt_deg": round(tilt_deg(P), 1), "standing": False,
                     "stopped": str(e), "tcp_h_mm": self.T_B_tcp_true()[2, 3] * 1000}
            out.update(place=place, neighbours=self.neighbour_truth(), frames=len(self.frames), fails=ctrl.fails, sec=time.time() - t0,
                       log=self.log, shots=self.shots)
            return out
        if cond != "loop":
            self.shoot("pfinal")
        self.nb_log["place"] = self.nb_errs(ctrl, centre)
        aim_off = np.asarray(pl.get("aim_off", np.zeros(2)), float)
        gaps = [float(np.linalg.norm(np.array(q["xy"]) - centre - o)) - ctrl.base_need(q["prof_z"], q["prof_r"])
                for o in (np.zeros(2), aim_off) for i, q in enumerate(self.phys) if i != self.ti and not q["fallen"]]
        n_nb = len(gaps) // 2
        ct_place = self.clear_truth(ctrl, centre, (ctrl.jaw_plan or {}).get("close", (ctrl.jaw_plan or {}).get("margin")),
                                    ctrl.c.release_extra + 2 * max(self.r_pad - self.r_g, 0.0))
        self.world.run(0.3)
        # The outcome is where the piece RESTS once the gripper is gone (until 12-05 it was read here, with the jaw open and the
        # fixed pad still on the piece: a king leaning on the pad, then dragged 3.8 mm by the lift, counted as 2.4 mm).
        Po = self.world.piece_T(self.ti)
        h_rel = self.T_B_tcp_true()[2, 3] * 1000
        post = None
        if cond == "loop" and ctrl.c.post_look:
            post = ctrl.post_look(centre, pl["z_carry"])           # lifts, looks twice
        else:
            ctrl.go(pl["z_carry"])                                  # lifts
        self.world.run(0.5)
        P = self.world.piece_T(self.ti)
        perr, oerr = (P[:2, 3] - centre) * 1000, (Po[:2, 3] - centre) * 1000
        place = {"err_mm": perr.tolist(), "dist_mm": float(np.linalg.norm(perr)), "tilt_deg": round(tilt_deg(P), 1),
                 "standing": bool(tilt_deg(P) < 10 and P[2, 3] < 0.003), "tcp_h_mm": h_rel,
                 "open": {"err_mm": oerr.tolist(), "dist_mm": float(np.linalg.norm(oerr)), "tilt_deg": round(tilt_deg(Po), 1),
                          "standing": bool(tilt_deg(Po) < 10 and Po[2, 3] < 0.003)},
                 "moved_at_lift_mm": float(np.linalg.norm(P[:2, 3] - Po[:2, 3]) * 1000), "clear_true_mm": ct_place,
                 # the place's aim off the square's centre (place_shift), and the true gap between the piece's base and the nearest
                 # neighbour's with the piece on the centre / on the aim
                 "shift_mm": (aim_off * 1000).round(2).tolist(),
                 "base_gap_true_mm": [round(min(gaps[:n_nb]) * 1000, 2), round(min(gaps[n_nb:]) * 1000, 2)] if n_nb else None,
                 "nb_read": self.nb_log}
        if not held:
            place.update(dist_mm=float("nan"), standing=False, note="nothing was held")
        if cond == "loop" and ctrl.c.post_look:
            if post is not None:
                post["read_err_mm"] = ((np.array(post["seen_xy"]) - P[:2, 3]) * 1000).round(2).tolist()
                place["seen_off_aim_mm"] = round(float(np.linalg.norm(np.array(post["seen_xy"]) - centre - aim_off)) * 1000, 2)
            place["post"] = post
        if (cond == "loop" and getattr(a, "redo_mm", 0.0) > 0 and post is not None and held and place["standing"]
                and place["seen_off_aim_mm"] > a.redo_mm):
            self.redo(ctrl, cond, centre, place, np.array(post["seen_xy"], float))
        out.update(place=place, neighbours=self.neighbour_truth(), frames=len(self.frames), fails=ctrl.fails, sec=time.time() - t0,
                   log=self.log, shots=self.shots)
        return out

    def redo(self, ctrl, cond, centre, place, seen):
        """VERIFY AND CORRECT. The look after the release reads the placed piece 0.76 mm off (median; p90 1.85, max 3.2 of 108) while
        the placement itself is 1.2 / 2.4 / 8.1 mm off, and what it sees goes with the true error (r = 0.85). So a piece SEEN more
        than redo_mm from where it was aimed is taken again from where it was seen and put down again, once. place's outcome
        (err_mm, dist_mm, tilt_deg, standing) becomes the final one; place["redo"] keeps the first and says how the second went."""
        import traceback
        rd = {"seen_off_aim_mm": place["seen_off_aim_mm"], "first": {k: place[k] for k in ("err_mm", "dist_mm", "tilt_deg", "standing")}}
        self.log.append({"tag": "redo", "seen_off_aim_mm": place["seen_off_aim_mm"]})
        try:
            self.use_grip("low")
            gw = self.grips["waist"]
            alt = {"z_g": gw["z_g"], "r_g": gw["r_g_est"], "r_pad": gw["r_pad_est"]} if self.zg_rule == "trust" else None
            z0 = self.world.piece_T(self.ti)[2, 3]
            ctrl.pick(seen, self.letter, self.h_est, self.z_g, mode=cond, r_g=self.r_g_est, others=self.others_est, r_pad=self.r_pad_est,
                      prof=(self.phys[self.ti]["prof_z"], self.phys[self.ti]["prof_r"]), alt=alt)
            gr = ctrl.grasp()
            P = self.world.piece_T(self.ti)
            rd.update(tries=gr["tries"], believed=bool(gr["ok"]), why=gr["why"], lift_mm=round(float(P[2, 3] - z0) * 1000, 1),
                      tilt_deg=round(tilt_deg(P), 1), grip=self.grip_now)
            if gr["ok"]:
                pl = ctrl.place(centre, self.z_g, ctrl.v_est, mode=cond)
                self.world.run(0.3)
                post = ctrl.post_look(centre, pl["z_carry"]) if ctrl.c.post_look else ctrl.go(pl["z_carry"])
                self.world.run(0.5)
                P = self.world.piece_T(self.ti)
                if post is not None:
                    post["read_err_mm"] = ((np.array(post["seen_xy"]) - P[:2, 3]) * 1000).round(2).tolist()
                rd.update(post=post, shift_mm=(np.asarray(pl.get("aim_off", np.zeros(2)), float) * 1000).round(2).tolist())
        except Blind as e:
            rd["stopped"] = str(e)
        except Exception:                                               # noqa: BLE001  (a bug here must not lose the episode)
            rd["error"] = traceback.format_exc()[-1500:]
        P = self.world.piece_T(self.ti)
        perr = (P[:2, 3] - centre) * 1000
        place.update(err_mm=perr.tolist(), dist_mm=float(np.linalg.norm(perr)), tilt_deg=round(tilt_deg(P), 1),
                     standing=bool(tilt_deg(P) < 10 and P[2, 3] < 0.003), redo=rd)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--episodes", type=int, default=30)
    ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--conditions", default="open,hover,loop")
    ap.add_argument("--corner_ckpt", required=True)
    ap.add_argument("--pose_weights", required=True)
    ap.add_argument("--board_model", default="calib/board_model_long.json")
    ap.add_argument("--hand_eye", default="calib/wrist_hand_eye_long.json")
    ap.add_argument("--intrinsics", default="calib/camera_intrinsics_wrist.json")
    ap.add_argument("--jaws", required=True)
    ap.add_argument("--yolo_base", required=True, help="yolo11s-pose.pt, the corner model's backbone definition (local file: no download)")
    ap.add_argument("--fens", required=True)
    ap.add_argument("--port", type=int, default=6011)
    ap.add_argument("--samples", type=int, default=16)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--offset", type=float, default=0.3, help="extra off-centre displacement of the target, squares (uniform in a disc)")
    ap.add_argument("--bias_deg", type=float, default=0.5)
    ap.add_argument("--sag_frac", type=float, default=0.3)
    ap.add_argument("--play_deg", type=float, default=0.25)
    ap.add_argument("--play_model", default="gap", choices=["gap", "jump"], help="backlash: the gear gap (a play operator) or the "
                    "first benchmark's model (the output jumps 2 x play on every reversal)")
    ap.add_argument("--view_bias_mm", type=float, default=1.0, help="loop: PiecePose reads a piece this much too near the camera "
                    "(measured on dev reads: 1.07 mm, along the viewing direction); 0 = no correction")
    ap.add_argument("--step_tries", type=int, default=5)
    ap.add_argument("--board_mm", type=float, default=1.0)
    ap.add_argument("--board_yaw_deg", type=float, default=0.3)
    ap.add_argument("--he_mm", type=float, default=0.7)
    ap.add_argument("--he_deg", type=float, default=0.3)
    ap.add_argument("--prior_mm", type=float, default=2.0)
    ap.add_argument("--gain", type=float, default=0.8)
    ap.add_argument("--deadband", type=float, default=0.5, help="mm")
    ap.add_argument("--pp_rot180", type=int, default=1, help="run PiecePose on the wrist frame turned 180 degrees (heads up, as in its training views)")
    ap.add_argument("--pp_imgsz", type=int, default=1280, help="PiecePose input size (the rig runs 800: set42/README.md)")
    ap.add_argument("--fuse", default="fit_free", choices=["fit_free", "fit_h", "median", "mean"],
                    help="how the piece reads are combined: fit_h = vertical-axis fit over all frames with the type's height")
    ap.add_argument("--bench", type=int, default=0, help="benchmark scenes: target type cycles PNBRQK by episode, any square")
    ap.add_argument("--log_all_reads", type=int, default=0, help="also run PiecePose (logging only) at every pick-phase frame")
    ap.add_argument("--game", type=int, default=0, help="one robot for every episode (same board-model, hand-eye and joint errors)")
    ap.add_argument("--post_look", type=int, default=1, help="loop: after the release, back up and read where the piece stands")
    ap.add_argument("--self_cal", type=int, default=0, help="learn the camera-to-seat error from the post-release reads (use with --game)")
    ap.add_argument("--antibacklash", type=float, default=0.5, help="loop: approach every joint from below, overshooting by this many deg")
    ap.add_argument("--final_servo", type=int, default=1, help="loop: correct again at the grasp height before closing")
    ap.add_argument("--piece_min_z", type=float, default=0.045, help="lowest descent level (m) whose frame is also read for the piece")
    ap.add_argument("--physics", type=int, default=1, help="MuJoCo contact world for the jaw and the pieces (0: the old geometric rule)")
    ap.add_argument("--so101_xml", default="assets_ext/so101_gripper/so101.xml", help="Jack's vendored SO-101 model with its meshes")
    ap.add_argument("--jaw_mu", type=float, default=0.8, help="pad friction (the long rig's calib: 0.8)")
    ap.add_argument("--piece_mu", type=float, default=0.6)
    ap.add_argument("--density", type=float, default=1150.0, help="piece density, kg/m3 (solid plastic)")
    ap.add_argument("--arm_speed", type=float, default=0.04, help="TCP speed between commands in the contact world, m/s")
    ap.add_argument("--phys_overshoot", type=int, default=1, help="the anti-backlash overshoot is a real move in the contact world")
    ap.add_argument("--step_in", type=int, default=1, help="loop: bring the fixed pad close to the piece before closing")
    ap.add_argument("--close_margin_mm", type=float, default=1.0)
    ap.add_argument("--edge_look", type=int, default=1, help="loop: look from 40 mm inward when the view over an edge square fails")
    ap.add_argument("--nadir_look", type=int, default=1, help="loop: read the piece once more from nearly straight above it")
    ap.add_argument("--levels_mm", default="65,45", help="loop: intermediate TCP heights of the descent with a look each ('' = none)")
    ap.add_argument("--nadir_reads", type=int, default=2)
    ap.add_argument("--nadir_skip", default="", help="piece letters read from the hover only, e.g. N")
    ap.add_argument("--place_upright", type=int, default=2, help="loop: place with the held piece upright (as it stood at the close), not along "
                    "the gripper's axis: 0 off, 1 across the jaw only, 2 both ways, 3 both ways but along the pads not for queens and kings")
    ap.add_argument("--release_back_mm", type=float, default=4.0, help="loop: after the release step the fixed pad this far off the piece before the lift")
    ap.add_argument("--reclose", type=int, default=1, help="loop: close twice (the first close measures how far it pushed the piece)")
    ap.add_argument("--step_narrow", type=int, default=1, help="loop: narrow the jaw by the step-in's length before it (the moving jaw stays where the plan checked)")
    ap.add_argument("--read_gate_mm", type=float, default=5.0, help="loop: leave out a piece read this far from the estimate of two or more earlier reads (0: off)")
    ap.add_argument("--jaw_cal_any", type=int, default=1, help="loop: a later jaw-calibration fit must agree with an earlier fit of the pick (0: the 12-05 04:30 rule)")
    ap.add_argument("--clear_want_mm", type=float, default=2.0, help="loop: take a narrower jaw opening to clear the (unmeasured) neighbours by this much (2 = clear_min: off; 8 was tried)")
    ap.add_argument("--gentle_clear_mm", type=float, default=12.0, help="loop: with a neighbour closer to the jaw than this, no anti-backlash overshoot from the pre-grasp / pre-release height down (0: off)")
    ap.add_argument("--release_adapt", type=int, default=0, help="loop: release with a smaller opening among close neighbours (10, 6, 3 mm); untested")
    ap.add_argument("--seat_from_gap", type=int, default=1, help="loop: the held piece's place across the jaw from the jaw's reading")
    ap.add_argument("--view_roll", type=int, default=1, help="loop: prefer a jaw heading whose camera sees enough of the board")
    ap.add_argument("--jaw_cal", type=int, default=1, help="loop: correct the camera-to-TCP calibration from the jaw's outline")
    ap.add_argument("--auto_exposure", type=int, default=1, help="the wrist camera stops down while the frame is burnt out")
    ap.add_argument("--ae_sat", type=float, default=0.15, help="... burnt = more than this share of the frame at 255 in every channel")
    ap.add_argument("--a1_known", type=int, default=1, help="the board's colour convention is configured (as on the robot), not learnt")
    ap.add_argument("--blind_stop", type=int, default=1, help="loop: stop, as the real arm does, when there is no board pose before the "
                    "plunge or the release (0: go on blind)")
    ap.add_argument("--nadir_lock", type=int, default=1, help="after a nadir read, no piece reads from the lower levels")
    ap.add_argument("--nadir_keep_mm", type=float, default=15.0)
    ap.add_argument("--adapt_jaw", type=int, default=1, help="loop: choose the heading and the opening by the neighbours' clearance")
    ap.add_argument("--grip_check", type=int, default=1, help="loop: check the grip after the close and retry")
    ap.add_argument("--retries", type=int, default=1)
    ap.add_argument("--jaw_cal_jk_mm", type=float, default=1.5, help="loop: a pick's first jaw-outline fit is used at once only if leaving "
                    "any one frame out moves it less than this (0: no such check, as until 12-05 08:35)")
    ap.add_argument("--zg_rule", default="frac", choices=["frac", "low", "trust"], help="the grasp height: frac = the per-type fraction "
                    "of the piece's height (FRAC, the waist); low = --zg_frac of the height, at least --zg_min_mm; trust (loop) = low "
                    "if the pick's jaw-outline fit is verified on the way down, else the waist (controller.pick, alt)")
    ap.add_argument("--jaw_cal_starts", type=int, default=1, help="jaw_cal.fit(starts=)")
    ap.add_argument("--prior_corners", type=int, default=0, help="1: a trusted look with 3-5 corners fits the pose with the prediction as "
                    "a prior (perceive.prior_pose) before --few_corners' slide; 2: also a first look, after the lattice failed")
    ap.add_argument("--few_min", type=int, default=3, help="--few_corners: the fewest corners a few-corner pose is made from (2 or 3)")
    ap.add_argument("--few_fit", type=int, default=0, help="--few_corners: fit the camera's height too (kept when near the slide)")
    ap.add_argument("--seat_span_mm", type=float, default=0.0, help="loop: half the jaw's reading is taken as the piece's place across "
                    "the jaw also when it lies within this of the range between the piece's radius at the grasp height and its widest "
                    "under the pads (0: only within 4 mm of the model, as until test 3)")
    ap.add_argument("--few_corners", type=int, default=0, help="1: a trusted look that pairs too few corners for a board pose (3-5, close "
                    "views) slides the predicted pose onto them instead of failing (perceive.few_pose). Offline, 85 looks that had "
                    "failed: TCP error 1.60 / 2.27 / 2.49 mm with the prediction, 0.54 / 1.01 / 1.86 with it")
    ap.add_argument("--redo_mm", type=float, default=0.0, help="loop: a placed piece that the look after the release sees further than "
                    "this from where it was aimed is taken and put down again, once (0: never)")
    ap.add_argument("--zg_frac", type=float, default=0.40)
    ap.add_argument("--zg_min_mm", type=float, default=12.0)
    ap.add_argument("--fuse_views", type=int, default=1, help="loop: the piece = the mean of the hover reads' fit and the reads from above, "
                    "the latter left out when they are over --view_gate_mm apart (0: one fit over all the frames, as until 12-05 07:50)")
    ap.add_argument("--view_gate_mm", type=float, default=3.0)
    ap.add_argument("--nb_read", type=int, default=0, help="loop: read the neighbours too, re-plan the jaw at the hover and aim the place "
                    "off a neighbour's base (controller.note_neighbours, replan_jaw, place_shift)")
    ap.add_argument("--base_gap_mm", type=float, default=1.5, help="nb_read: keep the held piece's base this far from every neighbour's (0: off)")
    ap.add_argument("--place_shift_max_mm", type=float, default=3.0, help="nb_read: ... by aiming at most this far off the square's centre")
    ap.add_argument("--touch_log", type=int, default=0, help="diagnosis: at every look, what touched a neighbour since the last one (nb_touch)")
    ap.add_argument("--side_frames", type=int, default=0, help="also render a fixed side view at every look and at the grasp's own "
                    "moments (open, close, lift, release) for the figures; the controller never sees them")
    ap.add_argument("blender", nargs=argparse.REMAINDER)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    json.dump(vars(a), open(os.path.join(a.out, "args.json"), "w"), indent=1)
    d = json.load(open(a.intrinsics))
    K = np.array(d["K"], float)
    K[0, 1] = 0.0
    K[1, 1] = K[0, 0]                         # Blender renders square pixels
    T_RB, s = board_frame(a.board_model)
    arm = LongArm(hand_eye=a.hand_eye)
    per = Perception(a.corner_ckpt, a.pose_weights, K, s, yolo_base=a.yolo_base)
    per.few, per.few_min, per.few_fit = bool(a.few_corners), max(2, int(a.few_min)), bool(a.few_fit)
    per.prior = int(a.prior_corners)
    jaws = [cv2.imread(os.path.join(a.jaws, f), cv2.IMREAD_UNCHANGED) for f in sorted(os.listdir(a.jaws)) if f.startswith("jaw_")]
    shape = JawShape(a.so101_xml) if a.physics else None
    fens = [l.strip() for l in open(a.fens) if l.strip()]
    cmd = a.blender[1:] if a.blender and a.blender[0] == "--" else a.blender
    scene = Scene(cmd, a.port, os.path.join(a.out, "blender.log"))
    res = open(os.path.join(a.out, "episodes.jsonl"), "a")
    robot = RobotState()
    try:
        for k in range(a.start, a.start + a.episodes):
            t0 = time.time()
            try:
                ep = Episode(a, k, scene, arm, per, T_RB, s, K, jaws, fens, robot, shape)
            except RuntimeError as e:
                print("episode", k, "skipped:", e, flush=True)
                continue
            for c in a.conditions.split(","):
                r = ep.run(c)
                r["episode"] = k
                res.write(json.dumps(r, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x)) + "\n")
                res.flush()
                g, p = r["grasp"], r["place"]
                pl = (" | place STOPPED (in the jaw)" if p and p.get("stopped") else
                      f" | place {p['dist_mm']:4.1f} mm{'' if p.get('standing', True) else ' FALLEN'}" if p else " | no place")
                ex = ""
                if "tries" in g:
                    nb = r.get("neighbours", {})
                    ex = (f" | tries {g['tries']} believed {'held' if g['believed'] else 'failed'} | lift {g['lift_mm']:.0f} tilt {g['tilt_deg']:.0f}"
                          f" | nb moved {nb.get('moved_mm', 0):.1f} mm" + (f" plan {g['jaw_plan']['margin'] * 1000:.0f}/{g['jaw_plan']['extra'] * 1000:.0f}"
                                                                            + (f">{g['jaw_plan']['close'] * 1000:.1f}" if "close" in g['jaw_plan'] else "")
                                                                            if g.get('jaw_plan') else ""))
                print(f"ep {k} {c:5s} {r['letter']} grasp u {g['u_mm']:+5.1f} v {g['v_mm']:+5.1f} dz {g['dz_mm']:+5.1f} {'ok' if g['ok'] else g['why']}"
                      + pl + ex, f"| frames {r['frames']} fails {r['fails']} {r['sec']:.0f}s", flush=True)
            print(f"episode {k} done in {time.time() - t0:.0f}s; ms corners {np.mean(per.ms['corners'][-50:]):.1f}, piece "
                  f"{np.mean(per.ms['piece'][-50:]) if per.ms['piece'] else 0:.1f}", flush=True)
    finally:
        scene.close()


if __name__ == "__main__":
    main()
