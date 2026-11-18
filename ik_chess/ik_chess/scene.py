"""MuJoCo scene: SO-101 + parametrised board, 32 Staunton pieces + 2 spare queens, graveyard trays and a
chess clock with two spring-loaded buttons. Built with MjSpec from the vendored so101.xml.

Contact tuning for grasping follows Kripner's vla-chess twin (Apache-2.0): elliptic cone, high impratio,
foam-like jaw friction. Everything else (board, pieces, trays, clock) is ours."""
from __future__ import annotations

import tempfile
from pathlib import Path

import chess
import mujoco
import numpy as np

from . import pieces as P
from .geometry import DEFAULT, Layout, PIECE_NAMES

ASSETS = Path(__file__).resolve().parent / "assets" / "so101"
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
JOINT_RANGE = {"shoulder_pan": (-1.91986, 1.91986), "shoulder_lift": (-1.74533, 1.74533),
               "elbow_flex": (-1.69, 1.69), "wrist_flex": (-1.65806, 1.65806),
               "wrist_roll": (-2.74385, 2.84121)}   # the URDF's limits
TIMESTEP = 0.002
ARM_RAISE = 0.0055
CACHE = Path(tempfile.gettempdir()) / "ik_chess_meshes"
# spare queens (index 32,33): white, black
SPARE = {chess.WHITE: "spare_Q_white", chess.BLACK: "spare_Q_black"}


def _quat_z(yaw):
    h = yaw / 2
    return [float(np.cos(h)), 0, 0, float(np.sin(h))]


def piece_body_name(color, typ_letter, k):
    return f"{'w' if color else 'b'}_{typ_letter}_{k}"


ARMS_DIR = Path(__file__).resolve().parents[2] / "src" / "robot" / "arms"


def arm_xml(arm: str) -> Path:
    """MJCF of the arm variant: "stock" (vendored) or "extended" / "so6dof" / "extended6dof" (src/robot/arms, issue #31)."""
    return ASSETS / "so101.xml" if arm == "stock" else ARMS_DIR / f"so101_{arm}.xml"


def build(layout: Layout = DEFAULT, cam_w=640, cam_h=360, with_pieces=True, arm="stock"):
    """-> (MjModel, meta). meta['piece_start'] maps body name -> (square | None)."""
    spec = mujoco.MjSpec.from_file(str(arm_xml(arm)))
    spec.option.timestep = TIMESTEP
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0
    # foam-like jaws (high friction, soft, condim 6, priority 1)
    for body in ("moving_jaw_so101_v1", "gripper"):
        b = next(bb for bb in spec.bodies if bb.name == body)
        for gm in b.geoms:
            if gm.contype or gm.conaffinity:
                gm.friction = [2.2, 0.08, 0.002]
                gm.condim = 6
                gm.priority = 1
                gm.solref = [0.01, 1.0]
    next(a for a in spec.actuators if a.name == "gripper").forcerange = [-1.0, 1.0]
    for name in ARM_JOINTS:
        j = next(j for j in spec.joints if j.name == name)
        lo, hi = JOINT_RANGE[name]
        j.range = [lo, hi]
        a = next(a for a in spec.actuators if a.name == name)
        a.ctrlrange = [lo, hi]
    base = next(b for b in spec.bodies if b.name == "base")
    base.pos = [0, 0, ARM_RAISE]
    base.quat = _quat_z(np.pi / 2)

    W = spec.worldbody
    spec.add_material(name="m_floor", rgba=[0.55, 0.52, 0.47, 1])
    W.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, 0.1], material="m_floor")
    # ---- board -----------------------------------------------------------------------------
    L = layout
    half = 4 * L.square + L.border
    spec.add_material(name="m_slab", rgba=[0.36, 0.24, 0.15, 1])
    spec.add_material(name="m_light", rgba=[0.90, 0.80, 0.62, 1])
    spec.add_material(name="m_dark", rgba=[0.42, 0.27, 0.16, 1])
    bb = W.add_body(name="board", pos=[L.center[0], L.center[1], 0], quat=_quat_z(np.deg2rad(L.yaw_deg)))
    bb.add_geom(name="board_slab", type=mujoco.mjtGeom.mjGEOM_BOX, size=[half, half, L.board_thick / 2],
                pos=[0, 0, L.board_thick / 2], material="m_slab", priority=1, friction=[0.6, 0.005, 0.0001])
    for col in range(8):
        for row in range(8):
            f, r = 7 - col, 7 - row
            light = (f + r) % 2 == 1
            bb.add_geom(name=f"sq_{'abcdefgh'[f]}{r+1}", type=mujoco.mjtGeom.mjGEOM_BOX,
                        size=[L.square / 2, L.square / 2, 0.0003],
                        pos=[(col - 3.5) * L.square, (row - 3.5) * L.square, L.board_thick + 0.0003],
                        material="m_light" if light else "m_dark", contype=0, conaffinity=0)
    # ---- graveyard trays -----------------------------------------------------------------------
    spec.add_material(name="m_tray", rgba=[0.25, 0.30, 0.34, 1])
    spec.add_material(name="m_slot", rgba=[0.33, 0.39, 0.43, 1])
    tw = L.tray_cols * L.tray_pitch / 2 + 0.006
    th = L.tray_rows * L.tray_pitch / 2 + 0.006
    for side in (0, 1):
        s = -1 if side == 0 else 1
        cx = s * (L.tray_x0 + (L.tray_cols - 1) * L.tray_pitch / 2)
        cy = L.tray_y0 + (L.tray_rows - 1) * L.tray_pitch / 2
        W.add_geom(name=f"tray{side}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[tw, th, L.board_thick / 2],
                   pos=[cx, cy, L.board_thick / 2], material="m_tray", priority=1, friction=[0.6, 0.005, 0.0001])
        for idx in range(L.tray_cols * L.tray_rows):
            p = L.tray_slot(side, idx)
            W.add_geom(name=f"slot{side}_{idx}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.013, 0.0003, 0],
                       pos=[p[0], p[1], L.board_thick + 0.0003], material="m_slot", contype=0, conaffinity=0)
    # ---- clock ---------------------------------------------------------------------------------
    cx, cy = L.clock_center
    sx, sy, sz = L.clock_size
    spec.add_material(name="m_clock", rgba=[0.08, 0.08, 0.09, 1])
    spec.add_material(name="m_btn_w", rgba=[0.92, 0.92, 0.9, 1])
    spec.add_material(name="m_btn_b", rgba=[0.15, 0.15, 0.15, 1])
    W.add_geom(name="clock_body", type=mujoco.mjtGeom.mjGEOM_BOX, size=[sx / 2, sy / 2, sz / 2],
               pos=[cx, cy, sz / 2], material="m_clock", priority=1)
    W.add_geom(name="clock_face", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.012, 0.004, 0.0005],
               pos=[cx, cy + sy / 2 - 0.0, sz + 0.0006], material="m_btn_w", contype=0, conaffinity=0)
    for who, mat in (("w", "m_btn_w"), ("b", "m_btn_b")):
        bx = cx + (-L.button_dx if who == "w" else L.button_dx)
        body = W.add_body(name=f"btn_{who}", pos=[bx, cy, sz])
        body.add_joint(name=f"btn_{who}_j", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1],
                       range=[-L.button_travel, 0], stiffness=250, damping=3.0, ref=0)
        body.add_geom(name=f"btn_{who}_g", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.011, 0.011, 0.005],
                      pos=[0, 0, 0.005], material=mat, mass=0.01, priority=1, friction=[1.0, 0.005, 0.0001])
    # ---- pieces ---------------------------------------------------------------------------------
    start = {}
    if with_pieces:
        meshes = P.write_meshes(CACHE, L.piece_scale)
        added = {}
        for typ, m in meshes.items():
            for i, f in enumerate(m["parts"]):
                spec.add_mesh(name=f"{typ}_c{i}", file=str(f))
            spec.add_mesh(name=f"{typ}_vis", file=str(m["visual"]))
        spec.add_material(name="m_white", rgba=[0.93, 0.92, 0.88, 1])
        spec.add_material(name="m_black", rgba=[0.12, 0.11, 0.11, 1])

        def vol(pts):
            return sum(np.pi * (p1[0] - p0[0]) / 3 * (p0[1] ** 2 + p0[1] * p1[1] + p1[1] ** 2)
                       for p0, p1 in zip(pts[:-1], pts[1:]))

        def add_piece(name, typ, color, pos):
            m = meshes[typ]
            b = W.add_body(name=name, pos=[pos[0], pos[1], pos[2] + 0.0003])
            b.add_freejoint()
            dens = m["mass"] / vol(m["pts"])
            for i in range(len(m["parts"])):
                b.add_geom(name=f"{name}_c{i}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"{typ}_c{i}",
                           density=dens, rgba=[1, 1, 1, 0], group=3, friction=[0.6, 0.005, 0.0001],
                           solref=[0.004, 1.0])
            b.add_geom(name=f"{name}_vis", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"{typ}_vis",
                       material="m_white" if color else "m_black", contype=0, conaffinity=0, density=0)

        counts = {}
        board = chess.Board()
        for sq, pc in board.piece_map().items():
            L_ = PIECE_NAMES[pc.symbol().upper()]
            let = pc.symbol().upper()
            k = counts.get((pc.color, let), 0)
            counts[(pc.color, let)] = k + 1
            name = piece_body_name(pc.color, let, k)
            sqn = chess.square_name(sq)
            add_piece(name, L_, pc.color, L.square_xyz(sqn))
            start[name] = sqn
        for color in (chess.WHITE, chess.BLACK):
            name = piece_body_name(color, "Q", 1)       # the spare queen
            p = L.tray_slot(0 if color else 1, 0)
            add_piece(name, "queen", color, p)
            start[name] = None
    # ---- cameras / light ------------------------------------------------------------------------
    def cam(name, eye, look, fovy):
        eye, look = np.array(eye, float), np.array(look, float)
        z = eye - look
        z /= np.linalg.norm(z)
        x = np.cross([0, 0, 1], z)
        if np.linalg.norm(x) < 1e-6:
            x = np.array([1.0, 0, 0])
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        R = np.stack([x, y, z], 1)
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, R.flatten())
        W.add_camera(name=name, pos=list(eye), quat=list(q), fovy=fovy)

    cam("overhead", (0.116, 0.031, 0.392), (0.116, 0.220, -0.034), 74.9 * 0 + 45.5)
    cam("top", (0.0, 0.215, 0.62), (0.0, 0.2149, 0.0), 48)
    cam("view", (0.0, -0.20, 0.34), (0.0, 0.215, 0.02), 55)
    cam("view2", (0.46, 0.11, 0.26), (0.02, 0.2, 0.02), 45)
    # wrist camera: Kripner's fitted rig (src/robot/wrist_cam.py MOUNTS), rectified pinhole, MuJoCo axes
    from . import wristcam
    grip = next(b for b in spec.bodies if b.name == "gripper")
    wc = grip.add_camera(name="wrist")
    wc.pos = list(wristcam.W.mount_pose(wristcam.MOUNT)[:3, 3])
    Rm = wristcam.W.mount_pose(wristcam.MOUNT)[:3, :3] * np.array([1, -1, -1])
    qq = np.zeros(4)
    mujoco.mju_mat2Quat(qq, Rm.flatten())
    wc.quat = list(qq)
    wc.fovy = float(np.rad2deg(2 * np.arctan(np.tan(np.deg2rad(wristcam.W.CAM_HFOV) / 2) * 360 / 640)))
    W.add_light(name="sun", pos=[0.3, 0.0, 1.2], dir=[-0.2, 0.15, -1], diffuse=[0.85, 0.85, 0.85],
                specular=[0.15, 0.15, 0.15], castshadow=False)
    W.add_light(name="fill", pos=[-0.4, 0.1, 0.8], dir=[0.4, 0.1, -0.8], diffuse=[0.35, 0.35, 0.35],
                castshadow=False)
    spec.visual.global_.offwidth = max(cam_w, 1280)
    spec.visual.global_.offheight = max(cam_h, 720)
    model = spec.compile()
    meta = dict(layout=L, piece_start=start,
                arm_qadr=[model.joint(n).qposadr[0] for n in ARM_JOINTS + ["gripper"]],
                arm_vadr=[model.joint(n).dofadr[0] for n in ARM_JOINTS + ["gripper"]],
                act=[model.actuator(n).id for n in ARM_JOINTS + ["gripper"]])
    return model, meta
