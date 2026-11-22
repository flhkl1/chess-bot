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
from .geometry import DEFAULT, PIECE_SETS, Layout, PIECE_NAMES

ASSETS = Path(__file__).resolve().parent / "assets" / "so101"
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
JOINT_RANGE = {"shoulder_pan": (-1.91986, 1.91986), "shoulder_lift": (-1.74533, 1.74533),
               "elbow_flex": (-1.69, 1.69), "wrist_flex": (-1.65806, 1.65806),
               "wrist_roll": (-2.74385, 2.84121)}   # the URDF's limits
TIMESTEP = 0.002
ARM_RAISE = 0.0055        # default only: the scene uses Layout.arm_raise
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


STYLES = {   # board colours (rgba); `slab` is the frame
    "walnut": dict(light=[0.90, 0.80, 0.62, 1], dark=[0.42, 0.27, 0.16, 1], slab=[0.36, 0.24, 0.15, 1]),
    "green": dict(light=[0.93, 0.93, 0.80, 1], dark=[0.33, 0.50, 0.33, 1], slab=[0.20, 0.30, 0.20, 1]),
    "blue": dict(light=[0.85, 0.88, 0.92, 1], dark=[0.35, 0.45, 0.62, 1], slab=[0.22, 0.28, 0.40, 1]),
    "grey": dict(light=[0.80, 0.80, 0.78, 1], dark=[0.40, 0.40, 0.42, 1], slab=[0.15, 0.15, 0.16, 1]),
}


def _camera(W, name, eye, look, fovy):
    eye, look = np.array(eye, float), np.array(look, float)
    z = eye - look
    z /= np.linalg.norm(z)
    x = np.cross([0, 0, 1], z)
    if np.linalg.norm(x) < 1e-6:
        x = np.array([1.0, 0, 0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.stack([x, y, z], 1).flatten())
    W.add_camera(name=name, pos=list(eye), quat=list(q), fovy=fovy)


def _tweak_arm(child, layout=None):
    spec = child
    for body in ("moving_jaw_so101_v1", "gripper"):
        b = next(bb for bb in spec.bodies if bb.name == body)
        for gm in b.geoms:
            if gm.contype or gm.conaffinity:       # foam-like jaws (high friction, soft, condim 6, priority 1)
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
    from . import wristcam
    grip = next(b for b in spec.bodies if b.name == "gripper")
    wc = grip.add_camera(name="wrist")
    wc.pos = list(wristcam.W.mount_pose(wristcam.MOUNT)[:3, 3])
    Rm = wristcam.W.mount_pose(wristcam.MOUNT)[:3, :3] * np.array([1, -1, -1])
    qq = np.zeros(4)
    mujoco.mju_mat2Quat(qq, Rm.flatten())
    wc.quat = list(qq)
    wc.fovy = float(np.rad2deg(2 * np.arctan(np.tan(np.deg2rad(wristcam.W.CAM_HFOV) / 2) * 360 / 640)))
    # solids that stick out of the gripper (the real wrist camera's housing and bracket), names r<k>_wristmount_<i>: no
    # contacts in the twin's PHYSICS (the box pushed the queen held in the jaws out of place, so every queen move failed
    # verify_target) and no mass; motion.Clearance checks them like gripper geoms (pieces, board, the arm itself)
    for i, g in enumerate(getattr(layout, "wrist_geoms", ()) or ()):
        kw = dict(name=f"wristmount_{i}", contype=0, conaffinity=0, density=0, rgba=[0.95, 0.95, 0.92, 1], group=1)
        if g[0] == "box":
            grip.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, pos=list(g[1]), quat=list(g[2]), size=list(g[3]), **kw)
        elif g[0] == "capsule":
            grip.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=list(g[1]), size=[g[2], 0, 0], **kw)


def build(layout: Layout = DEFAULT, cam_w=640, cam_h=360, with_pieces=True, arm="stock", style="walnut"):
    """-> (MjModel, meta). One arm per entry of layout.robots (names prefixed r0_, r1_). meta['piece_start'] maps body
    name -> start square | None; meta['robots'][k] has the joint/actuator/body ids of robot k."""
    spec = mujoco.MjSpec()
    spec.option.timestep = TIMESTEP
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10.0
    W = spec.worldbody
    L = layout
    for k, (rx, ry, ryaw) in enumerate(L.robots):
        child = mujoco.MjSpec.from_file(str(arm_xml(arm)))
        _tweak_arm(child, L)
        cb = next(b for b in child.bodies if b.name == "base")
        fr = W.add_frame(pos=[rx, ry, L.arm_raise], quat=_quat_z(np.pi / 2 + np.deg2rad(ryaw)))
        fr.attach_body(cb, f"r{k}_", "")
    spec.add_material(name="m_floor", rgba=[0.55, 0.52, 0.47, 1])
    W.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, 0.1], material="m_floor")
    # ---- board -----------------------------------------------------------------------------
    st = STYLES[style]
    half = 4 * L.square + L.border
    spec.add_material(name="m_slab", rgba=st["slab"])
    spec.add_material(name="m_light", rgba=st["light"])
    spec.add_material(name="m_dark", rgba=st["dark"])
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
    for i, (cx, cy, hx, hy) in enumerate(L.tray_rects()):
        W.add_geom(name=f"tray{i}", type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, L.board_thick / 2],
                   pos=[cx, cy, L.board_thick / 2], material="m_tray", priority=1, friction=[0.6, 0.005, 0.0001])
    for k in range(len(L.robots)):
        for idx, p in enumerate(L.tray_slots(k)):
            W.add_geom(name=f"slot{k}_{idx}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.4 * L.tray_pitch, 0.0003, 0],
                       pos=[p[0], p[1], L.board_thick + 0.0003], material="m_slot", contype=0, conaffinity=0)
    # ---- clock ---------------------------------------------------------------------------------
    cx, cy = L.clock_center
    sx, sy, sz = L.clock_size
    cq = _quat_z(np.deg2rad(L.clock_yaw_deg))
    spec.add_material(name="m_clock", rgba=[0.08, 0.08, 0.09, 1])
    spec.add_material(name="m_btn_w", rgba=[0.92, 0.92, 0.9, 1])
    spec.add_material(name="m_btn_b", rgba=[0.15, 0.15, 0.15, 1])
    ry = np.deg2rad(L.clock_yaw_deg)
    Rc = np.array([[np.cos(ry), -np.sin(ry)], [np.sin(ry), np.cos(ry)]])
    ckb = W.add_body(name="clock", pos=[0, 0, 0])
    ckb.add_geom(name="clock_body", type=mujoco.mjtGeom.mjGEOM_BOX, size=[sx / 2, sy / 2, sz / 2], quat=cq,
                 pos=[cx, cy, sz / 2], material="m_clock", priority=1)
    fp = Rc @ np.array([0.0, sy / 2 - 0.006])
    W.add_geom(name="clock_face", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.012, 0.004, 0.0005], quat=cq,
               pos=[cx + fp[0], cy + fp[1], sz + 0.0006], material="m_btn_w", contype=0, conaffinity=0)
    bh = L.button_half
    for who, mat in (("w", "m_btn_w"), ("b", "m_btn_b")):
        bp = Rc @ np.array([-L.button_dx if who == "w" else L.button_dx, 0.0])
        body = W.add_body(name=f"btn_{who}", pos=[cx + bp[0], cy + bp[1], sz], quat=cq)
        body.add_joint(name=f"btn_{who}_j", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1],
                       range=[-L.button_travel, 0], stiffness=250, damping=3.0, ref=0)
        body.add_geom(name=f"btn_{who}_g", type=mujoco.mjtGeom.mjGEOM_BOX,
                      size=[bh, bh, L.button_protrude / 2], pos=[0, 0, L.button_protrude / 2], material=mat, mass=0.01,
                      priority=1, friction=[1.0, 0.005, 0.0001])
        spec.add_exclude(name=f"ex_{who}", bodyname1="clock", bodyname2=f"btn_{who}")
    # ---- pieces ---------------------------------------------------------------------------------
    start = {}
    if with_pieces:
        pset = L.piece_set
        PR = PIECE_SETS[pset]
        meshes = P.write_meshes(CACHE, L.piece_scale, pset)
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
        for sq, pc in chess.Board().piece_map().items():
            L_ = PIECE_NAMES[pc.symbol().upper()]
            let = pc.symbol().upper()
            k = counts.get((pc.color, let), 0)
            counts[(pc.color, let)] = k + 1
            name = piece_body_name(pc.color, let, k)
            sqn = chess.square_name(sq)
            add_piece(name, L_, pc.color, L.square_xyz(sqn))
            start[name] = sqn
        for color in (chess.WHITE, chess.BLACK):
            name = piece_body_name(color, "Q", 1)       # the spare queen, slot 0 of its robot's tray
            rk, si = L.spare_slot(color)
            add_piece(name, "queen", color, L.tray_slot(rk, si))
            start[name] = None
    # ---- cameras / light ------------------------------------------------------------------------
    c0 = np.array([L.center[0], L.center[1], 0.0])
    # robot-side obliquely-looking "overhead" camera (66 deg elevation, as on the real rig) and the diagonal camera,
    # both placed relative to the board centre
    _camera(W, "overhead", c0 + [0.116, -0.207, 0.392], c0 + [0.116, -0.018, -0.034], 45.5)
    _camera(W, "diag", c0 + [0.46, -0.13, 0.26], c0 + [0.02, -0.04, 0.02], 45)
    _camera(W, "top", c0 + [0.0, 0.0, 0.62], c0 + [0.0, 0.0001, 0.0], 48)
    _camera(W, "view", c0 + [0.0, -0.45, 0.34], c0 + [0.0, 0.0, 0.02], 55)
    _camera(W, "view2", c0 + [0.46, -0.13, 0.26], c0 + [0.02, -0.04, 0.02], 45)
    _camera(W, "threeq", c0 + [0.50, -0.50, 0.42], c0 + [0.0, 0.0, 0.03], 52)
    W.add_light(name="sun", pos=[0.3, 0.0, 1.2], dir=[-0.2, 0.15, -1], diffuse=[0.85, 0.85, 0.85],
                specular=[0.15, 0.15, 0.15], castshadow=False)
    W.add_light(name="fill", pos=[-0.4, 0.1, 0.8], dir=[0.4, 0.1, -0.8], diffuse=[0.35, 0.35, 0.35],
                castshadow=False)
    spec.visual.global_.offwidth = max(cam_w, 1280)
    spec.visual.global_.offheight = max(cam_h, 720)
    model = spec.compile()
    robots = []
    for k in range(len(L.robots)):
        pf = f"r{k}_"
        names = ARM_JOINTS + ["gripper"]
        robots.append(dict(prefix=pf, qadr=[model.joint(pf + n).qposadr[0] for n in names],
                           vadr=[model.joint(pf + n).dofadr[0] for n in names],
                           act=[model.actuator(pf + n).id for n in names],
                           gbody=model.body(pf + "gripper").id, jbody=model.body(pf + "moving_jaw_so101_v1").id,
                           site=model.site(pf + "gripperframe").id, base=model.body(pf + "base").id,
                           shoulder=model.body(pf + "shoulder").id, cam=pf + "wrist"))
    meta = dict(layout=L, piece_start=start, robots=robots, arm=arm)
    return model, meta
