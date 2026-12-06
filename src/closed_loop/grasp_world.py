"""MuJoCo contact world for the pick and the place: the real SO-101 gripper moved along the arm's TRUE TCP path, the pieces and the board.

Gripper: Jack's vendored model (ik_chess/assets/so101/so101.xml, Apache-2.0 from vla-chess): the `gripper` body (wrist-roll follower with the
fixed jaw, the wrist servo) welded to a kinematic (mocap) body that follows the TCP, and the moving jaw on its hinge, both with their 64 convex
collision parts. Geometry checked on the model: the TCP (gripper_frame_link, x = -7.9 mm in the gripper frame) lies ON the fixed pad's inner
face; the jaw tips reach 6-7 mm below the TCP; the pads are about 11 mm wide at the tip. Pieces: one free body each, a stack of convex
frustums from the piece's rendered radius profile, solid plastic. The board: a plane at z = 0 of B (metres, z up).

Contact and actuator parameters are Jack's twin's (ik_chess/scene.py) with the long rig's measured pad friction (calib/ik_real_long.json:
jaw_mu 0.8): jaw geoms friction [mu, 0.08, 0.002], condim 6, priority 1, solref 0.01; board solref 0.004, solimp 0.99 / 0.999 / 0.5 mm;
piece friction 0.6; elliptic cone, impratio 10, 5 noslip iterations, 2 ms step; the jaw is a position servo (kp 998, kv 2.73) with its
torque capped at 1 N.m.
"""
import os
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

PAD_POINT = np.array([-0.01229, -0.07917, -0.00016])   # moving-jaw body frame: its pad face (Jack's Motion._gap_tab)
FIXED_FACE_X = -0.0079                                  # gripper frame: the fixed pad's inner face (= the TCP's x)
BOARD_CONTACT = 'solref="0.004 1" solimp="0.99 0.999 0.0005 0.5 2"'


def _quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).flatten())
    return q


def _mat(q):
    # (mju_quat2Mat into T[:3, :3].reshape(-1) writes into a temporary copy and leaves T alone: always go through a flat buffer)
    m = np.zeros(9)
    mujoco.mju_quat2Mat(m, np.asarray(q, float))
    return m.reshape(3, 3)


def _fmt(v):
    return " ".join(f"{float(x):.7g}" for x in v)


def frustum(z0, z1, r0, r1, n=16):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    c, s = np.cos(a), np.sin(a)
    return np.r_[np.c_[r0 * c, r0 * s, np.full(n, z0)], np.c_[r1 * c, r1 * s, np.full(n, z1)]]


class JawWorld:
    """pieces: list of dict(xy=(x, y) m in B, z=base height m, prof_z=[band tops, m], prof_r=[band radii, m]); fallen pieces are left out.
    T_g_tcp: the TCP in the gripper frame (the URDF's gripper_frame_joint, as the arm model uses it)."""

    def __init__(self, so101_xml, T_g_tcp, pieces, jaw_mu=0.8, piece_mu=0.6, density=1150.0, torque=1.0, dt=0.002, bands=12, weld_tc=0.01,
                 jaw_stiff=True):
        self.T_g_tcp = np.asarray(T_g_tcp, float)
        root = ET.parse(so101_xml).getroot()
        root.find("compiler").set("meshdir", os.path.join(os.path.dirname(os.path.abspath(so101_xml)), "assets"))
        for tag in ("actuator", "keyframe", "contact", "equality", "tendon", "sensor"):
            for e in root.findall(tag):
                root.remove(e)
        opt = ET.SubElement(root, "option", timestep=str(dt), cone="elliptic", impratio="10", noslip_iterations="5")
        root.remove(opt)
        root.insert(1, opt)
        grip = root.find(".//body[@name='gripper']")
        for j in grip.findall("joint"):
            grip.remove(j)
        # the gripper is a free body held on the TCP target (a kinematic mocap body) by a stiff weld: a mocap body has no velocity, so
        # a gripper parented to it could not drag a piece by friction, and its infinite force would push a jaw through a crown instead of
        # stopping on it as the servo-held arm does. Gravity compensated (the arm holds it). Reference pose: mocap at the origin.
        self.T_tcp_g = np.linalg.inv(self.T_g_tcp)
        grip.set("pos", _fmt(self.T_tcp_g[:3, 3]))
        grip.set("quat", _fmt(_quat(self.T_tcp_g[:3, :3])))
        grip.set("childclass", "so101_new_calib")
        grip.set("gravcomp", "1")
        grip.find(".//body[@name='moving_jaw_so101_v1']").set("gravcomp", "1")
        grip.insert(0, ET.Element("freejoint", name="grip_free"))
        self.visuals = []                # (body name, mesh file, 4x4 in body, rgba) for rendering
        mats = {m.get("name"): [float(x) for x in m.get("rgba", "0.8 0.8 0.8 1").split()] for m in root.iter("material")}
        files = {}
        for me in root.find("asset").iter("mesh"):
            f = me.get("file")
            files[me.get("name") or os.path.splitext(os.path.basename(f))[0]] = f
        for body in (grip, grip.find(".//body[@name='moving_jaw_so101_v1']")):
            for g in body.findall("geom"):
                if g.get("class") == "collision":
                    g.set("friction", f"{jaw_mu} 0.08 0.002")
                    g.set("condim", "6")
                    g.set("priority", "1")
                    if jaw_stiff:                  # PLA pads on a hard piece: the board's stiff contact (Jack's 0.01 s let a pad sink 3-4 mm)
                        g.set("solref", "0.004 1")
                        g.set("solimp", "0.99 0.999 0.0005 0.5 2")
                    else:
                        g.set("solref", "0.01 1")
                elif g.get("class") == "visual":
                    T = np.eye(4)
                    T[:3, :3] = _mat(np.array([float(x) for x in g.get("quat", "1 0 0 0").split()]))
                    T[:3, 3] = [float(x) for x in g.get("pos", "0 0 0").split()]
                    self.visuals.append((body.get("name"), os.path.join(root.find("compiler").get("meshdir"), files[g.get("mesh")]), T,
                                         mats.get(g.get("material"), [0.8, 0.8, 0.8, 1])))
        wb = root.find("worldbody")
        for e in list(wb):
            wb.remove(e)
        ET.SubElement(wb, "geom", name="board", type="plane", size="1 1 0.01", friction="0.6 0.005 0.0001", priority="1",
                      solref="0.004 1", solimp="0.99 0.999 0.0005 0.5 2")
        tcp = ET.SubElement(wb, "body", name="tcp", mocap="true")
        ET.SubElement(tcp, "site", name="tcp_site", size="0.001")
        wb.append(grip)
        eq = ET.SubElement(root, "equality")
        ET.SubElement(eq, "weld", name="hold", body1="tcp", body2="gripper", solref=f"{weld_tc} 1", solimp="0.95 0.99 0.001")
        asset = root.find("asset")
        self.pieces = []
        for i, p in enumerate(pieces):
            if p.get("fallen"):
                continue
            zt, rr = np.asarray(p["prof_z"], float), np.asarray(p["prof_r"], float)
            k = max(1, len(zt) // bands)                 # merge k bands into one frustum (the widest radius of the group)
            n_ = len(zt) // k
            zt, rr = zt[k - 1::k][:n_], np.array([rr[j * k:(j + 1) * k].max() for j in range(n_)])
            b = ET.SubElement(wb, "body", name=f"p{i}", pos=_fmt([p["xy"][0], p["xy"][1], p["z"] + 0.0002]))
            ET.SubElement(b, "freejoint", name=f"p{i}_j")
            z0 = 0.0
            for j, (z1, r) in enumerate(zip(zt, rr)):
                r0 = rr[j - 1] if j else r
                r = max(r, 0.0015)
                r0 = max(r0, 0.0015)
                ET.SubElement(asset, "mesh", name=f"p{i}_m{j}", vertex=_fmt(frustum(z0, z1, r0, r).ravel()))
                ET.SubElement(b, "geom", type="mesh", mesh=f"p{i}_m{j}", density=str(density), friction=f"{piece_mu} 0.005 0.0001",
                              solref="0.004 1", contype="1", conaffinity="1", group="1")
                z0 = z1
            self.pieces.append(i)
        # pieces whose frustum stacks (the widest radius of each band: fatter than the mesh) already overlap where the scene put them
        # would be shot apart at the first step: those pairs do not collide with each other (they stand touching anyway)
        self.excluded = []
        ex = None
        for a_ in range(len(self.pieces)):
            for b_ in range(a_ + 1, len(self.pieces)):
                i, j = self.pieces[a_], self.pieces[b_]
                pi, pj = pieces[i], pieces[j]
                dist = float(np.hypot(pi["xy"][0] - pj["xy"][0], pi["xy"][1] - pj["xy"][1]))
                if dist > max(pi["prof_r"]) + max(pj["prof_r"]):
                    continue
                zz = np.linspace(0, min(max(pi["prof_z"]), max(pj["prof_z"])), 40)
                ri = np.interp(zz, pi["prof_z"], pi["prof_r"])
                rj = np.interp(zz, pj["prof_z"], pj["prof_r"])
                if (ri + rj + 0.0005 > dist).any():
                    if ex is None:
                        ex = ET.SubElement(root, "contact")
                    ET.SubElement(ex, "exclude", body1=f"p{i}", body2=f"p{j}")
                    self.excluded.append((i, j))
        act = ET.SubElement(root, "actuator")
        ET.SubElement(act, "position", name="jaw", joint="gripper", kp="998.22", kv="2.731", forcerange=f"{-torque} {torque}",
                      ctrlrange="-0.17453 1.7453")
        ET.SubElement(root, "size", memory="64M")
        self.xml = ET.tostring(root, encoding="unicode")
        self.m = mujoco.MjModel.from_xml_string(self.xml)
        self.d = mujoco.MjData(self.m)
        self.gb, self.jb = self.m.body("gripper").id, self.m.body("moving_jaw_so101_v1").id
        self.ja = self.m.joint("gripper").qposadr[0]
        self.ga = self.m.joint("grip_free").qposadr[0]
        self.gv = self.m.joint("grip_free").dofadr[0]
        self.pb = {i: self.m.body(f"p{i}").id for i in self.pieces}
        self.bp = {b: i for i, b in self.pb.items()}
        self.watch = None                          # a dict: record what touches the pieces while the world steps (see _note)
        self.mocap = self.m.body("tcp").mocapid[0]
        mujoco.mj_kinematics(self.m, self.d)       # body poses are zero until computed (the pieces' start poses are read from them); kinematics
        # only: a full forward pass here would also collide the gripper, still at its XML pose among the pieces (arena overflow warning)
        self.t = 0.0
        self._gap_table()

    # ---------------------------------------------------------------- the jaw
    def _gap_table(self):
        d = mujoco.MjData(self.m)
        self._qa = np.linspace(-0.17, 1.74, 160)
        gg = []
        for q in self._qa:
            d.qpos[self.ja] = q
            mujoco.mj_kinematics(self.m, d)
            pad = d.xpos[self.jb] + d.xmat[self.jb].reshape(3, 3) @ PAD_POINT
            gg.append((d.xmat[self.gb].reshape(3, 3).T @ (pad - d.xpos[self.gb]))[0] - FIXED_FACE_X)
        self._gg = np.array(gg)

    def q_for_gap(self, gap):
        return float(np.interp(gap, self._gg, self._qa))

    def gap_of(self, q):
        return float(np.interp(q, self._qa, self._gg))

    def jaw_q(self):
        return float(self.d.qpos[self.ja])

    def gap(self):
        return self.gap_of(self.jaw_q())

    # ---------------------------------------------------------------- motion
    def tcp_T(self):
        T = np.eye(4)
        T[:3, :3] = _mat(self.d.mocap_quat[self.mocap])
        T[:3, 3] = self.d.mocap_pos[self.mocap]
        return T

    def tcp_actual(self):
        """Where the TCP really is (the weld gives a little when the jaw pushes on something)."""
        return self.gripper_T() @ self.T_g_tcp

    def reset(self, T_tcp, jaw_q):
        """Teleport the gripper (above everything) with the jaw at jaw_q, let the pieces settle."""
        self.d.mocap_pos[self.mocap] = T_tcp[:3, 3]
        self.d.mocap_quat[self.mocap] = _quat(T_tcp[:3, :3])
        Tg = T_tcp @ self.T_tcp_g
        self.d.qpos[self.ga:self.ga + 3] = Tg[:3, 3]
        self.d.qpos[self.ga + 3:self.ga + 7] = _quat(Tg[:3, :3])
        self.d.qvel[self.gv:self.gv + 6] = 0.0
        self.d.qpos[self.ja] = jaw_q
        self.d.ctrl[0] = jaw_q
        mujoco.mj_forward(self.m, self.d)
        self.run(0.3)

    def _step(self):
        mujoco.mj_step(self.m, self.d)
        if self.watch is not None:
            self._note()

    def _note(self):
        """Diagnosis only (watch is a dict): every contact of a piece with anything but the board, by (piece, other body, its geom):
        [steps in contact, time of the first, the point at the first touch in the TCP frame (mm), its height over the board (mm)]."""
        m, d = self.m, self.d
        Ti = None
        for c in d.contact[: d.ncon]:
            b1, b2 = int(m.geom_bodyid[c.geom1]), int(m.geom_bodyid[c.geom2])
            for b, o, g in ((b1, b2, int(c.geom2)), (b2, b1, int(c.geom1))):
                i = self.bp.get(b)
                if i is None or o == 0:
                    continue
                key = (i, m.body(o).name, g)
                e = self.watch.get(key)
                if e is None:
                    if Ti is None:
                        Ti = np.linalg.inv(self.tcp_actual())
                    p = Ti @ np.r_[c.pos, 1.0]
                    self.watch[key] = [1, round(self.t, 3), np.round(p[:3] * 1000, 1).tolist(), round(float(c.pos[2]) * 1000, 1)]
                else:
                    e[0] += 1

    def run(self, sec, cb=None):
        n = max(1, int(round(sec / self.m.opt.timestep)))
        for _ in range(n):
            self._step()
            if cb is not None:
                cb()
        self.t += n * self.m.opt.timestep

    def move(self, T_tcp, speed=0.04, wspeed=0.8, min_sec=0.04):
        """Carry the gripper to T_tcp along a straight line (slerped orientation) at the given speeds (m/s, rad/s), stepping the physics."""
        T0 = self.tcp_T()
        q0, q1 = _quat(T0[:3, :3]), _quat(T_tcp[:3, :3])
        if np.dot(q0, q1) < 0:
            q1 = -q1
        dist = float(np.linalg.norm(T_tcp[:3, 3] - T0[:3, 3]))
        ang = 2 * np.arccos(min(1.0, abs(float(np.dot(q0, q1)))))
        sec = max(min_sec, dist / speed, ang / wspeed)
        n = max(1, int(round(sec / self.m.opt.timestep)))
        for k in range(1, n + 1):
            u = k / n
            u = u * u * (3 - 2 * u)              # smooth start and stop
            self.d.mocap_pos[self.mocap] = (1 - u) * T0[:3, 3] + u * T_tcp[:3, 3]
            self.d.mocap_quat[self.mocap] = slerp(q0, q1, u)
            self._step()
        self.t += n * self.m.opt.timestep
        return sec

    def jaw_to(self, q, sec=0.6, hold=0.3):
        """Ramp the jaw command to q over sec, then hold; returns the jaw angle at the end."""
        c0 = float(self.d.ctrl[0])
        n = max(1, int(round(sec / self.m.opt.timestep)))
        for k in range(1, n + 1):
            self.d.ctrl[0] = c0 + (q - c0) * k / n
            self._step()
        self.t += n * self.m.opt.timestep
        self.run(hold)
        return self.jaw_q()

    # ---------------------------------------------------------------- state
    def piece_T(self, i):
        b = self.pb[i]
        T = np.eye(4)
        T[:3, :3] = self.d.xmat[b].reshape(3, 3)
        T[:3, 3] = self.d.xpos[b]
        return T

    def touch(self, i):
        """Where the jaws touch piece i now, in the TCP frame (mm): per jaw the contact count and the range of x (toward the moving
        jaw) and of the height above the TCP; and the deepest penetration."""
        m, d = self.m, self.d
        Ti = np.linalg.inv(self.tcp_actual())
        out = {}
        for k in range(d.ncon):
            c = d.contact[k]
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if self.pb[i] not in (b1, b2):
                continue
            o = b2 if b1 == self.pb[i] else b1
            name = "fixed" if o == self.gb else ("moving" if o == self.jb else None)
            if name is None:
                continue
            p = Ti @ np.r_[c.pos, 1.0]
            out.setdefault(name, []).append((-p[0] * 1000, p[1] * 1000, -p[2] * 1000, -c.dist * 1000))
        res = {}
        for name, L in out.items():
            A = np.array(L)
            res[name] = {"n": len(L), "x": [round(float(A[:, 0].min()), 1), round(float(A[:, 0].max()), 1)],
                         "h": [round(float(A[:, 2].min()), 1), round(float(A[:, 2].max()), 1)], "pen": round(float(A[:, 3].max()), 2)}
        return res

    def gripper_T(self):
        T = np.eye(4)
        T[:3, :3] = self.d.xmat[self.gb].reshape(3, 3)
        T[:3, 3] = self.d.xpos[self.gb]
        return T

    def visual_poses(self):
        """(mesh file, 4x4 world pose of the mesh file's frame, rgba) for every visual part of the gripper, for the renderer."""
        out = []
        for body, f, T_b, rgba in self.visuals:
            b = self.m.body(body).id
            Tw = np.eye(4)
            Tw[:3, :3] = self.d.xmat[b].reshape(3, 3)
            Tw[:3, 3] = self.d.xpos[b]
            out.append((f, Tw @ T_b, rgba))
        return out

    def contacts(self, i):
        """Bodies touching piece i (names), and whether a jaw touches it."""
        b = self.pb[i]
        names = set()
        for c in self.d.contact[: self.d.ncon]:
            b1, b2 = self.m.geom_bodyid[c.geom1], self.m.geom_bodyid[c.geom2]
            if b in (b1, b2):
                o = b2 if b1 == b else b1
                names.add(self.m.body(o).name if o else "board")
        return names


def slerp(q0, q1, u):
    c = float(np.clip(np.dot(q0, q1), -1, 1))
    if c > 0.9995:
        q = (1 - u) * q0 + u * q1
    else:
        a = np.arccos(c)
        q = (np.sin((1 - u) * a) * q0 + np.sin(u * a) * q1) / np.sin(a)
    return q / np.linalg.norm(q)


def tilt_deg(T):
    return float(np.degrees(np.arccos(np.clip(T[2, 2], -1, 1))))


class JawShape:
    """The jaws' horizontal outline per height band, from the same collision parts, for planning (heading and opening choice): in the
    gripper axes relative to the TCP (x toward the moving jaw, y along the pads), for bands dz above the TCP: the fixed jaw's box and the
    moving jaw's box at a given opening. Boxes (x0, x1, y0, y1), metres."""

    def __init__(self, so101_xml, dz_edges=(-0.008, -0.002, 0.006, 0.016, 0.028, 0.042, 0.060)):
        W = JawWorld(so101_xml, np.eye(4), [])
        self.W, self.edges = W, np.asarray(dz_edges)
        self.fixed = self._boxes(W.gb, W.jaw_q())

    def _verts(self, body, q):
        """Collision vertices of `body` with the jaw at angle q, in the gripper axes relative to the TCP point."""
        W = self.W
        d = mujoco.MjData(W.m)
        d.qpos[W.ja] = q
        mujoco.mj_kinematics(W.m, d)
        out = []
        for g in range(W.m.ngeom):
            if W.m.geom_bodyid[g] != body or W.m.geom_contype[g] == 0 or W.m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            mid = W.m.geom_dataid[g]
            v = W.m.mesh_vert[W.m.mesh_vertadr[mid]:W.m.mesh_vertadr[mid] + W.m.mesh_vertnum[mid]]
            out.append(d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)
        P = np.vstack(out)
        L = (P - d.xpos[W.gb]) @ d.xmat[W.gb].reshape(3, 3)
        return L - np.array([FIXED_FACE_X, -0.000218, -0.0981274])      # z: height above the TCP (the fingers point along -z)

    def _boxes(self, body, q):
        L = self._verts(body, q)
        out = []
        for a, b in zip(self.edges[:-1], self.edges[1:]):
            s = L[(L[:, 2] >= a) & (L[:, 2] < b)]
            out.append((s[:, 0].min(), s[:, 0].max(), s[:, 1].min(), s[:, 1].max()) if len(s) else None)
        return out

    def moving(self, gap):
        return self._boxes(self.W.jb, self.W.q_for_gap(gap))

    def bands(self):
        return list(zip(self.edges[:-1], self.edges[1:]))
