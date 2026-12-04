"""Resting (parking) pose of the arms: evaluation of a pose pair against hard constraints and costs.

Hard constraints (all must hold with BOTH robots parked):
  * (WAIVED by the user, 2026-11-23: a resting arm may hide the camera's view of the board; the occlusion is still MEASURED and reported, and fails a pose only with evaluate(..., view_required=True))
    zero occlusion of the board + border + piece volume in the overhead (and diagonal) camera  (imaging.BorderOcclusion)
  * joint limits (lift >= -58 deg: the spring post), no self-collision, >= CLEAR_MIN from board, pieces, clock, trays, the other robot,
    and the camera stand (pole + lens, modelled here: the stand is not in the MJCF scene)
  * power-loss safe: with the actuators off (limp servos), the spring tendon, joint damping and friction, the arm settles without
    touching the board, pieces, clock, trays or the other robot, at friction = 0 and at the model's joint friction.
Costs: highest point, holding torque (sum |tau| / stall and the worst joint, gravity + shoulder spring), smooth trip time to the
near-rank ready pose.

The shoulder spring is not in the IK scene (position control: it does not change tracking), so it is added here as a torque on
shoulder_lift: both anchors sit on bodies after the pan joint (`shoulder`, `upper_arm`), so the tendon's only generalised force is on
the lift, a 1-D function of the lift angle, tabulated from a MuJoCo spatial tendon with the arm agent's anchors and the spec of
the user's measured force law (spring_law.py: 0.335 N/mm, 3.1 N initial tension, pull starts at 73.8 mm pin-centre distance; measured 2026-12-02)."""
from __future__ import annotations

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import chess
import mujoco
import numpy as np

from .arm import STALL
from .geometry import layout_for
from . import spring_law
from .scene import arm_xml
from .world import SimWorld

ARMS_DIR = Path(__file__).resolve().parents[2] / "src" / "robot" / "arms"
BEHIND, ABOVE, B_ALONG, C_OFF = 0.110, 0.040, 0.058, 0.025   # spring anchors (spring_validate.py)
LIFT_SOFT = -0.995                                       # rad (-57.0 deg): the IK sim's lift limit for the long arm (scene.LIFT_LIMIT_LONG), stricter than the -58 deg soft limit of the spring post
LIFT_HARD = np.deg2rad(-60.0)                            # mechanical stop (no software limit without power)
CLEAR_MIN = 0.030
FLOOR_MIN = 0.012                                        # lowest arm point (above the base) at least this high above the table
POLE_R, LENS_R = 0.015, 0.030                            # camera stand: vertical pole (radius) up to the lens (sphere)
VMAX = np.array([3.0, 2.2, 2.6, 3.4, 3.4])               # rad/s joint speed limits used by the planner (arm.Servo.run)


def gap_for(border_mm, square_mm=None):
    """recommended_gap(border[, square]) of src/robot/arms/layout.py (the square argument exists on newer versions of the rule)."""
    sys.path.insert(0, str(ARMS_DIR))
    import layout as arm_layout
    try:
        return arm_layout.recommended_gap(border_mm, square_mm) / 1000.0
    except TypeError:
        return arm_layout.recommended_gap(border_mm) / 1000.0


def make_world(arm="long", square=0.057, border=0.025, gap=None, seed=3, two_robots=True):
    """Two-robot SimWorld; gap = pan axis to playing-area distance (default: the arm agent's recommended_gap(border))."""
    if gap is None:
        gap = gap_for(border * 1000, square * 1000)
    L = layout_for(square, arm, near_gap=gap, border=border, two_robots=two_robots)
    w = SimWorld(L, seed=seed, arm=arm)
    w.setup(chess.Board())
    return w


# ---------------------------------------------------------------- shoulder spring (1-D torque table on shoulder_lift) --------------
class Spring:
    def __init__(self, arm="long", tendons=None, xml=None):
        path = Path(xml) if xml else arm_xml(arm)
        self.tendons = spring_law.TENDONS if tendons is None else tendons
        txt = path.read_text()
        root = ET.fromstring(txt)
        m0 = mujoco.MjModel.from_xml_string(txt)
        d0 = mujoco.MjData(m0)
        mujoco.mj_forward(m0, d0)
        S = d0.xpos[m0.body("upper_arm").id].copy()
        Aw, Bw = S + [-BEHIND, 0, ABOVE], S + [-C_OFF, 0, B_ALONG]

        def loc(body, P):
            return d0.xmat[m0.body(body).id].reshape(3, 3).T @ (P - d0.xpos[m0.body(body).id])

        for b in root.iter("body"):
            if b.get("name") == "shoulder":
                ET.SubElement(b, "site", name="spring_base", pos=" ".join(f"{v:.6f}" for v in loc("shoulder", Aw)), size="0.003")
            if b.get("name") == "upper_arm":
                ET.SubElement(b, "site", name="spring_arm", pos=" ".join(f"{v:.6f}" for v in loc("upper_arm", Bw)), size="0.003")
        tens = ET.SubElement(root, "tendon")
        for i, (k, (lo, hi)) in enumerate(self.tendons):
            t = ET.SubElement(tens, "spatial", name=f"sp{i}", stiffness=str(k), springlength=f"{lo} {hi}")
            ET.SubElement(t, "site", site="spring_base")
            ET.SubElement(t, "site", site="spring_arm")
        m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
        m.dof_damping[:] = 0
        m.dof_frictionloss[:] = 0
        d = mujoco.MjData(m)
        dof, adr = m.joint("shoulder_lift").dofadr[0], m.joint("shoulder_lift").qposadr[0]
        self.q = np.linspace(-1.2, 1.9, 1241)       # 2.5 mrad: the initial-tension ramp (1 mm of tendon) spans about 10 mrad of lift
        tau, ln = [], []
        for v in self.q:
            d.qpos[:] = 0
            d.qpos[adr] = v
            mujoco.mj_forward(m, d)
            tau.append(d.qfrc_passive[dof])
            ln.append(d.ten_length[0])
        self.tau, self.length = np.array(tau), np.array(ln)

    def torque(self, lift):
        return np.interp(lift, self.q, self.tau)

    def tendon(self, lift):
        L = float(np.interp(lift, self.q, self.length))
        return L, spring_law.force_sim(L, self.tendons)


# ---------------------------------------------------------------- arm geometry helpers -------------------------------------------
def _tree(m, root):
    out = set()
    for b in range(m.nbody):
        x = b
        while x > 0:
            if x == root:
                out.add(b)
                break
            x = m.body_parentid[x]
    return out


class Geo:
    """Per-world index of arm geoms (all, and collidable), obstacle geoms, mesh vertices."""

    def __init__(self, w):
        self.w, m = w, w.m
        self.rb = w.meta["robots"]
        self.body_of = [_tree(m, r["base"]) for r in self.rb]
        gb = m.geom_bodyid
        self.arm_all = [np.array([g for g in range(m.ngeom) if gb[g] in t and m.geom_dataid[g] >= 0 or (gb[g] in t and m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH)]) for t in self.body_of]
        collidable = (m.geom_contype | m.geom_conaffinity) != 0
        self.arm_col = [np.array([g for g in range(m.ngeom) if gb[g] in t and collidable[g]]) for t in self.body_of]
        piece_bodies = set(w.bid.values())
        self.obst = []
        for k in range(len(self.rb)):
            o = []
            for g in range(m.ngeom):
                b = gb[g]
                if not collidable[g] or m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE or b in self.body_of[k]:
                    continue
                o.append(g)
            self.obst.append(np.array(o))
        names = {}
        for g in range(m.ngeom):
            b = gb[g]
            nm = m.body(b).name
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_PLANE:
                names[g] = "floor"
            elif b in piece_bodies:
                names[g] = "piece"
            elif nm == "board":
                names[g] = "board"
            elif nm == "clock" or nm.startswith("btn_"):
                names[g] = "clock"
            elif nm == "world" and (m.geom(g).name or "").startswith("tray"):
                names[g] = "tray"
            elif any(b in t for t in self.body_of):
                names[g] = "robot%d" % [i for i, t in enumerate(self.body_of) if b in t][0]
            else:
                names[g] = "other"
        self.cls = names
        # arm mesh vertices (subsampled) per robot, in the geom frame
        self.verts = []
        for k in range(len(self.rb)):
            vs = []
            for g in self.arm_all[k]:
                if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                    a, n = m.mesh_vertadr[m.geom_dataid[g]], m.mesh_vertnum[m.geom_dataid[g]]
                    v = m.mesh_vert[a:a + n][:: max(1, n // 400)]
                else:
                    s = m.geom_size[g]
                    v = np.array([[x, y, z] for x in (-s[0], s[0]) for y in (-s[1], s[1]) for z in (-s[2], s[2])])
                vs.append((g, v))
            self.verts.append(vs)

    def points(self, k, d=None):
        d = d or self.w.d
        out = [d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T for g, v in self.verts[k]]
        return np.vstack(out)

    def zmin(self, k, d=None):
        """Lowest z of the arm above the base (floor clearance of the parked arm; the base itself stands on the table)."""
        d = d or self.w.d
        base = self.rb[k]["base"]
        zs = [(d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)[:, 2].min() for g, v in self.verts[k] if self.w.m.geom_bodyid[g] != base]
        return float(min(zs))

    def col_points(self, k, d=None):
        d = d or self.w.d
        m = self.w.m
        out = []
        for g, v in self.verts[k]:
            if (m.geom_contype[g] | m.geom_conaffinity[g]) != 0:
                out.append(d.geom_xpos[g] + v @ d.geom_xmat[g].reshape(3, 3).T)
        return np.vstack(out)


def set_poses(w, qs):
    for k, q in enumerate(qs):
        w.servos[k].set_pose(q)
    mujoco.mj_forward(w.m, w.d)


# ---------------------------------------------------------------- metrics ---------------------------------------------------------
def height(geo, k):
    return float(geo.points(k)[:, 2].max())


def radius(w, geo, k):
    """Largest horizontal distance of any arm point from the robot's pan axis (footprint of the parked arm), metres."""
    P = geo.points(k)
    return float(np.linalg.norm(P[:, :2] - w.L.robot_pan_axis(k), axis=1).max())


def hold_torque(w, k, spring):
    """Servo torque (5 joints) to hold the current pose still: gravity bias minus the spring torque on the lift."""
    rb = w.meta["robots"][k]
    tau = np.array([w.d.qfrc_bias[v] for v in rb["vadr"][:5]])
    if w.m.ntendon:                       # the scene already carries the spring tendon (scene._add_spring): its force is in qfrc_passive
        tau -= np.array([w.d.qfrc_passive[v] for v in rb["vadr"][:5]])
    else:
        tau[1] -= spring.torque(w.d.qpos[rb["qadr"][1]])
    return tau


def self_collision(w, k, geo):
    """True when a robot-k geom penetrates another robot-k geom (parent/child pairs are excluded by MuJoCo)."""
    m, d = w.m, w.d
    mine = set(geo.arm_col[k].tolist())
    for i in range(d.ncon):
        c = d.contact[i]
        if c.geom1 in mine and c.geom2 in mine and c.dist < 0.0:
            return True
    return False


def clearance(w, k, geo, distmax=0.08):
    """-> (min distance to obstacles, class of the nearest, min distance to the camera stand). Obstacles: board, pieces, clock, trays, the other robot."""
    m, d = w.m, w.d
    ag = geo.arm_col[k]
    og = geo.obst[k]
    best, cls = distmax, None
    fromto = np.zeros(6)
    pa, ra = d.geom_xpos[ag], m.geom_rbound[ag]
    po, ro = d.geom_xpos[og], m.geom_rbound[og]
    dm = np.linalg.norm(pa[:, None, :] - po[None, :, :], axis=2) - ra[:, None] - ro[None, :]
    for i, j in zip(*np.nonzero(dm < distmax)):
        if m.geom_rbound[og[j]] == 0:       # planes / unbounded: use a large radius check below
            pass
        dist = mujoco.mj_geomDistance(m, d, int(ag[i]), int(og[j]), distmax, fromto)
        if dist < best:
            best, cls = dist, geo.cls[int(og[j])]
    return best, cls


def housing_geoms(w, geo, k):
    """Arm geoms of the PAN-INVARIANT housings: the base and the shoulder (pan) body. Their pose depends only on the pan angle and the layout, never on lift,
    elbow, wrist or gripper (test_rest_gate.py). Issue #113: at pan 0 the shoulder is 29.44 mm from the board slab at the recommended 100 mm gap / 25 mm border,
    the same clearance every normal move toward the centre files has during play, so it is gated at the motion gate, not the 30 mm rest margin."""
    rb = geo.rb[k]
    bodies = {rb["base"], rb["shoulder"]}
    return [int(g) for g in geo.arm_col[k] if w.m.geom_bodyid[g] in bodies]


def clearance_scoped(w, k, geo, distmax=0.08):
    """-> (min distance of every OTHER (arm geom, obstacle) pair, class of the nearest, min distance housing-vs-board). The only pair class taken out of the
    first number is housing x board; every link that moves with lift/elbow/wrist/gripper keeps the full rest margin against the board too."""
    m, d = w.m, w.d
    hs = set(housing_geoms(w, geo, k))
    best, cls, hb = distmax, None, distmax
    fromto = np.zeros(6)
    for g in geo.arm_col[k]:
        for o in geo.obst[k]:
            c = geo.cls[int(o)]
            dist = mujoco.mj_geomDistance(m, d, int(g), int(o), distmax, fromto)
            if int(g) in hs and c == "board":
                hb = min(hb, dist)
            elif dist < best:
                best, cls = dist, c
    return best, cls, hb


def stand_clearance(w, geo, k):
    """Distance from the arm's collision geometry to the camera stand (capsule pole + lens sphere), metres."""
    cid = w.m.camera("overhead").id
    lens = w.d.cam_xpos[cid].copy()
    P = geo.col_points(k)
    dp = np.linalg.norm(P[:, :2] - lens[:2], axis=1)
    on_pole = P[:, 2] <= lens[2]
    dpole = np.where(on_pole, dp, np.linalg.norm(P - lens, axis=1)) - POLE_R
    dlens = np.linalg.norm(P - lens, axis=1) - LENS_R
    return float(min(dpole.min(), dlens.min()))


def trip_time(q_rest, q_ready, v=VMAX):
    """Minimum-jerk trip time between two poses: peak velocity = 1.875 dq / T per joint, limited to the planner's joint speeds."""
    return float(1.875 * np.max(np.abs(np.asarray(q_ready)[:5] - np.asarray(q_rest)[:5]) / v))


# ---------------------------------------------------------------- power-loss (limp) simulation -----------------------------------
def limp_sim(w, qs, spring, geo, friction=1.0, T=5.0, hard_stop=True):
    """Actuators off; spring torque on both lifts; model damping and joint friction (x `friction`). From the pose pair `qs`.
    -> dict(final=[q per robot], touches={(robot, class)}, min_clear=m, moved=max joint travel, settled=bool, max_height=m)."""
    m = w.m
    m2 = mujoco.MjModel.from_binary_path(_dump(m))
    m2.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_ACTUATION)
    rbs = w.meta["robots"]
    for r in rbs:
        j = m2.joint(r["prefix"] + "shoulder_lift")
        if hard_stop:
            m2.jnt_range[j.id, 0] = LIFT_HARD
    m2.dof_frictionloss[:] = m.dof_frictionloss * friction
    d2 = mujoco.MjData(m2)
    d2.qpos[:] = w.d.qpos
    for k, q in enumerate(qs):
        for a, v in zip(rbs[k]["qadr"], q):
            d2.qpos[a] = v
    mujoco.mj_forward(m2, d2)
    lifts = [(r["qadr"][1], r["vadr"][1]) for r in rbs]
    w2 = _View(w, m2, d2)
    touches, minc, hmax = set(), 1.0, 0.0
    q_start = [np.array([d2.qpos[a] for a in r["qadr"]]) for r in rbs]
    n = int(T / m2.opt.timestep)
    obst_cls = {"board", "piece", "clock", "tray", "other"}
    for s in range(n):
        if not m2.ntendon:
            for qa, va in lifts:
                d2.qfrc_applied[va] = spring.torque(d2.qpos[qa])
        mujoco.mj_step(m2, d2)
        if s % 5 == 0:
            for i in range(d2.ncon):
                c = d2.contact[i]
                for k in range(len(rbs)):
                    a1, a2 = geo.cls[c.geom1], geo.cls[c.geom2]
                    if a1 == f"robot{k}" and a2 in obst_cls | {"robot%d" % (1 - k)}:
                        touches.add((k, a2))
                    if a2 == f"robot{k}" and a1 in obst_cls | {"robot%d" % (1 - k)}:
                        touches.add((k, a1))
        if s % 125 == 0 or s == n - 1:
            for k in range(len(rbs)):
                c, _ = clearance(w2, k, geo)
                minc = min(minc, c)
                hmax = max(hmax, float(geo.points(k, d2)[:, 2].max()))
    final = [np.array([d2.qpos[a] for a in r["qadr"]]) for r in rbs]
    vel = max(np.abs(d2.qvel[r["vadr"][:5]]).max() for r in rbs)
    return dict(final=final, touches=sorted(touches), min_clear=minc, moved=[float(np.abs(f - q)[:5].max()) for f, q in zip(final, q_start)],
                settled=bool(vel < 5e-3), max_height=hmax, t_end=float(d2.time), final_clear=[clearance(w2, k, geo)[0] for k in range(len(rbs))])


class _View:                                   # minimal world look-alike (m, d) for clearance()
    def __init__(self, w, m, d):
        self.m, self.d, self.meta, self.L = m, d, w.meta, w.L


_dump_cache = {}


def _dump(m):
    import tempfile
    key = id(m)
    if key not in _dump_cache:
        import atexit, os
        fd, f = tempfile.mkstemp(suffix=".mjb")
        os.close(fd)
        atexit.register(lambda p=f: os.path.exists(p) and os.remove(p))          # /tmp is RAM: remove at exit
        mujoco.mj_saveModel(m, f)
        _dump_cache[key] = f
    return _dump_cache[key]


# ---------------------------------------------------------------- one-call evaluation --------------------------------------------
def evaluate(w, geo, spring, occ, qs, ready=None, limp=True, label="", solo=None, view_required=False):
    """Evaluate a pose pair. -> dict with per-robot metrics and the hard-constraint verdict. view_required=False (default since the 2026-11-23 user rule): occlusion of the cameras is reported, not a failure."""
    set_poses(w, qs)
    out = dict(label=label, q=[np.asarray(q).tolist() for q in qs], robots=[], ok=True, fails=[])
    occl = occ.measure(solo) if solo is not None else occ.measure()
    out["occlusion"] = occl
    for k, q in enumerate(qs):
        r = dict(height=height(geo, k), radius=radius(w, geo, k), zmin=geo.zmin(k), tcp_z=float(w.d.site_xpos[w.meta["robots"][k]["site"]][2]), self_col=self_collision(w, k, geo))
        tau = hold_torque(w, k, spring)
        r["tau"] = tau.tolist()
        r["tau_sum"] = float(np.abs(tau).sum() / STALL)
        r["tau_max"] = float(np.abs(tau).max() / STALL)
        r["clear"], r["clear_cls"] = clearance(w, k, geo)
        r["stand"] = stand_clearance(w, geo, k)
        r["spring_L"], r["spring_F"] = spring.tendon(q[1])
        r["lift_ok"] = bool(q[1] >= LIFT_SOFT - 1e-9)
        if ready is not None:
            r["trip"] = trip_time(q, ready[k])
        out["robots"].append(r)
        if r["self_col"]:
            out["fails"].append(f"r{k} self-collision")
        if r["clear"] < CLEAR_MIN:
            out["fails"].append(f"r{k} clear {r['clear']*1000:.0f} mm to {r['clear_cls']}")
        if r["zmin"] < FLOOR_MIN:
            out["fails"].append(f"r{k} underground: lowest point {r['zmin']*1000:.0f} mm")
        if r["stand"] < CLEAR_MIN:
            out["fails"].append(f"r{k} stand {r['stand']*1000:.0f} mm")
        if not r["lift_ok"]:
            out["fails"].append(f"r{k} lift below soft limit")
    if view_required and occl["hidden_points"] > 0:
        out["fails"].append(f"occluded {occl['hidden_points']} pts")
    if limp:
        out["limp"] = {f: limp_sim(w, qs, spring, geo, friction=f) for f in (0.0, 1.0)}
        for f, res in out["limp"].items():
            if res["touches"]:
                out["fails"].append(f"limp(f={f}) touches {res['touches']}")
            if res["min_clear"] < CLEAR_MIN / 3:
                out["fails"].append(f"limp(f={f}) clear {res['min_clear']*1000:.0f} mm")
    out["ok"] = not out["fails"]
    return out
