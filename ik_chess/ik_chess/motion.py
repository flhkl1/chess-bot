"""IK motion primitives with collision checking: pick, place, remove-to-graveyard.

Every motion is planned as Cartesian waypoints (vertical approach, vertical retreat, constant-height transport),
solved by IK, and CHECKED against the MuJoCo model (arm links, jaws and the carried piece vs every other piece,
board, trays) before execution; a candidate (gripper yaw, approach tilt, transport height) that comes
within `MIN_CLEAR` of anything is rejected. Gripper yaw is chosen for maximum clearance."""
from __future__ import annotations

import copy
import os
import itertools
from dataclasses import dataclass, field

import mujoco
import numpy as np

from .reach import SEEDS
from .arm import HI, HOME_Q, LO, Servo, SimOverflow, TorqueInfeasible, TrackingError, band_violation
from .hooks import add_weak_hook, weak_check
from . import carry as _carry
from . import in_jaw_slip as _in_jaw_slip
from .geometry import PIECE_SETS
from .pieces import radius_at
from .world import SimWorld, quat_to_mat

LEANS = (0.0, 15.0, -15.0, 30.0)   # extra approach tilt at the TOP of a descent column (deg), tapering to the grasp tilt
PRED_MAX = 3          # #568: predicted-path checks per go_home (each ~1.7 s at servo 1)


def predicted_ok(cmd, pred, thr, tol=0.0007):
    """#568: does the PREDICTED executed path (per-piece closest distances `pred`, m) keep the tier `thr` to every piece, where the COMMANDED path (`cmd`) already got that close to the same piece
    (the just-placed piece the retreat leaves is ~1 mm away by design)? Per piece: pred >= min(thr, that piece's commanded closest) - tol. Only the pieces the commanded path itself approaches get the
    relative bar; a piece the commanded path keeps far from (a spare queen in a tray) must stay at the tier on the predicted path too, whatever the start of the path looks like."""
    return all(d >= min(thr, cmd.get(k, 1.0)) - tol for k, d in pred.items())


PREF_CLEAR = 0.005        # m: preferred arm-to-piece clearance on every path (the user: the arm must not touch other pieces); tighter only when nothing else exists, and logged
MIN_CLEAR = 0.0006          # m, required clearance (arm/held piece vs everything else) along planned paths
TIE_EPS = 1e-6          # m: two planned clearances closer than this are the same number (float noise), never a loss
GOOD_CLEAR = 0.005        # m: stop the heading search at the first candidate with this much clearance
GRASP_BUMPS = (0.0, 0.003, 0.006, 0.009)   # m before the tall-piece scale: grasp a little higher each time the gripper body (wrist housing, knight head and neck) blocks every heading; the first step that plans wins. #342: on the level rail carriage lean B-wood board 2 Nh5 has no grasp at 0 / 5.3 / 10.7 mm (best head clearance 0.49 mm against the 0.5 mm floor) but a roomy one at 16 mm (head 1.0 to 1.2 mm, path 4.3 mm)
RELAXED_CLEAR = MIN_CLEAR     # second tier DISABLED: at 0.4 mm the model clearance does not protect neighbours (Qxf3 test knocked 4 pieces)
# #232: when the best grasp / put-down keeps less than PREF_CLEAR to the neighbours, plan it again with these settings and keep the largest neighbour clearance (the plain plan stays when nothing beats it).
# Each is a way to get the jaws and the gripper body further from the neighbours; none lowers a threshold (a variant must still pass min_clear / nb_min like any plan).
CLEAR_VARIANTS = (
    ("every approach tilt", dict(wide=True)),
    ("headings on a 5 deg offset grid", dict(wide=True, yaw_deg=5.0)),
    ("jaws 6 mm wider than the piece", dict(wide=True, open_extra=0.006)),
    ("jaws 4 mm wider than the piece", dict(wide=True, open_extra=0.004)),
    ("jaws 4 mm + 5 deg grid", dict(wide=True, open_extra=0.004, yaw_deg=5.0)),
    ("headings on a 2.5 deg offset grid", dict(wide=True, yaw_deg=2.5)),
)
WIDE_TOP_K = int(os.environ.get("IK_WIDE_TOP_K", "8"))      # #307: headings per tilt whose full column is planned in a wide (clearance) search; 0 = all 36
CLEAR_SEARCH_MAX_EVALS = int(os.environ.get("IK_CLEAR_SEARCH_MAX_EVALS", "1500000"))     # #167/#307: cap on the WORK spent on the variants of ONE grasp / put-down, checked inside every variant too (an unreachable square used to run minutes in one variant): 1 500 000 is about two minutes on an idle core; work = IK residual evaluations (Kin.n_res, ~10 000 per second) + 20 x clearance evaluations (Clearance.n_calls); deterministic, the same on a loaded and an idle machine
SAFETY_NET_S = 600.0              # a plan search that runs this long on the wall clock is LOGGED (never cut short: behaviour must not depend on CPU load)
MOUNT_REACH = 0.03         # m: housing distances beyond this are not computed (reported as far)
HOUSING_VETO = 0.002        # m, the measured wrist camera housing counts in clearances only when closer than this (it vetoes, it does not steer)
TILTS = (0, 8, -8, 15, -15, 24, -24, 32, 40)   # approach tilt from vertical (+ leans away from the base)
YAWS = np.deg2rad(np.arange(0, 360, 10))   # jaw-axis heading; the SO-101 is asymmetric (fixed pad at the TCP), so no 180 deg flips
STEP = 0.008                # m, waypoint spacing for checked Cartesian paths


def n_steps(length, step):
    """Number of `step`-long segments for a path of `length`: ceil(length / step), tolerant of round-off (#409/#387: a flat leg of exactly 10 or 15 steps has length / step = 10.0 or
    10.000000000000002 depending on the last bits, and the plain ceil flipped the waypoint count by one between runs)."""
    return int(np.ceil(float(length) / step - 1e-9))
GRIP_MARGIN = 0.0028        # m, fixed pad stand-off from the piece before closing
OPEN_EXTRA = 0.009          # m, jaw opening beyond the piece diameter

# grasp (TCP) height above the piece base per type (pad span: TCP-6 mm .. TCP+33 mm), tuned in sim
GRASP_H = {"king": 0.036, "queen": 0.046, "rook": 0.028, "bishop": 0.034, "knight": 0.030, "pawn": 0.028}


def bezier_slanted(p0, p3, lift, step=STEP):
    """Reference simulator's fallback near the base: come in on a slanted path (control points 35 % along the way at the lift height and
    straight above the target at half the lift) instead of a high vertical lift/descent that the arm cannot hold there."""
    p0, p3 = np.asarray(p0, float), np.asarray(p3, float)
    top = max(p0[2], p3[2]) + lift
    P = [p0, np.array([p0[0] + 0.35 * (p3[0] - p0[0]), p0[1] + 0.35 * (p3[1] - p0[1]), max(p0[2], top)]),
         np.array([p3[0], p3[1], p3[2] + 0.5 * (top - p3[2])]), p3]
    u = np.linspace(0, 1, 400)[:, None]
    B = ((1 - u) ** 3) * P[0] + 3 * ((1 - u) ** 2) * u * P[1] + 3 * (1 - u) * u ** 2 * P[2] + u ** 3 * P[3]
    L = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(B, axis=0), axis=1))])
    n = max(3, n_steps(L[-1], step) + 1)
    s = np.linspace(0, L[-1], n)
    return np.stack([np.interp(s, L, B[:, i]) for i in range(3)], 1)


def bezier_arc(p0, p3, clear_z, step=STEP):
    """Cubic Bezier from p0 to p3 with VERTICAL end tangents (lift -> glide -> descend), as in the reference simulator: control points
    (p0.xy, c) and (p3.xy, c); apex = max(p0.z, p3.z, clear_z) + 6 mm + 10 % of the horizontal travel. Returns (N,3) samples ~`step`
    apart along the arc length (arc-length re-parameterised)."""
    p0, p3 = np.asarray(p0, float), np.asarray(p3, float)
    d = float(np.hypot(*(p3[:2] - p0[:2])))
    base = max(p0[2], p3[2], clear_z)
    peak = base + 0.006 + 0.10 * d
    c = max((peak - (p0[2] + p3[2]) / 8) / 0.75, p0[2], p3[2])
    P = [p0, np.array([p0[0], p0[1], c]), np.array([p3[0], p3[1], c]), p3]
    u = np.linspace(0, 1, 400)[:, None]
    B = ((1 - u) ** 3) * P[0] + 3 * ((1 - u) ** 2) * u * P[1] + 3 * (1 - u) * u ** 2 * P[2] + u ** 3 * P[3]
    L = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(B, axis=0), axis=1))])
    n = max(3, n_steps(L[-1], step) + 1)
    s = np.linspace(0, L[-1], n)
    return np.stack([np.interp(s, L, B[:, i]) for i in range(3)], 1)


PLACE_SIGMA_M = 0.0025         # the believed position of a piece the arm just set down: the target, +- the measured placement error (p95 3.3-4.3 mm, jadoube_gate.py)
WRIST_SIGMA_M = 0.0            # margin on the GRASPED piece after the wrist look: none (the pads touch it by design, the stand-off absorbs the look's ~1 mm error; jadoube_gate flags p95 > 1.5 mm)


@dataclass
class Fail(Exception):
    phase: str
    why: str

    def __str__(self):
        return f"{self.phase}: {self.why}"


import os as _os_mod


def _os_env(k, d):
    return _os_mod.environ.get(k, d)


SELF_COLLISION = __import__("os").environ.get("IK_SELF_COLLISION", "1") == "1"       # arm-vs-arm clearance (housing included) in every path check


class Clearance:
    def __init__(self, w: SimWorld, k=0, margin=0.02):
        self.w = w
        self.rb = w.meta["robots"][k]
        self.pm = copy.copy(w.m)
        m = self.pm
        # the gripper's add-on solids (wrist camera housing, scene wristmount_*) have no contacts in the physics model;
        # in this copy they collide like the gripper's own geoms, so the checks below see them (the held piece excluded)
        ref = next(g for g in range(m.ngeom) if m.geom_bodyid[g] == self.rb["gbody"] and m.geom_contype[g] > 0)
        _ghost = __import__("os").environ.get("IK_GHOST_HOUSING") == "1"       # measurement aid for before/after studies: the planner stays BLIND to the housing (as on main before the camera was default), the trace still measures it
        for g in range(m.ngeom):
            if "wristmount_" in m.geom(g).name and not _ghost:
                m.geom_contype[g], m.geom_conaffinity[g] = m.geom_contype[ref], m.geom_conaffinity[ref]
            elif _ghost and "wristmount_" in m.geom(g).name:
                m.geom_contype[g], m.geom_conaffinity[g] = 0, 0       # blind planner even when the physics world gives the box contacts (IK_HOUSING_PHYSICS=1)
        arm_bodies = set()
        for b in range(m.nbody):
            x = b
            while x > 0:
                if x == self.rb["shoulder"]:
                    arm_bodies.add(b)
                x = m.body_parentid[x]
        self.arm_g = np.flatnonzero(np.isin(m.geom_bodyid, list(arm_bodies)) & (m.geom_contype > 0))
        m.geom_margin[self.arm_g] = margin
        self.pd = mujoco.MjData(m)
        self.n_calls = 0                 # #167: clearance evaluations so far; the planner's search budgets count these (deterministic), never the wall clock
        self.piece_g = {n: np.flatnonzero(m.geom_bodyid == w.bid[n]) for n in w.names}
        self.static_g = np.flatnonzero((m.geom_contype > 0) & ~np.isin(m.geom_bodyid, list(arm_bodies))
                                       & ~np.isin(m.geom_bodyid, [w.bid[n] for n in w.names]))
        self.surf_g = {int(g) for g in self.static_g if m.geom(g).name == "board_slab" or m.geom(g).name.startswith(("tray", "surf_"))}
        # the base slab sits on the floor; ignore floor vs everything (arm never goes there)
        self.static_g = np.array([g for g in self.static_g if m.geom(g).name != "floor"])
        # the floor / table plane IS in the model for the DISTAL arm geoms (gripper, jaws, wrist housing, camera: everything from the wrist-roll body down): a parked wrist roll can put the housing
        # through the table, and a model that excludes the floor reports 1000 mm there. (The base slab sits on the floor, so the proximal links are not checked against it.)
        self.floor_g = [int(g) for g in range(m.ngeom) if m.geom(g).name == "floor"]
        roll_b = int(m.body_parentid[self.rb["gbody"]])                  # the wrist-roll body that carries the gripper
        self.distal_g = []
        for g in self.arm_g:
            b = int(m.geom_bodyid[g])
            while b > 0 and b != roll_b:
                b = int(m.body_parentid[b])
            if b == roll_b:
                self.distal_g.append(int(g))
        # ARM-vs-ARM: the distal geoms (gripper, jaws, wrist housing / camera: everything from the wrist-roll body down) against the proximal links (base, shoulder, upper arm, forearm), except the wrist-flex link they hang from. The planner never
        # checked the arm against itself: the team's real game 1 pressed the wrist camera housing into the shoulder housing (rank 8, arm folded tight) and aborted at a 17 deg tracking error.
        parent_b = int(m.body_parentid[roll_b])
        dist_set = set(self.distal_g)
        self.proximal_g = [int(g) for g in self.arm_g if int(g) not in dist_set and int(m.geom_bodyid[g]) != parent_b]
        self._dist_s, self._prox_s = set(self.distal_g), set(self.proximal_g)
        # FOREARM vs SHOULDER (#141): the forearm (the wrist-flex link the wrist hangs from) is left out of the distal-vs-proximal pairs above, and the shoulder housing is not adjacent to it, so a departure
        # that folds the elbow into the shoulder housing was invisible to the planner: the sim's physics pressed the two together (12-14 N) and the elbow stalled (24 mm tool-tip error, the 7 failing
        # first moves at the 103.3 mm rail base). Checked as a PENETRATION gate only (a pair 1 mm apart or more does not count: the arm folds close to its own shoulder by design).
        self.fore_g = [int(g) for g in self.arm_g if int(m.geom_bodyid[g]) == parent_b]
        self.far_prox_g = [g for g in self.proximal_g if not (int(m.geom_bodyid[g]) == parent_b or m.body_parentid[int(m.geom_bodyid[g])] == parent_b or m.body_parentid[parent_b] == int(m.geom_bodyid[g]))]
        self._fore_s, self._far_s = set(self.fore_g), set(self.far_prox_g)
        self.fore_gate = float(__import__("os").environ.get("IK_FOREARM_GATE_MM", "1.0")) / 1000.0
        self.housing_g = {g for g in self.distal_g if any(k in (m.geom(g).name or "") for k in ("wristhw", "wristmount", "camera", "cam"))}
        self.self_margin = float(__import__("os").environ.get("IK_SELF_EXTRA_MM", "5")) / 1000.0        # extra margin on the housing (a camera on one side of the jaws: bigger than its box)
        self._fdist = np.zeros(6)
        self.mount_g = [int(g) for g in self.arm_g if "wristmount_" in m.geom(g).name]      # the measured wrist camera housing + bracket (real rig layout.wrist_geoms); none in the sim
        self.mount_set = set(self.mount_g)
        self.housing_veto = HOUSING_VETO        # #232: a clearance variant sets this wide (the housing then steers the heading/tilt choice like any arm geom); by default it only vetoes

    def piece_dist(self, q6, name):
        """Signed distance (m, capped at 50 mm) of this robot's arm geoms (the housing solids included) at joint angles q6 to the piece `name` alone."""
        w, pd = self.w, self.pd
        pd.qpos[:] = w.d.qpos
        for a, v in zip(self.rb["qadr"], q6):
            pd.qpos[a] = v
        mujoco.mj_kinematics(self.pm, pd)
        best = 0.05
        for pg in self.piece_g[name]:
            for g in self.arm_g:
                best = min(best, float(mujoco.mj_geomDistance(self.pm, pd, int(g), int(pg), 0.05, None)))
        return best

    def _low_setup(self):
        """The arm as points for lowest_over_board: each geom's vertices extreme in 60 directions over the lower hemisphere and the sides (a mesh), or its box corners."""
        m = self.pm
        dirs = np.array([[np.cos(a) * np.sin(e), np.sin(a) * np.sin(e), -np.cos(e)] for e in np.radians((0, 25, 50, 75, 90)) for a in np.radians(np.arange(0, 360, 30))])
        vs, gs = [], []
        for g in (int(g) for g in self.arm_g):
            if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
                mid = int(m.geom_dataid[g])
                v = np.asarray(m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]], float)
            else:
                c, h = m.geom_aabb[g][:3], m.geom_aabb[g][3:]
                v = c + np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float) * h
            v = v[np.unique(np.argmax(v @ dirs.T, axis=0))]
            vs.append(v)
            gs.append(np.full(len(v), g))
        self._low_v = np.vstack(vs)
        self._low_g, self._low_i = np.unique(np.concatenate(gs), return_inverse=True)
        slab = [g for g in range(m.ngeom) if m.geom(g).name == "board_slab"]
        self._slab = slab[0] if slab else None
        self._tray_slabs = [g for g in range(m.ngeom) if m.geom(g).name.startswith("tray") and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX]       # #568: the capture trays' surfaces (boxes)

    def _holds_pieces(self, g):
        """True when a piece stands on the box geom `g` (inside its footprint, at most 12 cm over it)."""
        w, m, d = self.w, self.pm, self.w.d
        c, R, h = d.geom_xpos[g], d.geom_xmat[g].reshape(3, 3), m.geom_size[g]
        for n in w.names:
            p = w.pos(n)
            loc = (p - c) @ R
            if abs(loc[0]) <= h[0] and abs(loc[1]) <= h[1] and -0.01 <= loc[2] - h[2] <= 0.12:
                return True
        return False

    def lowest_over_board(self, qs6, col_xy, top, sag=0.0, sag_r=1.0, pan_xy=(0.0, 0.0), sag0=0.0):
        """Lowest height (m above `top`) of any point of this arm over the board along the joint path qs6, leaving out the column of radius HOME_FLOOR_COLUMN around
        col_xy (where the arm starts low). The height is the real one: forward kinematics minus the expected sag, sag0 + sag x (distance from pan_xy / sag_r)^2. 1.0
        when no point is over the board (or the scene has no board)."""
        if not hasattr(self, "_low_v"):
            self._low_setup()
        if self._slab is None:
            return 1.0
        m, pd = self.pm, self.pd
        pd.qpos[:] = self.w.d.qpos
        # #568: the floor covers every slab the arm sweeps over that holds pieces: the board, and each capture tray with a piece standing on it (a spare 81 mm queen in a tray was hit by the gripper in go_home,
        # whose path and floor only looked at the board slab). Empty trays do not count: they change no plan.
        slabs = [self._slab] + [g for g in self._tray_slabs if self._holds_pieces(g)]
        halves = {g: m.geom_size[g][:2] + 0.005 for g in slabs}
        cx, cy = float(col_xy[0]), float(col_xy[1])
        px, py = float(pan_xy[0]), float(pan_xy[1])
        best = 1.0
        for q in qs6:
            for a, v in zip(self.rb["qadr"], q):
                pd.qpos[a] = v
            mujoco.mj_kinematics(m, pd)
            P = np.einsum("nij,nj->ni", pd.geom_xmat[self._low_g].reshape(-1, 3, 3)[self._low_i], self._low_v) + pd.geom_xpos[self._low_g][self._low_i]
            k = np.zeros(len(P), bool)
            for sl in slabs:
                loc = (P - pd.geom_xpos[sl]) @ pd.geom_xmat[sl].reshape(3, 3)
                k |= (np.abs(loc[:, 0]) <= halves[sl][0]) & (np.abs(loc[:, 1]) <= halves[sl][1])
            k &= ((P[:, 0] - cx) ** 2 + (P[:, 1] - cy) ** 2 > HOME_FLOOR_COLUMN ** 2)
            if k.any():
                r2 = ((P[k, 0] - px) ** 2 + (P[k, 1] - py) ** 2) / sag_r ** 2
                best = min(best, float((P[k, 2] - top - sag0 - sag * r2).min()))
        return best

    def floor_clear(self, pd_data, detail=False):
        """Smallest signed distance (m) of the distal arm geoms to the floor plane, on the kinematics already computed in `pd_data` (capped at 1.0)."""
        best, who = 1.0, None
        for fg in self.floor_g:
            for g in self.distal_g:
                d = mujoco.mj_geomDistance(self.pm, pd_data, g, fg, 0.05, None)
                if d < best:
                    best, who = float(d), self.pm.body(self.pm.geom_bodyid[g]).name
        return (best, who) if detail else best

    def _sync(self, pd):
        """pd's piece poses := what the planner believes (w.perceived: xy at the believed centre, true height and yaw), else the physics' state. -> {geom: sigma_m} of the perceived pieces."""
        w = self.w
        pd.qpos[:] = w.d.qpos
        per = getattr(w, "perceived", None)
        if not per:
            return {}
        k, sg = float(getattr(w, "perceived_k", 2.0)), {}
        for n, (x, y, sig) in per.items():
            if n in w.qadr:
                a = w.qadr[n]
                pd.qpos[a], pd.qpos[a + 1] = x, y
                for g in self.piece_g[n]:
                    sg[int(g)] = k * float(sig)
        return sg

    def min_dist(self, q6, held=None, rel=None, ignore=(), detail=False, floor=True, statics=True, inflate=True, per=None):
        self.n_calls += 1                  # #307: the planner's evaluation counter (the budgets count calls, not seconds)
        w, pd = self.w, self.pd
        sg_ = self._sync(pd) if inflate else (self._sync(pd) and {})      # inflate=False: the best estimate only (the executor's contact guard: the arm stands where it stands, k x sigma is a PLANNING margin)
        for a, v in zip(self.rb["qadr"], q6):
            pd.qpos[a] = v
        if held is not None:
            mujoco.mj_kinematics(self.pm, pd)
            T = np.eye(4)
            gb = self.rb["gbody"]
            T[:3, :3] = pd.xmat[gb].reshape(3, 3)
            T[:3, 3] = pd.xpos[gb]
            Tp = T @ rel
            a = w.qadr[held]
            pd.qpos[a:a + 3] = Tp[:3, 3]
            qq = np.zeros(4)
            mujoco.mju_mat2Quat(qq, Tp[:3, :3].flatten())
            pd.qpos[a + 3:a + 7] = qq
        mujoco.mj_kinematics(self.pm, pd)
        mujoco.mj_collision(self.pm, pd)
        A = set(self.arm_g.tolist())
        if held is not None:
            A |= set(self.piece_g[held].tolist())
        B = set(self.static_g.tolist()) if statics else set()
        for n, gs in self.piece_g.items():
            if n != held and n not in ignore:
                B |= set(gs.tolist())
        best = 1.0
        who = None
        self.held_best = 1.0                               # #261: the closest the HELD piece itself gets to anything (the in-jaw tilt margin applies to it, not to the arm)
        hbest, hwho = 1.0, None                            # the measured wrist camera housing: it only VETOES (below)
        mount = self.mount_set
        hg = set(self.piece_g[held].tolist()) if held is not None else set()
        sg = self.surf_g
        c = pd.contact
        for i in range(pd.ncon):
            g1, g2 = int(c.geom1[i]), int(c.geom2[i])
            if (g1 in hg and g2 in sg) or (g2 in hg and g1 in sg):
                continue          # the held piece resting on the board/tray surface is not a collision
            if SELF_COLLISION and ((g1 in self._dist_s and g2 in self._prox_s) or (g2 in self._dist_s and g1 in self._prox_s)):
                dd = float(c.dist[i]) - (self.self_margin if (g1 in self.housing_g or g2 in self.housing_g) else 0.0)
                w4 = (self.pm.geom(g1).name, self.pm.geom(g2).name, self.pm.body(self.pm.geom_bodyid[g1]).name, self.pm.body(self.pm.geom_bodyid[g2]).name)
                if g1 in mount or g2 in mount:
                    if dd < hbest:
                        hbest, hwho = dd, w4
                elif dd < best:
                    best, who = dd, w4
                continue
            if SELF_COLLISION and ((g1 in self._fore_s and g2 in self._far_s) or (g2 in self._fore_s and g1 in self._far_s)):
                dd = float(c.dist[i])
                if dd < self.fore_gate:          # forearm against the shoulder housing: only a contact (or less than the gate apart) counts
                    w4 = (self.pm.geom(g1).name, self.pm.geom(g2).name, self.pm.body(self.pm.geom_bodyid[g1]).name, self.pm.body(self.pm.geom_bodyid[g2]).name)
                    if dd < best:
                        best, who = dd, w4
                continue
            if (g1 in A and g2 in B) or (g2 in A and g1 in B):
                d = float(c.dist[i]) - (sg_.get(g1, 0.0) if g2 in A else sg_.get(g2, 0.0)) if sg_ else float(c.dist[i])      # a perceived piece counts k x sigma closer (its estimate is only that good)
                if g1 in mount or g2 in mount:
                    if d < hbest:
                        hbest, hwho = d, (self.pm.geom(g1).name, self.pm.geom(g2).name,
                                          self.pm.body(self.pm.geom_bodyid[g1]).name, self.pm.body(self.pm.geom_bodyid[g2]).name)
                elif d < best:
                    best = d
                    who = (self.pm.geom(g1).name, self.pm.geom(g2).name, self.pm.body(self.pm.geom_bodyid[g1]).name,
                           self.pm.body(self.pm.geom_bodyid[g2]).name)
                if per is not None:          # #568: the closest each thing gets (the piece's body name; "static" for the board, trays, table)
                    k_ = self.pm.body(self.pm.geom_bodyid[g1 if g1 in B else g2]).name
                    k_ = k_ if k_ in self.piece_g else "static"
                    if d < per.get(k_, 1.0):
                        per[k_] = d
                if (g1 in hg or g2 in hg) and d < self.held_best:
                    self.held_best = d
        if FLOOR_IN_MODEL and floor and statics:
            fd, fwho = self.floor_clear(pd, detail=True)
            if per is not None and fd < per.get("static", 1.0):
                per["static"] = fd
            if fd < best:
                best, who = fd, ("floor", "", fwho or "", "floor")
        if self.mount_g:
            # the housing solids are NOT in the contact list: MuJoCo builds a body's collision tree at compile time from the geoms that can collide, and these were added with
            # contype 0 (no contacts in the physics), so setting contype on the planner's copy does not bring them in (measured: 0.76 mm to the h7 pawn, no contact, the planner
            # saw 5.5 mm). Explicit signed distances to the pieces, the board/trays and the arm's own links instead.
            hd, hw = self._mount_dist(pd, B)
            if hd < hbest:
                hbest, hwho = hd, hw
        # the measured wrist camera housing only VETOES: closer than HOUSING_VETO it counts like any collision; farther it does not steer the
        # max-clearance choices of yaw / tilt / height the twin was validated with (as a plain minimum it did: Qd7 then took another jaw heading,
        # 3.7 mm from b8 being "worse", and the twin's queen fell out of that grasp; nov21-old 52056ec6)
        if hbest < self.housing_veto and hbest < best:
            best, who = hbest, hwho
        return (best, who) if detail else best


    def _mount_dist(self, pd, B):
        """Smallest signed distance (m) of the housing solids to `B` (static geoms and the pieces that count) and, minus the self margin, to the proximal links; (1.0, None) when nothing is within MOUNT_REACH."""
        m = self.pm
        best, who = 1.0, None
        for part, margin in ((np.fromiter(B, int, len(B)), 0.0), (np.asarray(self.proximal_g, int), self.self_margin)):
            if not len(part):
                continue
            rb = m.geom_rbound[part]
            for g1 in self.mount_g:
                near = part[np.linalg.norm(pd.geom_xpos[part] - pd.geom_xpos[g1], axis=1) - rb - m.geom_rbound[g1] < MOUNT_REACH]
                for g2 in near:
                    d = float(mujoco.mj_geomDistance(m, pd, g1, int(g2), MOUNT_REACH, None)) - margin
                    if d < best:
                        best, who = d, (m.geom(g1).name, m.geom(int(g2)).name, m.body(m.geom_bodyid[g1]).name, m.body(m.geom_bodyid[int(g2)]).name)
        return best, who

    def self_dist(self, q6):
        """Smallest arm-vs-arm distance (m): distal geoms (housing with its extra margin) against the proximal links, at joint angles q6; 1.0 when nothing is within the collision margin."""
        pd = self.pd
        self._sync(pd)
        for a, v in zip(self.rb["qadr"], q6):
            pd.qpos[a] = v
        mujoco.mj_kinematics(self.pm, pd)
        mujoco.mj_collision(self.pm, pd)
        best = 1.0
        c = pd.contact
        for i in range(pd.ncon):
            g1, g2 = int(c.geom1[i]), int(c.geom2[i])
            if (g1 in self._dist_s and g2 in self._prox_s) or (g2 in self._dist_s and g1 in self._prox_s):
                best = min(best, float(c.dist[i]) - (self.self_margin if (g1 in self.housing_g or g2 in self.housing_g) else 0.0))
        if self.mount_g:                                  # the housing is not in the contact list (see _mount_dist)
            best = min(best, self._mount_dist(pd, ())[0])
        return best

    def head_min(self, q6, name, z_max, yaws):
        """Grasp quality for a knight whose facing is only known up to a prior (it faces the opponent, +-tolerance; never the simulator's true yaw): the worst case over the
        candidate facings `yaws` of the smallest distance between the arm and the piece at contact points ABOVE z_max (the pads touch
        the collar below it; anything above is the head or neck on the gripper body, which pushes the knight off its seat when the jaws close)."""
        w, pd = self.w, self.pd
        self._sync(pd)
        for a, v in zip(self.rb["qadr"], q6):
            pd.qpos[a] = v
        a0 = w.qadr[name]
        A = set(self.arm_g.tolist())
        P = set(self.piece_g[name].tolist())
        worst = 1.0
        self.last_head = None
        per = []
        for j, th in enumerate(yaws):
            per.append(1.0)
            pd.qpos[a0 + 3:a0 + 7] = [np.cos(th / 2), 0.0, 0.0, np.sin(th / 2)]       # upright piece facing `th`
            mujoco.mj_kinematics(self.pm, pd)
            mujoco.mj_collision(self.pm, pd)
            c = pd.contact
            for i in range(pd.ncon):
                g1, g2 = int(c.geom1[i]), int(c.geom2[i])
                if ((g1 in A and g2 in P) or (g2 in A and g1 in P)) and float(c.pos[i][2]) > z_max:
                    per[j] = min(per[j], float(c.dist[i]))
                    if float(c.dist[i]) < worst:
                        worst = float(c.dist[i])
                        self.last_head = (j, self.pm.geom(g1 if g1 in A else g2).name or (g1 if g1 in A else g2), round(float(c.pos[i][2] - w.L.board_top) * 1000, 1))
        self.last_per = [round(p * 1000, 1) for p in per]
        return worst


class Motion:
    def __init__(self, w: SimWorld, k=0, mode="oracle", speed=1.0, log=None, max_tilt=15.0, grasp_heights="auto"):
        # grasp heights (TCP above the piece base, m), per world: "table" = the planner's GRASP_H (tuned on kripner); a dict {type: m} = explicit (the real runner passes its own, team convention); "auto" = chosen from the radius
        # profile of a real-size set (ik_chess.grasp_height: the whole pad contact inside a flat band, within 8 mm of the table's tuned height), the table for scaled sets (their validated heights). No process-global state.
        if isinstance(grasp_heights, dict):
            self.gh_override = dict(grasp_heights)
        elif grasp_heights == "auto" and abs(w.L.piece_scale - 1.0) < 1e-9 and w.L.piece_set in PIECE_SETS:
            from .grasp_height import sim_overrides
            self.gh_override = sim_overrides(w.L.piece_set, GRASP_H)
        else:
            self.gh_override = {}
        self.min_clear = MIN_CLEAR
        self.slide_in = False            # castling rook: also try a horizontal slide-in at the grasp height from beside the piece
        self.lean_search = False         # castling rook: search the descent lean (deg, +-45) for the best clearance
        self.max_tilt = max_tilt                       # grasp/place/press approach tilt limit from vertical (deg)
        self.tilts = tuple(t for t in TILTS if abs(t) <= max_tilt)
        self.open_extra = OPEN_EXTRA                    # jaw opening beyond the piece diameter; retries narrow it
        self.grip_margin = GRIP_MARGIN                  # fixed pad stand-off before the slide; a pick whose position is less certain (the real arm's table picks) widens it
        self.fixed_pad_first = True                     # slide the fixed pad onto the piece before closing; off: the moving jaw pushes the piece onto the pad (tolerant of a few mm)
        self.roll_window = None                         # rad: candidate jaw headings whose wrist roll would leave +-this around 0 are dropped (a cable on the gripper); None = all
        self.yaw_offset = 0.0                           # rad; retry variants rotate the candidate grasp headings
        self.tilt_used = []
        self.w, self.k = w, k
        self.srv, self.kin, self.rb = w.servos[k], w.kins[k], w.meta["robots"][k]
        self.cl = Clearance(w, k)
        tall = w.L.tallest                             # the real tallest piece of the layout's set (#146: never `piece_scale x constant`)
        self.tall = tall
        self.z_top = tall + (Z_TOP - REF_KING_H)       # transport / descent-start height: the jaw bottoms clear the tallest piece by the margin the constants were tuned for (29 mm over Kripner's 63 mm king)
        self.ladder = tuple(tall + (z - REF_KING_H) for z in TRAVEL_LADDER) + tuple(LOW_LADDER)       # high first; low rungs (absolute heights) are the fallback near the base / short hops
        self.speed = speed
        self.mode = mode
        self.log = log or (lambda *a: None)
        self._gap_tab()
        self.held = None
        self.rel = None
        self.slip_applied_z = 0.0
        self.piece_lost_events = []
        self.piece_lost_mode = _os_mod.environ.get("IK_PIECE_LOST", "0")      # 0 (default): off; log: only warn; correct: stop the carry and re-grasp. OFF by default: the jaw angle cannot tell a held pawn from an empty gripper (a neck grip), so this detector does not fire; the shared predicate of #309 (GripWatch: actuator force / Present_Load) is meant to replace it
        self.q_open = None
        self._pq, self._pc = [], []
        self.ev = []
        self.log_ik = False
        self.emit = None                # callable(type, piece, sq, text): FIDE-arbiter events (grasp / release / press / home), set by the Player
        self.refiner = None
        self.hover_gate = None           # issue #112: callable(name, est_xy, score) run after the first wrist look at the hover; may raise Fail('hover_confirm', ...) to cancel the grasp
        self.place_log = []
        self.grip_events = []            # log-only grip check events (ik_chess.grip_check): verdict at each close, loss while carrying, hold stability
        self.hold_log = []
        self.seat_log = []
        self.guard_log = []              # guarded touch-down (#261): one entry per put-down that ran the guard
        self.nb_min = 0.0006             # m: minimum clearance of a grasp to every piece except the grasped one (re-centring: 2.5 mm)
        self.release_extra = 0.0         # m: extra jaw gap at the release only (castling rook: the narrow approach opening let the rook flange catch the pad and ride up with the retreat)
        self._placed = None
        self.wide_search = False         # #232: keep searching the other approach tilts when the best grasp so far keeps less than PREF_CLEAR to the neighbours, and take the largest neighbour clearance
        self.clear_search = True         # #232: plan again with CLEAR_VARIANTS when the neighbour clearance of a grasp / put-down is under PREF_CLEAR
        self._col_cache = None           # #232 speed: descent columns (pure IK) memoised for the variants of ONE clearance search; None outside it
        self.clear_alts = []             # #232: per grasp / put-down that had less than PREF_CLEAR: what was tried and which won (logged by the runner)
        self.rg_upper = _os_env("IK_RG_UPPER", "1") == "1"       # grasp contract: stand-off + opening from the descent upper-bound radius
        self.grasp_log = []              # per grasp: target margin and neighbour clearance, logged separately
        import os as _os
        self.hold_oracle = _os.environ.get("IK_HOLD_ORACLE", "0") == "1"     # FLAGGED shortcut: the held piece's pose relative to the gripper is read from the simulator (wrist mode); the wrist camera cannot yet measure the transverse offset in the jaws (knights: 23 mm placement error)
        self.rank_neighbours = True      # choose the grasp heading by the clearance to the neighbours, not to the grasped piece itself
        self.clear_log = []              # (path kind, minimum arm-to-piece clearance in mm along the executed path; the piece being handled is ignored)
        self.focus = None
        self.no_relax = False            # re-centring grasps (j'adoube) never use the relaxed/slide-in tiers: they must not touch neighbours
        self.plan_sink = None          # callable(dict) -> None: receives every executed trajectory (planned TCP polyline) for traces / viewers
        self._kind = "move"
        self._reach = {}
        self.gh_bump = 0.0
        self.gh_bias = 0.0          # added to every grasp height: negative = grasp low on the piece (a lower carry height near the base)
        self.refine_log = []
        self.direct_times = []           # seconds spent planning each direct/via approach
        self.direct_log = []             # #108: approaches that took the straight joint line from the parking pose
        self.carry_log = []              # #109: per carry, the corridor (tallest piece on it) and the chosen/peak carry height
        self.est_xy = None
        self.stats = {"ik_calls": 0}

    # ---- gripper ---------------------------------------------------------------------------------
    def _gap_tab(self):
        m, d = self.w.m, mujoco.MjData(self.w.m)
        jb, gb = self.rb["jbody"], self.rb["gbody"]
        P = np.array([-0.01229, -0.07917, -0.00016])
        self._ga, self._gg = np.linspace(-0.17, 1.74, 120), []
        for g in self._ga:
            d.qpos[self.rb["qadr"][5]] = g
            mujoco.mj_kinematics(m, d)
            pad = d.xpos[jb] + d.xmat[jb].reshape(3, 3) @ P
            self._gg.append((d.xmat[gb].reshape(3, 3).T @ (pad - d.xpos[gb]))[0] + 0.0079)
        self._gg = np.array(self._gg)

    def g_for_gap(self, gap):
        return float(np.interp(gap, self._gg, self._ga))

    def gap_of(self, g):
        return float(np.interp(g, self._ga, self._gg))

    # ---- piece geometry --------------------------------------------------------------------------
    def spec(self, n):
        typ = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}[self.w.typ[n]]
        s = self.w.L.piece_scale
        ps = self.w.L.piece_set
        if typ in self.gh_override and abs(s - 1.0) < 1e-9:
            gh = self.gh_override[typ] + self.gh_bump + self.gh_bias           # chosen from the profile (already on the body, the knight's collar included)
        else:
            gh = GRASP_H[typ] * s * PIECE_SETS[ps][typ]["h"] / PIECE_SETS["kripner"][typ]["h"] + self.gh_bump + self.gh_bias
            if typ == "knight":
                gh -= 0.013 * s          # grip the round base collar, not the asymmetric neck/head: no wedge on release, and the grip is symmetric
        return typ, gh, radius_at(typ, gh, s, ps), PIECE_SETS[ps][typ]["h"] * s

    KNIGHT_FACING_TOL = (-0.4, -0.2, 0.0, 0.2, 0.4)      # rad: the knight facing is known only up to +-23 deg (the convention "knights face the opponent"; a wrist-image estimate would narrow it)

    def knight_facings(self, name):
        """Candidate facings (world yaw, rad) of a knight: the opponent-facing convention plus the tolerance. Not read from the simulator."""
        L = self.w.L
        face = 1.0 if self.w.white[name] == L.robot_white[0] else -1.0
        y0 = np.deg2rad(L.yaw_deg) + face * np.pi / 2
        return [y0 + d for d in self.KNIGHT_FACING_TOL]

    def rg_plan(self, name):
        """Radius for the pad stand-off AND the jaw opening (grasp contract, scene_metrology.md): the jaw column descends past the crown, so plan with the
        upper bound of the radius over every height at or above the grip (+2 mm), not the radius at the grip. Knights are exempt (grip the base collar
        and use the lathe body radius there: the head envelope does not fit between the neighbours)."""
        typ, gh, rg, hh = self.spec(name)
        if typ == "knight" or not self.rg_upper:
            return rg
        s, ps = self.w.L.piece_scale, self.w.L.piece_set
        zs = np.arange(gh, hh, 0.003)
        up = max([radius_at(typ, z, s, ps) for z in zs] + [rg])
        return max(rg, up + 0.002)

    # ---- IK paths --------------------------------------------------------------------------------
    def tilts_for(self, xy):
        """The approach-tilt candidates for a square, the one nearest the surface normal first (a flat board: self.tilts unchanged)."""
        L = self.w.L
        if L.surface is None:
            return self.tilts
        from .surface import approach_tilt_deg, order_tilts
        rad = np.asarray(xy, float)[:2] - self.kin.pan_xy
        rad = rad / max(np.linalg.norm(rad), 1e-6)
        return order_tilts(self.tilts, approach_tilt_deg(L.normal_at(xy), rad), max_tilt=self.max_tilt)

    def ik_path(self, pts, yaws, tilts, q_seed, adapt=False):
        """Sequential IK along waypoints. adapt=True lets the approach tilt drift (+-4 deg steps, up to 44 deg from
        the schedule) where the scheduled tilt is unreachable (e.g. high near the base needs a leaning wrist)."""
        qs, q = [], np.asarray(q_seed, float)[:5]
        drift = 0.0
        for p, y, t in zip(pts, yaws, tilts):
            sol = None
            offs = [0.0] if not adapt else [0.0] + [d for k in range(1, 12) for d in (4.0 * k, -4.0 * k)]
            if adapt:       # prefer the scheduled tilt: allow the drift to change by at most 8 deg per step, smallest |drift| first
                near = sorted([o for o in offs if abs(o - drift) <= 8.0], key=abs)
                offs = near + sorted([o for o in offs if abs(o - drift) > 8.0], key=lambda o: abs(o - drift))
            for o in offs:
                self.stats["ik_calls"] += 1
                q5, e, te, he = self.kin.solve(p, y, t + o, q, iters=60)
                if e < 6e-4 and te < 2.0 and abs(he) < 0.07:      # heading within 4 deg is plenty for the jaws
                    sol, drift = q5, o
                    break
            if sol is None and adapt and PATH_CLIP > 0.0 and 0 < len(qs) < len(pts) - 1:
                # #113 (IK_PATH_CLIP, default off): an interior waypoint above the jaws-vertical IK ceiling (near the base the ceiling is about 0.2 m high and falls with the radius): clip it DOWN to the
                # highest reachable height (8 mm steps, at most PATH_CLIP below) instead of refusing the whole arc; the path dips under the ceiling and the clearance check judges the dip.
                for dz in np.arange(0.008, PATH_CLIP + 1e-9, 0.008):
                    p2 = np.array([p[0], p[1], p[2] - dz])
                    for o in offs:
                        self.stats["ik_calls"] += 1
                        q5, e2, te2, he2 = self.kin.solve(p2, y, t + o, q, iters=60)
                        if e2 < 6e-4 and te2 < 2.0 and abs(he2) < 0.07:
                            sol, drift = q5, o
                            break
                    if sol is not None:
                        break
            if sol is None:
                if self.log_ik:
                    self.log(f"    ik_path fail at point {len(qs)}/{len(pts)} p={np.round(p,3)} yaw={np.degrees(y):.0f} tilt={t:.1f}: last (err mm, tilt err, yaw err) = ({e*1000:.1f}, {te:.1f}, {he:.2f})")
                return None
            q = sol
            qs.append(q)
        return qs

    def reachable(self, xy, name):
        """Cheap IK-only reachability filter for a place/pick target (no collision search): can the TCP get to the grasp
        height above `xy` with an approach tilt within max_tilt, for some jaw heading? Cached."""
        key = (round(float(xy[0]), 4), round(float(xy[1]), 4), self.spec(name)[0])
        if key not in self._reach:
            typ, gh, rg, hh = self.spec(name)
            p = [xy[0], xy[1], self.w.L.top_at(xy) + 0.0008 + gh]
            ok = False
            for t in self.tilts:
                for yaw in YAWS[::6] + self.yaw_offset:
                    for sd in ([0.0, 0.2, 0.6, 1.0, 0.0], [0.0, -0.5, 0.3, 1.4, 0.0], [0.0, 0.5, 0.7, 0.5, 0.0]):
                        q5, e, te, he = self.kin.solve(p, yaw, t, np.array(sd), iters=60)
                        if e < 1e-3 and te < 2 and abs(he) < 0.05:
                            ok = True
                            break
                    if ok:
                        break
                if ok:
                    break
            self._reach[key] = ok
        return self._reach[key]

    def join_column(self, path6, qs, yaw, tilt, g, held=None, rel=None):
        """Descent column continuing the transport path: the column's TCP points are re-solved seeded from the end of
        `path6` so that both stay on the same IK branch (no joint-space jump at the join). Falls back to `qs`."""
        pts = [self.kin.fk(q)[0] for q in qs]
        tilt_e, yaw_e = self.kin.tilt_yaw_deg(path6[-1][:5])      # the transport may have drifted the tilt: continue with it
        n_ = len(pts)
        tl_ = [tilt_e + (tilt - tilt_e) * i / max(n_ - 1, 1) for i in range(n_)]       # taper from the arrival tilt to the grasp tilt
        new = self.ik_path(pts, [yaw_e] * n_, tl_, path6[-1][:5])
        if new is not None and np.abs(new[0] - path6[-1][:5]).max() < 0.05:
            cl = self.check(self.with_g(new, g), held, rel)
            if cl >= self.min_clear:
                return self.with_g(new[1:], g)
            self.log(f"  join_column: re-solved column clearance {cl*1000:.1f} mm, fallback")
        else:
            self.log(f"  join_column: IK {'fail' if new is None else 'jump %.2f' % np.abs(new[0] - path6[-1][:5]).max()}, fallback (tilt_e {tilt_e:.1f})")
        return self.with_g(qs[1:], g)

    def pan_for(self, xy):
        """Pan angle that points the arm at world point xy (pan 0 faces robot-forward; positive pan turns toward -x_local)."""
        L = self.w.L
        x0, y0, yaw = L.robots[self.k]
        c, s = np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw))
        d = np.asarray(xy[:2], float) - self.kin.pan_xy               # follows the carriage (simul rail)
        lx, ly = c * d[0] + s * d[1], -s * d[0] + c * d[1]
        return -np.arctan2(lx, ly)

    def yaw_order(self, yaws, xy=None):
        """Candidate jaw headings sorted by wrist-roll travel to reach them at the target `xy` (the roll that keeps the CURRENT roll
        while the pan turns toward the target gives heading = h_now - (pan_joint_target - pan_now) = h_now + q[0] + pan_for(xy): FK says heading = roll - pan_joint + const, and pan_for = -pan_joint). The search stops at the first heading with
        enough clearance, so the roll swing (and its torque / time) stays small."""
        q = self.q_now()
        _, a, j = self.kin.tilt_yaw(q[:5])
        h_now = np.arctan2(j[1], j[0])
        y0 = h_now
        if xy is not None:
            y0 = h_now + q[0] + self.pan_for(xy)      # FK: heading = roll - pan_joint + const, and pan_for(xy) = -pan_joint(xy) (measured by IK, both arms, both robots); the roll is kept (#422)
        yaws = np.asarray(yaws, float)
        d = np.abs((yaws - y0 + np.pi) % (2 * np.pi) - np.pi)
        order = yaws[np.argsort(d)]
        w = getattr(self, "roll_window", None)
        if w is not None and xy is not None:
            # keep only headings whose roll stays within +-w of zero (the real long arm's wrist camera cable: a plan swinging the roll 204-309 deg
            # through a cluster of table pieces was refused, 2026-12-03), nearest roll first. Measured on this model (twin kin, 15 poses): heading =
            # roll - pan + c, the pan with a MINUS sign (the ordering above assumes plus, so its 'least roll travel' order is off: #422)
            c = h_now - q[4] + q[0]
            r = (yaws + self.pan_for(xy) - c + np.pi) % (2 * np.pi) - np.pi
            ok = np.abs(r) <= w
            if ok.any():
                return yaws[ok][np.argsort(np.abs(r[ok] - q[4]))]
        return order

    def with_g(self, qs, g):
        return [np.append(q, g) for q in qs]

    @staticmethod
    def densify(qs6, step=0.03):
        """Insert joint-space interpolants so that no two consecutive samples differ by more than `step` rad (the arm
        sweeps between IK waypoints, so collisions must be checked on the joint path, not only at the waypoints)."""
        out = [np.asarray(qs6[0], float)]
        for a, b in zip(qs6[:-1], qs6[1:]):
            a, b = np.asarray(a, float), np.asarray(b, float)
            n = max(1, int(np.ceil(np.abs(b[:5] - a[:5]).max() / step)))
            out += [a + (b - a) * i / n for i in range(1, n + 1)]
        return out

    def check(self, qs6, held=None, rel=None, ignore=()):
        worst = 1.0
        for q in self.densify(qs6):
            worst = min(worst, self.cl.min_dist(q, held, rel, ignore))
            if worst < self.min_clear:
                return worst
        return worst

    def check_pieces(self, qs6, held=None, rel=None):
        """Like check() against the PIECES only (arm, gripper and wrist housing; no board, tray or floor)."""
        worst = 1.0
        for q in self.densify(qs6):
            worst = min(worst, self.cl.min_dist(q, held, rel, statics=False))
            if worst < self.min_clear:
                return worst
        return worst

    def check_leaving(self, qs6, held=None, rel=None):
        """Like check() for a path that STARTS in contact range (just grasped / just released): the clearance may
        be below self.min_clear (but not negative) over an initial stretch, and must stay >= self.min_clear from then on."""
        ds = []
        for q in self.densify(qs6):
            d = self.cl.min_dist(q, held, rel)
            ds.append(d)
            if ds[0] < self.min_clear and d < self.min_clear and len(ds) > 1 and d < min(ds[:-1]) - 1e-4 and d < self.min_clear:
                return min(ds)          # got worse while already tight
            if len(ds) > 8 and all(x < self.min_clear for x in ds[-8:]):
                return min(ds)
        k = next((i for i, d in enumerate(ds) if d >= self.min_clear), len(ds))
        if k == len(ds) or min(ds[k:]) < self.min_clear or min(ds[:k] or [1]) < -0.0003:
            return min(ds)
        return min(ds[k:])          # >= min_clear: the real minimum clearance after the leaving stretch

    def held_clear(self, qs6, held, rel):
        """#261: the smallest clearance of the HELD piece itself along a path (an arm link close to a neighbour is not made worse by the piece's in-jaw tilt)."""
        m = 1.0
        for q in self.densify(qs6):
            self.cl.min_dist(q, held, rel)
            m = min(m, self.cl.held_best)
        return m

    def tilt_margin_ok(self, cl, qs6, held, rel, extra):
        """cl >= min_clear + extra, where the extra (a held knight's in-jaw tilt) only has to hold for the held piece's own clearance."""
        if cl >= self.min_clear + extra:
            return True
        return cl >= self.min_clear and self.held_clear(qs6, held, rel) >= self.min_clear + extra

    def line(self, p0, p1, n=None):
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        n = n or max(2, n_steps(np.linalg.norm(p1 - p0), STEP) + 1)
        return [p0 + (p1 - p0) * i / (n - 1) for i in range(n)]

    # ---- vertical column at (x, y) ---------------------------------------------------------------
    def column(self, xy, z_hi, z_lo, yaw_j, tilt, q_seed, leans=None):
        """Vertical TCP column from z_hi (or the highest reachable top below it, in 12 mm steps) down to z_lo."""
        for lean in (LEANS if leans is None else leans):          # straight column first (lowering the start if needed); lean only as a fallback
            zh = z_hi
            while zh > z_lo + 0.035:
                pts = self.line([xy[0], xy[1], zh], [xy[0], xy[1], z_lo])
                n = len(pts)
                tl = [tilt + lean * (1 - i / max(n - 1, 1)) for i in range(n)]      # lean at the top, straight at the grasp
                qs = self.ik_path(pts, [yaw_j] * n, tl, q_seed)
                if qs is not None:
                    if COLUMN_CEIL_MARGIN > 0.0 and zh < z_hi - 1e-9 and zh - COLUMN_CEIL_MARGIN > z_lo + 0.035:
                        # the nominal top is above the jaws-vertical IK ceiling here, so this top is AT the ceiling (the highest reachable): the arm that retreats to it can neither rise nor
                        # move sideways at that height afterwards (#113: dubrovnik_375 seed 3, the long travel to a far square). Back off from the ceiling by the margin when that top is reachable too.
                        zh2 = zh - COLUMN_CEIL_MARGIN
                        pts2 = self.line([xy[0], xy[1], zh2], [xy[0], xy[1], z_lo])
                        n2 = len(pts2)
                        qs2 = self.ik_path(pts2, [yaw_j] * n2, [tilt + lean * (1 - i / max(n2 - 1, 1)) for i in range(n2)], q_seed)
                        if qs2 is not None:
                            return qs2
                    return qs
                zh -= 0.012
        return None

    def tcp_from_center(self, c_xy, r_g, yaw_j):
        """TCP xy so the fixed pad stands GRIP_MARGIN off a piece centred at c_xy: TCP = c + (r_g+margin) j."""
        j = np.array([np.cos(yaw_j), np.sin(yaw_j)])
        return np.asarray(c_xy, float) + (r_g + self.grip_margin) * j

    # ---- grasp search ------------------------------------------------------------------------------
    def _variant(self, knobs):
        """Context manager: planner settings of one CLEAR_VARIANTS entry, restored on exit."""
        import contextlib

        @contextlib.contextmanager
        def ctx():
            saved = (self.wide_search, self.yaw_offset, self.open_extra, self.cl.housing_veto, self.gh_bias, self.lean_search, self.slide_in)
            self.wide_search = knobs.get("wide", False)
            if "gh_bias" in knobs:
                self.gh_bias = self.gh_bias + knobs["gh_bias"]
            if "lean_search" in knobs:
                self.lean_search = knobs["lean_search"]
            if "slide_in" in knobs:
                self.slide_in = knobs["slide_in"]
            if "yaw_deg" in knobs:
                self.yaw_offset = self.yaw_offset + float(np.deg2rad(knobs["yaw_deg"]))
            if "open_extra" in knobs:
                self.open_extra = min(self.open_extra, knobs["open_extra"])
            if "housing_veto" in knobs:
                self.cl.housing_veto = knobs["housing_veto"]
            try:
                yield
            finally:
                self.wide_search, self.yaw_offset, self.open_extra, self.cl.housing_veto, self.gh_bias, self.lean_search, self.slide_in = saved
        return ctx()

    def _work(self):
        """Planner work done so far: IK residual evaluations + 20 x clearance evaluations (deterministic counters, never the clock)."""
        return self.kin.n_res + 20 * self.cl.n_calls

    def _over_budget(self):
        """True once the running clearance search has spent CLEAR_SEARCH_MAX_EVALS of work; checked per heading inside a variant, so one variant cannot run on for minutes (unreachable squares)."""
        lim = getattr(self, "_cs_limit", None)
        if lim is not None and self._work() > lim:
            self._budget_hit = True
            return True
        return False

    def _plan_nb(self, kind, name, p):
        """Neighbour clearance (m) of a grasp / put-down plan as the MEASURE sees it: the wrist-camera housing counts as a plain minimum (HOUSING_VETO makes it only veto in the planner's own checks, so a
        grasp whose housing is 2.6 mm from a neighbour read 5 mm in the planner and 2.6 mm in the trace). -1 when there is no plan, 10 m lower for a blocked plan."""
        if p is None:
            return -1.0
        hv, self.cl.housing_veto = self.cl.housing_veto, MOUNT_REACH
        try:
            if kind == "grasp":
                nb = self.check(self.with_g(p["qs"], p["g_open"]), ignore=(name,))
            else:
                nb = min(self.check(self.with_g(p["qs"], self.grasp_plan["g_hold"]), name, self.rel), self.check(self.with_g(p["qs"], p["g_open"]), name, self.rel))
        finally:
            self.cl.housing_veto = hv
        return nb - (10.0 if p.get("blocked") else 0.0)

    def _clear_search(self, kind, name, plan, fn):
        """#232: `plan` keeps less than PREF_CLEAR to the neighbours (housing included): re-run `fn()` under each CLEAR_VARIANTS entry, with the housing steering, and return the plan with the largest neighbour
        clearance. The plain plan stays unless a variant beats it. Logs what was tried."""
        import time
        if not self.clear_search or getattr(self, "_in_clear_search", False) or plan is None:
            return plan                      # plan None = no heading at all solves (an unreachable square): there is nothing to improve, and every variant would fail slowly (#307)
        nb0 = self._plan_nb(kind, name, plan)
        if nb0 >= PREF_CLEAR:
            return plan
        self._in_clear_search = True
        self._col_cache = {}
        self._budget_hit = False
        self._cs_limit = self._work() + CLEAR_SEARCH_MAX_EVALS
        t0, n0 = time.time(), self._work()
        tried, best, best_nb, best_lab = [dict(name="default", nb_mm=round(nb0 * 1000, 2))], plan, nb0, "default"
        try:
            for lab, knobs in CLEAR_VARIANTS:
                if self._over_budget():
                    tried.append(dict(name=lab, nb_mm=None, why=f"work budget {CLEAR_SEARCH_MAX_EVALS} used"))
                    break
                e0 = self._work()
                with self._variant(dict(knobs, housing_veto=MOUNT_REACH)):
                    p = fn()
                    nb = self._plan_nb(kind, name, p)
                tried.append(dict(name=lab, evals=self._work() - e0, nb_mm=None if p is None else round(nb * 1000, 2), tilt=None if p is None else p["tilt"], yaw=None if p is None else round(float(np.degrees(p["yaw"])))))
                if nb > best_nb:
                    best, best_nb, best_lab = p, nb, lab
                if best_nb >= PREF_CLEAR:
                    break
                if self._budget_hit:
                    tried.append(dict(name="(stopped)", nb_mm=None, why=f"work budget {CLEAR_SEARCH_MAX_EVALS} used inside '{lab}'"))
                    break
        finally:
            self._in_clear_search = False
            self._col_cache = None
            self._cs_limit = None
        if time.time() - t0 > SAFETY_NET_S:
            self.log(f"  WARNING clearance search ({kind} {name}) took {time.time() - t0:.0f} s of wall clock (safety net, nothing was cut short)")
        self.clear_alts.append(dict(kind=kind, piece=name, chosen=best_lab, nb_mm=round(best_nb * 1000, 2), evals=self._work() - n0, search_s=round(time.time() - t0, 1), tried=tried))
        self.log(f"  clearance search ({kind} {name}): {tried[0]['nb_mm']} mm -> {best_nb*1000:.2f} mm with '{best_lab}'; tried " + "; ".join(f"{t['name']} {t['nb_mm']}" for t in tried[1:]))
        return best

    def plan_descent(self, name, c_xy, q_seed, z_top, held_check=None):
        return self._clear_search("grasp", name, self._plan_descent_contract(name, c_xy, q_seed, z_top, held_check), lambda: self._plan_descent_contract(name, c_xy, q_seed, z_top, held_check))

    def _plan_descent_contract(self, name, c_xy, q_seed, z_top, held_check=None):
        """Best (yaw, tilt, qs_down(5-vectors), clearance) to grasp piece `name` centred at c_xy. Grasp contract first (stand-off + opening from the
        descent upper-bound radius); when that leaves less than 5 mm to the neighbours (crowded: castling, pawns beside the king), or does not fit at
        all, the tight plan with the radius at the grip."""
        if self.rg_upper and self.rg_plan(name) > self.spec(name)[2] + 1e-6:
            p1 = self._plan_descent(name, c_xy, q_seed, z_top, upper=True)
            if p1 is not None and not p1.get("blocked") and p1.get("nb", 1.0) >= PREF_CLEAR:
                return p1
            p2 = self._plan_descent(name, c_xy, q_seed, z_top, upper=False)
            if p2 is not None and not p2.get("blocked"):
                p2["contract"] = False
                return p2
            return p2 if p1 is None else (p1 if p2 is None else (p2 if p1.get("blocked") else p1))
        return self._plan_descent(name, c_xy, q_seed, z_top, upper=False)

    def grasp_tol(self):
        """cb-rix3: how far (m) the piece may stand from where a descent aims before the fixed-pad-first grasp stops being safe. Derived from the jaw: it opens `open_extra` beyond the piece diameter, the
        fixed pad stands GRIP_MARGIN off one side before the slide, so a shift eats the margin on one side and the opening on the other: tol = (open_extra - 2 x GRIP_MARGIN) / 2 = 1.7 mm at the
        default 9 mm opening (the measured Nov 21 tolerance, about -2.8 / +6 mm along the jaw axis, is looser along one direction; this is the conservative circle)."""
        return max((self.open_extra - 2 * self.grip_margin) / 2, 0.0005)

    def slide_nb(self, name, c_xy, yaw, tilt, qs, g_open, rg_up):
        """cb-rix3: clearance (m, to everything but the grasped piece) of the pose the fixed-pad-first slide (`_seat_fixed_pad`) would take from the end of descent `qs`; 1.0 when no slide is
        planned. A heading whose slide is refused ('the slide would meet a neighbour') leaves the fixed pad ~6 mm off the piece and the jaw closes on a pushed piece or on nothing (Nov 21 offset
        pieces; e7e5 with the pawn 2 mm toward f7): such a heading must lose to one whose slide is clear."""
        typ, gh, rg_grip, hh = self.spec(name)
        if typ not in FIXED_PAD_TYPES:
            return 1.0
        move = (rg_up + self.grip_margin - rg_grip) - FIXED_PAD_TOUCH
        if move < 5e-4 or move > 0.02:
            return 1.0
        j = np.array([np.cos(yaw), np.sin(yaw)])
        tcp = np.asarray(self.kin.fk(qs[-1])[0], float).copy()
        tcp[:2] -= move * j
        qn = self.ik_path([tcp], [yaw], [tilt], qs[-1])
        if qn is None:
            return -1.0
        return self.check(self.with_g(qn, g_open), ignore=(name,))

    def _plan_descent(self, name, c_xy, q_seed, z_top, upper=True):
        typ, gh, rg, hh = self.spec(name)
        zb = self.w.L.top_at(c_xy)
        if upper:
            rg = self.rg_plan(name)                 # stand-off and opening from the descent upper-bound radius (the closure/hold still use the radius at the grip)
        gap = 2 * rg + self.open_extra
        g_open = self.g_for_gap(gap)
        best = None
        found = None                     # wide_search: the best acceptable grasp over the tilts tried so far
        for tilt in self.tilts_for(c_xy):
            cands = []
            yaws_here = self.yaw_order(YAWS + self.yaw_offset, c_xy)
            if self.wide_search and WIDE_TOP_K and not self.lean_search:
                # #307 speed: the column IK (30 waypoints, ~0.25 s) is the whole cost of the search. The grasp pose is the tightest point of a column, so rank the headings by the neighbour clearance of the
                # grasp pose alone (one IK solve) and plan the columns of the best WIDE_TOP_K only; headings whose grasp pose does not solve from the seed are kept last (the column may still solve).
                ranked, unsolved = [], []
                for yaw in yaws_here:
                    tcp_ = self.tcp_from_center(c_xy, rg, yaw)
                    qb = self.ik_path([np.array([tcp_[0], tcp_[1], zb + gh])], [yaw], [tilt], q_seed)
                    if qb is None:
                        unsolved.append(yaw)
                    else:
                        ranked.append((self.cl.min_dist(self.with_g(qb, g_open)[-1], None, None, (name,)), yaw))
                ranked.sort(key=lambda t: -t[0])
                yaws_here = [y for _, y in ranked] + unsolved          # best grasp-pose clearance first, then the headings whose grasp pose did not solve from the seed (the column, a continuation from its top, may still solve there: lean B-wood board 2, Nh5)
            n_cols, n_acc = 0, 0
            for yaw in yaws_here:
                if self._over_budget():
                    break                      # #307: the work budget of the clearance search is enforced inside the variant (the best so far is returned)
                if self.wide_search and WIDE_TOP_K and n_cols >= WIDE_TOP_K and n_acc > 0:
                    break                      # the best WIDE_TOP_K columns are planned; the rest only when none of them cleared the floor (then every remaining heading is tried: the same deterministic fall-through the verify retry of #322 needs)
                n_cols += 1
                tcp = self.tcp_from_center(c_xy, rg, yaw)
                for lns in ([None] if not self.lean_search else [(l_,) for l_ in (0.0, 15.0, -15.0, 30.0, -30.0, 45.0, -45.0)]):
                    ck = None
                    if self._col_cache is not None:       # the variants of one clearance search share the columns (they differ in jaw opening, housing steering, heading grid): IK is the cost
                        ck = (np.round(tcp, 7).tobytes(), round(zb + z_top, 7), round(zb + gh, 7), round(float(yaw), 9), tilt, np.asarray(q_seed, float).tobytes(), lns)
                    if ck is not None and ck in self._col_cache:
                        qs = self._col_cache[ck]
                    else:
                        qs = self.column(tcp, zb + z_top, zb + gh, yaw, tilt, q_seed, leans=lns)
                        if ck is not None:
                            self._col_cache[ck] = qs
                    if qs is None:
                        continue
                    if self.wide_search and found is not None and self.cl.min_dist(self.with_g(qs, g_open)[-1], None, None, (name,)) <= found["nb"]:
                        continue                          # the grasp pose is the tightest point of the column: its neighbour clearance bounds the whole path's, so this heading cannot beat `found`
                    cl = self.check(self.with_g(qs, g_open), ignore=())
                    if typ == "knight" and KNIGHT_HEAD_CHECK and cl >= self.min_clear:
                        hc = self.cl.head_min(np.append(qs[-1], self.g_for_gap(2 * radius_at(typ, gh, self.w.L.piece_scale, self.w.L.piece_set) * 0.97)), name, zb + gh + 0.008, self.knight_facings(name))
                        self.log(f"    knight head check yaw {np.degrees(yaw):.0f} tilt {tilt}: worst {hc*1000:.2f} mm {self.cl.last_head} per-facing {self.cl.last_per} (z_max {(gh + 0.008)*1000:.1f} mm over the board)")
                        if hc < 0.0005:
                            cl = min(cl, hc)          # the gripper body would meet the head/neck of the knight at the closed jaws, whichever way it faces
                    cands.append((cl, yaw, tilt, qs))
                    if self.wide_search and cl >= self.min_clear and self.check(self.with_g(qs, g_open), ignore=(name,)) >= self.nb_min:
                        n_acc += 1              # an ACCEPTABLE heading (clear of the target and of the neighbours): the fall-through past the best WIDE_TOP_K stops only after one of those
                    if self.lean_search:
                        self.log(f"    lean {lns[0]:+.0f} yaw {np.degrees(yaw):.0f} tilt {tilt}: clearance {cl*1000:.1f} mm")
                    if cl >= GOOD_CLEAR:
                        break
                if self.slide_in and not (cands and cands[-1][0] >= GOOD_CLEAR):
                    # horizontal approach: descend vertically OFF to the side (beyond the piece, along the jaw axis), then slide in at the grasp height
                    j_ = np.array([np.cos(yaw), np.sin(yaw)])
                    for D in (0.05, 0.08):
                        x0 = tcp + D * j_
                        pts = self.line([x0[0], x0[1], zb + z_top], [x0[0], x0[1], zb + gh]) + self.line([x0[0], x0[1], zb + gh], [tcp[0], tcp[1], zb + gh])[1:]
                        qs = self.ik_path(pts, [yaw] * len(pts), [tilt] * len(pts), q_seed)
                        if qs is None:
                            continue
                        cl = self.check(self.with_g(qs, g_open), ignore=())
                        cands.append((cl, yaw, tilt, qs))
                        self.log(f"    slide D={D} yaw {np.degrees(yaw):.0f} tilt {tilt}: clearance {cl*1000:.1f} mm")
                        if cl >= self.min_clear:
                            break
                if cands and cands[-1][0] >= GOOD_CLEAR:          # good enough: stop searching headings (planning time)
                    break
            good = [c for c in cands if c[0] >= self.min_clear]
            if good:
                # the clearance above includes the piece being grasped (always ~the pad margin). A grasp must ALSO keep nb_min to everything else: the
                # headings are ranked by the clearance to the neighbours, and when none keeps nb_min the plan is BLOCKED (never a grasp into the neighbours)
                nb = [(self.check(self.with_g(c[3], g_open), ignore=(name,)), c) for c in good]
                okn = [t for t in nb if t[0] >= self.nb_min]
                if len(okn) > 1 or (okn and typ in FIXED_PAD_TYPES):
                    # cb-rix3: a heading whose fixed-pad slide would be refused (it meets a neighbour) leaves the pad ~6 mm off the piece: drop it when another heading's slide is clear
                    slid = [t for t in okn if self.slide_nb(name, c_xy, t[1][1], t[1][2], t[1][3], g_open, rg) >= max(self.nb_min, 0.0006)]
                    if slid:
                        okn = slid
                if okn:
                    bnb, b = max(okn, key=lambda t: t[0]) if self.rank_neighbours else (okn[0][0], max((t[1] for t in okn), key=lambda c: c[0]))
                    cand = dict(clear=b[0], yaw=b[1], tilt=b[2], qs=b[3], g_open=g_open, gap=gap, rg=rg, gh=gh, nb=bnb, contract=bool(upper))
                    if not self.wide_search or bnb >= PREF_CLEAR:
                        return cand if found is None or bnb >= found["nb"] else found
                    if found is None or bnb > found["nb"]:
                        found = cand
                    continue
                self.log(f"  grasp tilt {tilt}: {len(good)} headings clear the target but none keeps {self.nb_min*1000:.1f} mm to the neighbours (best {max(t[0] for t in nb)*1000:.1f} mm)")
                bnb, b = max(nb, key=lambda t: t[0])
                if best is None or bnb > best.get("nb", -1.0):
                    best = dict(clear=min(b[0], bnb), yaw=b[1], tilt=b[2], qs=b[3], g_open=g_open, gap=gap, rg=rg, gh=gh, nb=bnb)
                continue
            if cands:
                self.log(f"  grasp tilt {tilt}: {len(cands)} IK-feasible yaws, best clearance {max(c[0] for c in cands)*1000:.1f} mm")
            if cands and (best is None or max(c[0] for c in cands) > best["clear"]):
                b = max(cands, key=lambda c: c[0])
                best = dict(clear=b[0], yaw=b[1], tilt=b[2], qs=b[3], g_open=g_open, gap=gap, rg=rg, gh=gh)
        if found is not None:
            return found
        return None if best is None else {**best, "blocked": True}

    # ---- execution helpers --------------------------------------------------------------------------
    def _install_exec_check(self):
        """The executor's final clearance check of the exact commanded stream. WEAK: `srv` outlives this Motion, and a strong bound method here kept every discarded Motion (with its model copy) alive."""
        self.srv.exec_check = weak_check(self._exec_clear, lambda qs, floor=True: np.full(len(qs), 1.0))
        self.srv.exec_check_pieces = weak_check(self._exec_clear_pieces, lambda qs: np.full(len(qs), 1.0))        # the tracking monitor's clearance-aware cap: pieces, trays only

    def _exec_clear_pieces(self, qs):
        return self._exec_clear(qs, floor=False)

    def _exec_clear(self, qs, floor=True):
        """Clearance (m) of each sampled configuration of the executed path against every piece (the one being handled ignored), the trays (and the floor, unless floor=False)."""
        ig = (self.focus,) if self.focus else ()
        out = []
        for q in qs:
            d, who = self.cl.min_dist(q, self.held, self.rel, ignore=ig, detail=True, floor=floor, inflate=False)
            out.append(d)
        return out

    def _go(self, qs6, defer=False):
        """Queue a joint path; unless `defer`, execute everything queued as one smooth trajectory. Slow (cap SLOW_FRAC)
        wherever the TCP is below `z_slow` (close to pieces), free-space speed above it. Deferred paths are merged with
        the next one so the arm does not stop between a retreat and the following transport."""
        z_slow = self.w.L.top_max + SLOW_ZONE * (self.tall / REF_KING_H)        # slow near the pieces: the zone follows the actual tallest piece
        L = self.w.L
        x0, y0, yaw = L.robots[self.k]
        fwd = np.array([-np.sin(np.deg2rad(yaw)), np.cos(np.deg2rad(yaw))])
        for q in qs6:
            p = self.kin.fk(q[:5])[0]
            # slow only near the work area (ahead of the base), not while folding back toward home
            near_work = (p[:2] - self._base_xy()) @ fwd > 0.085
            self._pq.append(np.asarray(q, float))
            self._pc.append(SLOW_FRAC if (p[2] < z_slow and near_work) else 1.0)
        if not defer:
            self.flush()

    def _held_info(self):
        """timelaw.HeldPiece for the piece in the jaws (mass from the model, CoG in the gripper frame from the believed hold pose `rel`)."""
        from .timelaw import HeldPiece
        w, n = self.w, self.held
        typ, gh, rg, hh = self.spec(n)
        r_b, _h = self.piece_dims(n)
        m = float(w.m.body_mass[w.bid[n]])
        Tp = np.eye(4)
        cog_p = np.array([0.0, 0.0, 0.4 * hh, 1.0])                                # piece frame: origin = base centre
        p, R = self.kin.fk(self.q_now()[:5])
        gb = self.rb["gbody"]
        Tg = np.eye(4)
        Tg[:3, :3], Tg[:3, 3] = self.kin.d.xmat[gb].reshape(3, 3), self.kin.d.xpos[gb]
        cog_w = (Tg @ self.rel @ cog_p)[:3]
        from .timelaw import slip_limits
        mu_ = self.w.jaw_mu                                                                   # this world's pad friction
        axis_a = slip_limits(typ + "_low", mu_) if self.gh_bias < -0.008 else None        # the castle rook's low grasp on the flared base has its own measured row
        if axis_a is None:
            axis_a = slip_limits(typ, mu_)
        return HeldPiece(typ=typ, mu=mu_, axis_a=axis_a, mass=m, cog_local=R.T @ (cog_w - p), r_base=r_b, h_cog=0.4 * hh, 
                         board_top=self.w.L.top_at(p[:2]),
                         top_at=None if self.w.L.surface is None else self.w.L.surface.height)

    def _emit(self, typ, piece=None, sq=None, text=""):
        if self.emit is not None:
            self.emit(typ, piece, sq, text)

    def _robot_touches(self, name):
        """Names of this robot's MOVING-jaw geoms the piece is in contact with (empty = clear)."""
        w = self.w
        gs = set(int(g) for g in self.cl.piece_g[name])
        out = set()
        for i in range(w.d.ncon):
            c = w.d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            if g1 in gs or g2 in gs:
                o = g2 if g1 in gs else g1
                if o in gs:
                    continue
                bn = w.m.body(w.m.geom_bodyid[o]).name
                if len(bn) > 2 and bn[0] == "r" and bn[1].isdigit() and "moving_jaw" in bn:          # the fixed jaw cannot be opened away from
                    out.add(f"{bn}/{o}")
        return sorted(out)

    def _grasp_diag(self, name, plan):
        """IK_GRASP_DIAG: while the piece is held, every 5th tick: its offset from the TCP (along the jaw axis / vertical, mm), tilt, and every gripper contact with it:
        the contact normal's elevation angle theta above the horizontal (squeeze-out needs tan(theta) >= mu), the contact height above the board (mm) and the normal force."""
        w = self.w
        gs = set(int(g) for g in self.cl.piece_g[name])
        n0 = [0]
        j = np.array([np.cos(plan["yaw"]), np.sin(plan["yaw"])])

        hist = []
        act = self.rb["act"][5]
        jq = self.rb["qadr"][5]
        dof = int(w.m.jnt_dofadr[int(np.flatnonzero(w.m.jnt_qposadr == jq)[0])])

        def hook(srv):
            n0[0] += 1
            hist.append(srv.d.site_xpos[self.rb["site"]].copy())
            if self.held != name or n0[0] % 5:
                return
            acc = ((hist[-1] - 2 * hist[-2] + hist[-3]) / srv.dt ** 2) if len(hist) >= 3 else np.zeros(3)
            tcp = srv.d.site_xpos[self.rb["site"]]
            off = w.pos(name) - tcp
            cs = []
            f6 = np.zeros(6)
            for i in range(w.d.ncon):
                c = w.d.contact[i]
                g1, g2 = int(c.geom1), int(c.geom2)
                if (g1 in gs) == (g2 in gs):
                    continue
                o = g2 if g1 in gs else g1
                if w.m.geom_bodyid[o] == 0 or not (w.m.body(w.m.geom_bodyid[o]).name.startswith("r%d_" % self.k)):
                    continue
                mujoco.mj_contactForce(w.m, w.d, i, f6)
                th = float(np.degrees(np.arcsin(np.clip(abs(c.frame[2]), 0, 1))))
                cs.append((f"{th:.0f}deg", f"h{1000 * (c.pos[2] - w.L.board_top):.0f}mm", f"N{f6[0]:.2f}"))
            self.log(f"GRASP_SERVO {name} t{n0[0]}: gripper ctrl {w.d.ctrl[act]:.3f} rad, actuator force {w.d.actuator_force[act]:+.3f} N.m (cap 1.0), jaw q {w.d.qpos[jq]:.3f} rad qd {w.d.qvel[dof]:+.3f} rad/s, TCP accel {np.linalg.norm(acc):.2f} m/s2 (z {acc[2]:+.2f})")
            self.log(f"GRASP_DIAG {name} t{n0[0]}: offset along jaw {1000 * float(off[:2] @ j):+.1f} mm, vertical {1000 * float(off[2]):+.1f} mm, tilt {w.tilt_deg(name):.1f}, contacts {cs}")
        self.srv.hooks.append(hook)
        self._grasp_hook = hook

    def _retreat_diag(self, name):
        """IK_RETREAT_DIAG: per control tick of the retreat, the released piece's height above the board and every contact it has (geom names, gap mm)."""
        w = self.w
        gs = set(int(g) for g in self.cl.piece_g[name])
        n0 = [0]
        xy0 = [w.pos(name)[:2].copy()]

        def hook(srv):
            cs = []
            for i in range(w.d.ncon):
                c = w.d.contact[i]
                g1, g2 = int(c.geom1), int(c.geom2)
                if g1 in gs or g2 in gs:
                    o = g2 if g1 in gs else g1
                    if o in gs or w.m.geom_bodyid[o] == 0:
                        continue
                    cs.append(w.m.body(w.m.geom_bodyid[o]).name + "/" + (w.m.geom(o).name or str(o)))
            self.log(f"RETREAT_DIAG tick {n0[0]} piece z {1000 * (w.pos(name)[2] - w.L.board_top):.1f} mm tilt {w.tilt_deg(name):.0f} shift {1000 * np.linalg.norm(w.pos(name)[:2] - xy0[0]):.1f} mm grip {srv.q()[5]:.3f} cmd {srv.q_cmd[5]:.3f} contacts {sorted(set(cs))[:6]}")
            n0[0] += 1
        return hook

    def _ev(self, label):
        self.ev.append((label, round(self.srv.t, 2)))

    def flush(self):
        if self._pq:
            t0 = self.srv.t
            sink_pts, sink_f0 = None, 0
            if self.plan_sink is not None:
                sink_pts = [self.kin.fk(q[:5])[0] for q in (self._pq[:: max(1, len(self._pq) // 50)] + self._pq[-1:])]      # the END of the path included (it was dropped: the deviation measure then read several mm too high)
                sink_f0 = getattr(getattr(self, "trace", None), "frames", lambda: 0)()
            try:
                ds_ = [self.cl.min_dist(q, self.held, self.rel, ignore=(self.focus,) if self.focus else ()) for q in self.densify(self._pq)[::3]]
                self.clear_log.append((self._kind, round(float(min(ds_)) * 1000, 2)))
            except Exception:
                pass
            if os.environ.get("IK_EXEC_CHECK", "1") == "1":
                self._install_exec_check()
            _diag = None
            if self._kind == "retreat" and self._placed and os.environ.get("IK_RETREAT_DIAG"):
                _diag = self._retreat_diag(self._placed)
                self.srv.hooks.append(_diag)
            _lost = None
            if self.held is not None and getattr(self, "grasp_plan", None) and self._kind in ("carry", "transport", "approach", "retreat") and self.piece_lost_mode != "0":
                _lost = piece_lost_monitor(float(getattr(self, "hold_q", None) if getattr(self, "hold_q", None) is not None else self.grasp_plan["g_hold"]), self.log, self.piece_lost_events, self.held, self._kind, raise_exc=(self.piece_lost_mode == "correct"),
                                           tcp_xy=lambda: self.srv.d.site_xpos[self.rb["site"]][:2])
                self.srv.hooks.append(_lost)
            self.srv.run_kind = self._kind
            self.srv.held_info = self._held_info() if (self.held is not None and Servo.TIME_LAW == "topp") else None
            try:
                (self.srv.run_mj(self._pq) if Servo.MINJERK else self.srv.run(self._pq, self._pc))
            except TrackingError as e:
                self._pq, self._pc = [], []
                raise Fail("tracking", str(e))
            except TorqueInfeasible as e:
                self._pq, self._pc = [], []
                raise Fail("torque", str(e))
            except SimOverflow as e:                # #432: MuJoCo's own arena / stack overflow: a failed move with a clear reason, not a dead process
                self._pq, self._pc = [], []
                raise Fail("sim_overflow", str(e))
            except PieceLost:
                self._pq, self._pc = [], []
                raise
            finally:
                if _diag is not None:
                    self.srv.hooks.remove(_diag)
                if _lost is not None and _lost in self.srv.hooks:
                    self.srv.hooks.remove(_lost)
            if self._kind == "retreat" and self._placed:
                nm_, self._placed = self._placed, None
                if self.w.pos(nm_)[2] > self.w.L.top_at(self.w.pos(nm_)[:2]) + 0.010:           # the released piece rode up with the retreat (stuck in the jaws): fail loudly, never carry on
                    raise Fail("release", f"{nm_} lifted with the retreat")
            if self.plan_sink is not None:
                self.plan_sink(dict(robot=self.k, kind=self._kind, pts=[[round(float(v), 4) for v in p] for p in sink_pts], t0_frame=sink_f0))
            self.log(f'  traj {len(self._pq)} pts {self.srv.t - t0:.2f}s slow_frac={np.mean(np.array(self._pc) < 1):.2f} minT={self.srv.last_run["L"]:.2f}')
            self._pq, self._pc = [], []

    def q_now(self):
        """Joint vector the arm will have once everything queued has run."""
        return self._pq[-1].copy() if self._pq else (self.srv.q_cmd if self.srv.q_cmd is not None else self.srv.q()).copy()

    def tcp_z(self):
        return float(self.kin.fk(self.srv.q()[:5])[0][2])

    def current_hover(self):
        return self.srv.q()


    # ---- carry height from the corridor (#109) ----------------------------------------------------
    def _corridor_on(self):
        """The corridor carry applies to ordinary carries only. A castling rook (slide-in / lean search / the low grasp on the flared base, `gh_bias` < -8 mm) is carried right past the king with
        under 1 cm of clearance: there the low carry tripped the tracking monitor (17-ply corridor-only run, O-O: tool tip 5.9 mm off a path planned with 3 mm of allowance) and dragged the king, so it keeps the old ladder."""
        return CARRY_CORRIDOR and not (self.slide_in or self.lean_search or self.gh_bias < -0.008)

    def piece_dims(self, n):
        """(max radius m, height m) of piece n (scaled set)."""
        typ = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}[self.w.typ[n]]
        s, ps = self.w.L.piece_scale, self.w.L.piece_set
        return float(max(PIECE_SETS[ps][typ]["r"])) * 1e-3 * s, float(PIECE_SETS[ps][typ]["h"]) * s

    def obstacles(self, exclude=()):
        """(name, xy, r, h) of every piece standing on a board square, except `exclude` (and the piece in the hand)."""
        out = []
        for n in self.w.names:
            if n in exclude or self.w.where.get(n, ("",))[0] != "sq":
                continue
            r, h = self.piece_dims(n)
            out.append((n, self.perc_xy(n), r + self.perc_sigma(n), h))      # the planner's view: the believed xy, the radius widened by k x sigma (a tuple (name, xy, r, h) as ever)
        return out

    def perc_xy(self, n):
        """Where the PLANNER believes piece n stands (xy): w.perceived, else the physics' true pose."""
        per = getattr(self.w, "perceived", None)
        if per and n in per:
            return np.array(per[n][:2], float)
        return np.asarray(self.w.pos(n)[:2], float).copy()

    def perc_sigma(self, n):
        """k x sigma (m) of the perceived position of n; 0 when n is not perceived (true pose)."""
        per = getattr(self.w, "perceived", None)
        return float(getattr(self.w, "perceived_k", 2.0)) * float(per[n][2]) if per and n in per else 0.0

    def set_perceived(self, n, xy, sigma):
        """The planner's new belief about piece n (the wrist look at the hover: xy, sigma ~1 mm). A no-op unless perception is on (w.perceived is a dict)."""
        if getattr(self.w, "perceived", None) is not None:
            self.w.perceived[n] = (float(xy[0]), float(xy[1]), float(sigma))

    def entry_len(self, target_xy):
        """Height of the point where the carry joins the descent column, above the landing TCP: the carried piece's base must clear the tallest
        neighbour of the target square by CARRY_MARGIN (and 12 mm at least: it comes down vertically from there)."""
        r_h, _ = self.piece_dims(self.held)
        h, _nm = _carry.corridor_height(np.asarray(target_xy, float)[None, :2], r_h, self.obstacles(exclude=(self.held,)))
        return max(h + _carry.CARRY_MARGIN, 0.012)

    def place_top(self, target_xy):
        """z_hi for place_column: the top of the descent / retreat column. Fixed (z_top) unless CARRY_CORRIDOR: then the column is as tall as the RETREAT needs
        (the open jaws' lower edge, TCP - 6 mm, must clear the top of the piece just put down by CARRY_MARGIN) and at least the entry height, at most z_top.
        z_top is a height above the board (plan_descent and go_home add the board's top to it); used here as an absolute z it shortens the column by the
        board's own height: 23.5 mm in the sim, 57.5 mm on the long rig's corrected model, which left no column of 35 mm and so no place at all (#542).
        place_top_rel (setup.place_top_relative, IK_PLACE_TOP_REL=1) adds the board's top; on by default (#545); IK_PLACE_TOP_REL=0 restores the old column."""
        top = self.w.L.top_at(target_xy) if getattr(self, "place_top_rel", PLACE_TOP_REL) else 0.0
        if not self._corridor_on() or self.held is None:
            return top + self.z_top
        _typ, gh, _rg, hh = self.spec(self.held)
        zb = self.w.L.top_at(target_xy) + PLACE_LIFT
        length = min(max(hh - gh + 0.006 + _carry.CARRY_MARGIN, self.entry_len(target_xy), _carry.MIN_COLUMN), top + self.z_top - zb)
        return zb + length

    def _corridor_ladder(self, p_now, p_dst, held, z_travel_rel, label):
        """Arc apex heights (above the board, ascending, distinct arcs only) at which the carried piece clears every piece it overlaps in plan view.
        Logged with the tallest piece on the straight corridor."""
        zb = self.w.L.top_max
        if self.w.L.surface is not None:             # the arcs start from the highest surface under the straight corridor (+ its uncertainty), not the highest on the whole board
            zb = self.w.L.surface.max_height(np.linspace(np.asarray(p_now, float)[:2], np.asarray(p_dst, float)[:2], 24))
        r_h, _ = self.piece_dims(held)
        obs = self.obstacles(exclude=(held,))
        off = np.asarray(self._off(self.q_now()[:5]), float)
        off_z = float(off[2])
        poly = np.array([np.asarray(p_now, float)[:2], np.asarray(p_dst, float)[:2]]) + off[:2]       # the PIECE's path: the TCP stands one piece radius + margin off the piece centre (it was the TCP's path)
        h_c, nm_c = _carry.corridor_height(poly, r_h, obs)
        out, seen = [], []
        for zr in np.arange(0.0, max(z_travel_rel) + 1e-9, 0.004):
            arc = bezier_arc(p_now, p_dst, zb + zr)
            key = round(float(arc[:, 2].max()), 4)
            if key in seen:
                continue
            seen.append(key)
            ok, _slack = _carry.arc_clears(arc, off_z, zb, r_h, obs, off_xy=off[:2], top_at=None if self.w.L.surface is None else self.w.L.top_at)
            if ok:
                out.append(float(zr))
                if len(out) >= 4:
                    break
        self.carry_log.append(dict(label=label, held=held, corridor_h_mm=round(h_c * 1000, 1), corridor_piece=nm_c, rungs_mm=[round(z * 1000, 1) for z in out]))
        return out

    def _centre_ok(self, pts, q_goal):
        """#108 acceptance 2: no point of the approach has the TCP over the board centre (plan view within CENTRE_KEEP of it) unless the goal itself is that near it."""
        c = np.asarray(self.w.L.center, float)[:2]
        goal_d = float(np.linalg.norm(self.kin.fk(np.asarray(q_goal, float)[:5])[0][:2] - c))
        lim = min(CENTRE_KEEP, 0.8 * goal_d)
        for q in pts[::4] + pts[-1:]:
            if float(np.linalg.norm(self.kin.fk(np.asarray(q, float)[:5])[0][:2] - c)) < lim:
                return False
        return True

    def _via_seeds(self, q0, qg, held, rel, thr, max_seeds=14):
        """Obstacle-aware via poses (#108): find the pieces the straight joint line is blocked by (clearance < thr), and for each put the TCP just above it (its height + thr + 30 mm for
        the wrist/jaws) at the point of the line where it blocks, straight above and offset to both sides by (r + thr + 20 mm); IK keeps the tilt and jaw heading of the line there.
        Also the line's ends (15 % / 85 %) lifted over the tallest blocker. Returns [(joint-space length, via q5)] sorted by length. Trays and other non-piece blockers give no seed."""
        pts = self._joint_path(q0, qg, n_per_rad=10)
        blockers = {}
        for i, q in enumerate(pts):
            d, who = self.cl.min_dist(q, held, rel, detail=True)
            if who is None or d >= thr + 0.01:
                continue
            nm = next((x for x in (who[2], who[3]) if x in self.w.names), None)
            if nm is not None and (nm not in blockers or d < blockers[nm][1]):
                blockers[nm] = (i / max(len(pts) - 1, 1), d)
        if not blockers:
            return []
        p0, p1 = self.kin.fk(q0[:5])[0], self.kin.fk(qg[:5])[0]
        u = (p1 - p0)[:2]
        u = u / max(np.linalg.norm(u), 1e-6)
        perp = np.array([-u[1], u[0]])
        hmax = max(self.piece_dims(n)[1] for n in blockers)
        spots = [(f, n) for n, (f, d) in blockers.items()] + [(0.15, None), (0.85, None)]
        lo_, hi_ = self.srv._joint_limits()
        out = []
        for f, nm in spots:
            qt = np.asarray(q0, float) + f * (np.asarray(qg, float) - np.asarray(q0, float))
            pt = self.kin.fk(qt[:5])[0]
            tilt, yaw = self.kin.tilt_yaw_deg(qt[:5])
            r_p, h_p = self.piece_dims(nm) if nm else (0.02, hmax)
            for lat in (0.0, r_p + thr + 0.02, -(r_p + thr + 0.02)):
                tgt = pt + np.array([perp[0] * lat, perp[1] * lat, 0.0])
                tgt[2] = max(pt[2], self.w.L.board_top + h_p + thr + 0.03)
                q5, e, te, he = self.kin.solve(tgt, yaw, tilt, qt[:5], iters=60)
                if e < 1e-3 and not ((q5 < lo_).any() or (q5 > hi_).any()):
                    out.append((float(np.linalg.norm(q5 - q0[:5]) + np.linalg.norm(qg[:5] - q5)), q5))
                if len(out) >= max_seeds:
                    break
        out.sort(key=lambda c: c[0])
        return out

    def _shortest_via(self, q0, qg, held, rel, clear=None, max_cands=400):
        """The shortest clearance-respecting joint-space path from q0 to qg with ONE via pose (candidates sorted by length, first one that keeps PREF_CLEAR all the way), or None.
        Same search as scripts/approach_report.py's 'shortest feasible' baseline (#108)."""
        lo_, hi_ = self.srv._joint_limits()
        cands = []
        for tt in (0.3, 0.5, 0.7):
            base = q0[:5] + tt * (qg[:5] - q0[:5])
            for d1 in np.linspace(-0.8, 0.8, 9):
                for d2 in np.linspace(-0.8, 0.8, 9):
                    for d0 in (0.0, -0.3, 0.3):
                        m5 = base + np.array([d0, d1, d2, 0.0, 0.0])
                        cands.append((float(np.linalg.norm(m5 - q0[:5]) + np.linalg.norm(qg[:5] - m5)), m5))
        cands.sort(key=lambda c: c[0])
        seeds = self._via_seeds(q0, qg, held, rel, PREF_CLEAR if clear is None else clear)
        cands = seeds + cands                 # obstacle-aware via poses first (shortest of those first), then the grid
        import time as _t
        t0, n = _t.perf_counter(), 0
        thr = PREF_CLEAR if clear is None else clear
        for ln, m5 in cands:
            if (m5 < lo_).any() or (m5 > hi_).any():
                continue
            n += 1
            if n > max_cands:                      # #167: the candidate COUNT is the budget (400): the same on a loaded and an idle machine
                break
            qm = np.append(m5, q0[5])
            coarse = self._joint_path(q0, qm, n_per_rad=8) + self._joint_path(qm, qg, n_per_rad=8)
            if not self._centre_ok(coarse, qg) or self.check_leaving(coarse, held, rel) < thr:          # cheap rejects first: the centre rule (forward kinematics only), then a coarse clearance check
                continue
            pts = self._joint_path(q0, qm, n_per_rad=30) + self._joint_path(qm, qg, n_per_rad=30)
            if self.check_leaving(pts, held, rel) >= thr and self._centre_ok(pts, qg):
                return pts
        if _t.perf_counter() - t0 > DIRECT_BUDGET_S:
            self.log(f"  WARNING via search took {_t.perf_counter() - t0:.1f} s of wall clock (safety net {DIRECT_BUDGET_S:g} s, nothing was cut short)")
        return None

    def travel_either(self, top_tcp, plan, qs, g, label, held=None, rel=None):
        """travel() arriving with the grasp tilt first, then with the tilt of the column's actual (possibly leaning) top pose, then the
        joint-space bridge to that pose."""
        t_top = self.kin.tilt_yaw_deg(qs[0][:5])[0]
        if DIRECT_APPROACH and held is None and getattr(self, "at_home", False):
            import time as _t
            _t0 = _t.perf_counter()
            q0 = self.q_now()
            pts = self._joint_path(q0, np.append(np.asarray(qs[0], float)[:5], g), n_per_rad=30)
            cl = self.check_leaving(pts, held, rel)
            self.log(f"{label}: direct joint line from the parking pose: clearance {cl*1000:.1f} mm")
            qg_ = np.append(np.asarray(qs[0], float)[:5], g)
            for thr in (DIRECT_CLEAR, PREF_CLEAR):            # comfortable clearance first (the real arm's calibration/backlash error is several mm), the 5 mm gate only where no such path exists
                if cl >= thr and self._centre_ok(pts, qg_):
                    self.direct_log.append(f"{label}:straight@{thr*1000:.0f}")
                    self.direct_times.append(_t.perf_counter() - _t0)
                    return pts
                via = self._shortest_via(q0, qg_, held, rel, clear=thr)
                if via is not None:
                    self.direct_log.append(f"{label}:via@{thr*1000:.0f}")
                    self.direct_times.append(_t.perf_counter() - _t0)
                    return via
        try:
            return self.travel(top_tcp, plan["yaw"], plan["tilt"], g, self.ladder, held=held, rel=rel, label=label)
        except Fail:
            if abs(t_top - plan["tilt"]) < 2.0:
                return self.travel(top_tcp, plan["yaw"], plan["tilt"], g, self.ladder, held=held, rel=rel, label=label, q_goal=qs[0])
            return self.travel(top_tcp, plan["yaw"], t_top, g, self.ladder, held=held, rel=rel, label=label, q_goal=qs[0])

    def _held_margin(self, held):
        """Extra clearance (m) required on a carry path for the held piece: its in-jaw tilt envelope (knights 7.3 degrees on average in the jaws against about 1 for the other types) is not in the
        believed hold pose, which models the piece upright, and 1.3 mm of planned clearance grazed the c1 bishop (b1c3 +x from the centred home)."""
        if held is None:
            return 0.0
        return HELD_MARGIN_MM.get(self.w.typ[held], 0.0) / 1000.0

    def _bridge(self, q0, mids, qg, g, held, rel):
        """Joint-space bridge q0 -> mids -> qg with its clearance checked over the WHOLE path, the CURRENT pose included (it was left out, so a bridge that starts in contact with a
        neighbour and swings away reported 1000 mm), held piece included, at 0.03 rad. Returns (pts with pts[0] = q0, clearance)."""
        pts, prev = [np.append(np.asarray(q0, float)[:5], g)], q0
        for q in mids + [qg]:
            pts += self._joint_path(prev, np.asarray(q, float), n_per_rad=30)
            prev = q
        pts = [np.append(p[:5], g) for p in pts]
        return pts, self.check_leaving(pts, held, rel)

    def _low_or(self, low_c, ref_cl, ref_qs, label):
        """#299: the first LOW arc (in ladder order) that keeps at least the clearance `ref_cl` of the arc the old ladder would use (PREF_CLEAR when there is none), else that old arc `ref_qs` (None when there is none).
        The low carry never comes closer to a neighbour than the normal carry of the same move (the scorecard's relative gate), measured the same way (the housing counted)."""
        need = ref_cl if ref_qs is not None else PREF_CLEAR          # against a normal carry that is itself tight (the stock board's 2.5 mm, every arc limited by the same pose) the low arc needs only to keep as much; with no normal carry at all it must reach PREF_CLEAR
        for cl, qs6, kind_, zr in low_c:
            if cl >= need - TIE_EPS:
                self.log(f"{label}: low arc {kind_} {zr:.3f} kept (clearance {cl*1000:.1f} mm, the normal carry's {ref_cl*1000:.1f} mm)")
                return qs6
        if low_c:
            self.log(f"{label}: no low arc keeps {need*1000:.1f} mm (best {max(c[0] for c in low_c)*1000:.1f} mm): the normal carry")
        return ref_qs

    def travel(self, p_dst_tcp, yaw_j, tilt, g, z_travel_rel, held=None, rel=None, label="travel", q_goal=None):
        """Lift straight up to the travel height, move across at constant height, (caller descends).
        Searches the transport height ladder for the lowest checked-clear one. Returns qs6 path or raises Fail."""
        zb = self.w.L.top_max
        q_now = self.q_now()
        p_now, _ = self.kin.fk(q_now[:5])
        # current heading/tilt -> assume vertical rise keeps them
        _, a, j = self.kin.tilt_yaw(q_now[:5])
        yaw_now = np.arctan2(j[1], j[0])
        tilt_now = float(np.degrees(np.arccos(np.clip(-a[2], -1, 1))))
        self.log(f'{label}: from tilt {tilt_now:.1f} yaw {np.degrees(yaw_now):.0f} p {np.round(p_now,3)}')
        fallback = None
        self._logged_pair = False
        extra = self._held_margin(held)           # a held knight leans 7 degrees in the jaws (the model has it upright): require that much more clearance before a tight route is accepted
        n_low = 0                  # #299: how many leading arcs are LOW ones (corridor ladder, slide); they are only taken when they keep the clearance the old ladder's arc would
        if self._corridor_on() and held is not None:
            lad_ = tuple(self._corridor_ladder(p_now, p_dst_tcp, held, z_travel_rel, label))
            n_low = len(lad_)
            z_travel_rel = lad_ + tuple(z_travel_rel)      # lowest corridor-clear arcs first, the old ladder as the fallback
        arcs = [("arc", zr, bezier_arc(p_now, p_dst_tcp, zb + zr)) for zr in z_travel_rel]
        if self._corridor_on() and CARRY_SLIDE and held is not None and self.carry_log and self.carry_log[-1].get("corridor_piece") is None and self.carry_log[-1].get("label") == label:
            p0, p1 = np.asarray(p_now, float), np.asarray(p_dst_tcp, float)
            z_s = p0[2] + SLIDE_H          # the piece sits on the board at p_now: rise SLIDE_H, glide level, then up to the entry point
            a_, b_ = np.array([p0[0], p0[1], z_s]), np.array([p1[0], p1[1], z_s])
            pts_ = self.line(p0, a_) + self.line(a_, b_)[1:] + self.line(b_, p1)[1:]
            arcs.insert(0, ("slide", SLIDE_H, np.array(pts_)))
            n_low += 1
        arcs += [("slant", lf, bezier_slanted(p_now, p_dst_tcp, lf)) for lf in ((0.0,) if TRAVEL_FLAT else ()) + (0.02, 0.05, 0.09, 0.14)]   # near the base the high lift is out of reach (IK_TRAVEL_FLAT: also a flat route that never rises above the higher end, #113)
        if TRAVEL_DESCEND and p_now[2] > zb + 0.09:        # #113: the arm can stand AT its vertical ceiling near the base (a retreat top at z 0.2 m, 0.22 m from the base) where every route that starts by going up or sideways at that height fails IK: go DOWN first, then glide
            for zt in (zb + 0.12, zb + 0.10, zb + 0.14):
                if p_now[2] > zt + 0.02:
                    top = np.array([p_now[0], p_now[1], zt])
                    leg1 = np.linspace(p_now, top, max(3, n_steps(p_now[2] - zt, STEP) + 1))
                    mid = np.array([p_dst_tcp[0], p_dst_tcp[1], zt])
                    leg2 = np.linspace(top, mid, max(3, n_steps(np.linalg.norm(mid - top), STEP) + 1))      # flat glide at the transit height (a bezier apex 10 % of the travel higher is out of reach at the far end of the stretch)
                    leg3 = np.linspace(mid, p_dst_tcp, max(2, n_steps(abs(p_dst_tcp[2] - zt), STEP) + 1))
                    arcs.append((f"descend-first-{zt - zb:.2f}", zt, np.vstack([leg1, leg2[1:], leg3[1:]])))
        # via-routes: come in from the SIDE (outward from the board centre) so the arm never passes over the neighbours of the target
        cen = np.asarray(self.w.L.center, float)
        for dvia in (0.08, 0.12):
            for nm_, u in (("out", (p_dst_tcp[:2] - cen)), ("+x", np.array([1.0, 0.0])), ("-x", np.array([-1.0, 0.0]))):
                u = np.asarray(u, float)
                if np.linalg.norm(u) < 1e-6:
                    continue
                u = u / np.linalg.norm(u)
                for zv in (0.12, 0.17):
                    via = np.array([p_dst_tcp[0] + dvia * u[0], p_dst_tcp[1] + dvia * u[1], max(p_dst_tcp[2], zb + zv * (self.tall / REF_KING_H) * 0.6)])
                    a1 = bezier_arc(p_now, via, zb + 0.05)
                    a2 = bezier_slanted(via, p_dst_tcp, 0.0)
                    arcs.append((f"via-{nm_}-{dvia}", zv, np.vstack([a1, a2[1:]])))
        low_c, fallback_cl = [], 0.0
        for idx_, (kind_, zr, arc) in enumerate(arcs):
            nx = len(arc)
            fr = np.linspace(0, 1, nx)
            ta = [tilt_now + (tilt - tilt_now) * f for f in fr]
            dyaw = (yaw_j - yaw_now + np.pi) % (2 * np.pi) - np.pi
            qs = None
            for dd in (dyaw, dyaw - np.sign(dyaw) * 2 * np.pi if abs(dyaw) > 1e-6 else dyaw):    # short way, then the long way
                ya = [yaw_now + dd * f for f in fr]
                qs = self.ik_path(list(arc), ya, ta, q_now, adapt=True)
                if qs is not None:
                    break
            if qs is None:
                self.log(f"{label}: {kind_} {zr:.3f}: IK fail")
                continue
            qs6 = self.with_g(qs, g)
            if held is not None and self._corridor_on():
                hv, self.cl.housing_veto = self.cl.housing_veto, MOUNT_REACH      # #109: a LOW carry brings the wrist-camera housing next to the neighbours: count it as the trace measures it, so the low arc must keep 5 mm to it too (else the next, higher one)
                try:
                    cl = self.check_leaving(qs6, held, rel)
                finally:
                    self.cl.housing_veto = hv
            else:
                cl = self.check_leaving(qs6, held, rel)
            self.log(f"{label}: {kind_} {zr:.3f}: clearance {cl*1000:.1f} mm")
            if self.log_ik and cl < self.min_clear + extra and not getattr(self, "_logged_pair", False):
                self._logged_pair = True
                worst = (1.0, None, None)
                for i_, qq in enumerate(self.densify(qs6)):
                    dd, who = self.cl.min_dist(qq, held, rel, detail=True)
                    if dd < worst[0]:
                        worst = (dd, who, i_)
                self.log(f"      worst pair {worst[1]} at {worst[0]*1000:.1f} mm (densified point {worst[2]}); tcp {np.round(self.kin.fk(qs6[0][:5])[0], 3)}, q0 {np.round(np.asarray(qs6[0], float), 2)}, piece positions of the pair: " +
                         ", ".join(f"{n} {np.round(self.w.pos(n), 3)} tilt {self.w.tilt_deg(n):.0f}" for n in self.w.names if worst[1] and n == worst[1][3]) + f"; held {self.held}, focus {self.focus}")
            if idx_ < n_low:
                low_c.append((cl, qs6, kind_, zr))          # a low arc is judged after the old ladder's first good arc is known (below)
                continue
            if cl >= PREF_CLEAR:
                return self._low_or(low_c, cl, qs6, label)
            if self.tilt_margin_ok(cl, qs6, held, rel, extra) and fallback is None:
                fallback, fallback_cl = qs6, cl                  # acceptable but tight: keep looking for a path with the preferred clearance first
        if low_c:
            got = self._low_or(low_c, fallback_cl, fallback, label)
            if got is not None and got is not fallback:
                return got
        if fallback is not None:
            self.log(f"{label}: no path with {PREF_CLEAR*1000:.0f} mm clearance, using the best tight one")
            return fallback
        if q_goal is not None:       # last resort: joint-space bridge to the planned column-top configuration (always IK-feasible, collision-checked)
            q0 = self.q_now()
            qg = np.append(np.asarray(q_goal, float)[:5], g)
            for mids in self._mids(q0, qg):
                pts, cl = self._bridge(q0, mids, qg, g, held, rel)
                if self.log_ik and cl < self.min_clear:
                    worst = (1.0, None)
                    for qq in self.densify(pts):
                        dd, who = self.cl.min_dist(qq, held, rel, detail=True)
                        if dd < worst[0]:
                            worst = (dd, who)
                    self.log(f"      worst pair {worst[1]} at {worst[0]*1000:.1f} mm")
                self.log(f"{label}: joint bridge ({len(mids)} mids): clearance {cl*1000:.1f} mm")
                if self.tilt_margin_ok(cl, pts, held, rel, extra):
                    return pts[1:]          # (pts[0] is the current pose, included only so that the check covers the START of the path)
        raise Fail(label, "no clear transport path")


LAZY_HOME = os.environ.get("IK_LAZY_HOME", "1") == "1"     # #108: approach straight from the parking pose (default); 0 = the old detour via the ready pose over the board centre (before/after comparisons)
DIRECT_APPROACH = os.environ.get("IK_DIRECT_APPROACH", "0") == "1"     # #108 (default OFF): from the parking pose first try the straight joint-space line to the pre-grasp pose (checked), before any arc
DIRECT_BUDGET_S = float(os.environ.get("IK_DIRECT_BUDGET_S", "8.0"))       # s: a via search slower than this on the wall clock is LOGGED; the candidate count (max_cands) is what ends it (#167)
CENTRE_KEEP = float(os.environ.get("IK_CENTRE_KEEP", "0.06"))        # m: the approach keeps the TCP at least this far (plan view) from the board centre unless the goal is nearer (#108)
DIRECT_CLEAR = float(os.environ.get("IK_DIRECT_CLEAR", "0.015"))     # m: clearance the direct / via approach looks for first (then PREF_CLEAR)
CARRY_SLIDE = os.environ.get("IK_CARRY_SLIDE", "1") == "1"       # #109 (default ON since 2026-12-01 (#299, the user's rule: carry low or slide when the path is clear); IK_CARRY_SLIDE=0 switches it off; needs the corridor carry): on a clear corridor carry the piece SLIDE_H above the board on a straight line (lift, glide, set down)
SLIDE_H = float(os.environ.get("IK_SLIDE_H", "0.010"))      # m: piece base height above the board during the slide (10 mm: at 5 mm the stock rig on the folding board lost the pawn up in the jaws on d7-d5, tilt 104 deg; 8 and 12 mm both plan it) (the executor's smoothing dips 0.5-2 mm: the exact-stream check refuses a dip into the board)
CARRY_CORRIDOR = os.environ.get("IK_CARRY_CORRIDOR", "1") == "1"     # #109 (default ON since 2026-12-01 (#299, the user's rule), stock and long arm; IK_CARRY_CORRIDOR=0 switches it off): carry height from the pieces on the carried piece's corridor (carry.py), not the fixed ladder
REF_KING_H = 0.063          # m: the king (Kripner's measured set) the transport constants below were tuned against; heights are now tallest piece + (constant - REF_KING_H)
Z_TOP = 0.092            # m above the board surface: TCP height where vertical descents start (jaw bottoms clear a king)
PATH_CLIP = float(_os_mod.environ.get("IK_PATH_CLIP", "0.0"))      # m; #113: transport waypoints above the IK ceiling are clipped down by up to this much (default 0 = off)
COLUMN_CEIL_MARGIN = float(_os_mod.environ.get("IK_COLUMN_CEIL_MARGIN", "0.0"))      # m; #113: back a descent column's top off the IK ceiling by this much (default 0 = off)
TRAVEL_FLAT = _os_mod.environ.get("IK_TRAVEL_FLAT", "0") == "1"      # #113: add a constant-height route to travel() (the arm held at its vertical ceiling near the base cannot rise: every arc/slant/via needs a higher point and fails IK)
TRAVEL_DESCEND = _os_mod.environ.get("IK_TRAVEL_DESCEND", "0") == "1"      # #113: travel() also tries going down first when the arm stands high near the base (default off)
TRAVEL_LADDER = (0.092, 0.080, 0.105, 0.12, 0.135)
LOW_LADDER = (0.065, 0.05, 0.04)        # m above the board (x piece scale): short hops near the base where a high lift is out of reach
KNIGHT_HEAD_CHECK = _os_mod.environ.get("IK_KNIGHT_HEAD", "1") == "1"     # knights: reject headings whose gripper body would touch the head/neck at the closed jaws, for every possible facing
KNIGHT_FACING_GUARD = _os_mod.environ.get("IK_KNIGHT_FACING_GUARD", "0") == "1"     # refuse a knight grasp whose jaws stop wider than the collar (facing outside the planning range)
KNIGHT_COLLAR_GAP = float(_os_mod.environ.get("IK_KNIGHT_COLLAR_GAP", "0.0245"))     # m: where the jaws stop on a knight grasped inside the facing prior (g016 probes: 23.2-25.9 mm over 8 grasps; 27.6-31.3 mm for knights turned 60-180 deg)
KNIGHT_GAP_TOL = float(_os_mod.environ.get("IK_KNIGHT_GAP_TOL", "0.003"))
PLACE_FACING = _os_mod.environ.get("IK_KNIGHT_PLACE_FACING", "0") == "1"     # a robot-moved knight is put down facing the way it was picked (inside the prior)
FIXED_PAD_TYPES = tuple(t for t in _os_mod.environ.get("IK_FIXED_PAD_TYPES", "pawn,bishop,rook").split(",") if t)     # piece types gripped fixed-pad-first (queen and king stay off until their short/over slide is explained)
PAD_CENTRE_ENV = _os_mod.environ.get("IK_PAD_CENTRE")      # #555: "1"/"0" forces the along-pad centring in _seat_fixed_pad on/off everywhere; unset = the instance attribute `pad_centre`, else ON (pure-sim harnesses). Real-arm plans (ik_chess/real Twin) set it from setup.pad_centre, default OFF
FIXED_PAD_TOUCH = float(_os_mod.environ.get("IK_FIXED_PAD_TOUCH_MM", "0.4")) / 1000.0     # m: gap left between the fixed pad and the piece after the slide
HOLD_GAP_TYPES = tuple(t for t in _os_mod.environ.get("IK_HOLD_GAP_TYPES", "knight,pawn").split(",") if t)     # believed hold pose from the measured jaw gap, for these types (knight: refit at jaw mu 0.3, noslip 5, fixed-pad-first; pawn #540: the nominal radius left the pawn 1.3-1.5 mm off the believed pose along the jaw axis at the rig's mu 0.8, the measured gap 0.0-0.1 mm)
HOLD_AXIAL_OFFSET_MM = {"knight": 1.1}     # mm, mean (true - measured-gap estimate) along the jaw axis, mu 0.3 noslip 5, seeds 1-4 (the earlier offsets were fitted at mu 2.2 and are not used)
FLOOR_IN_MODEL = _os_mod.environ.get("IK_FLOOR_IN_MODEL", "1") == "1"     # Clearance includes the floor plane for the distal arm geoms (gripper, jaws, wrist housing, camera)
PARK_AT_HOME_ROLL = _os_mod.environ.get("IK_PARK_HOME_ROLL", "1") == "1"     # go_home parks at the home pose's wrist roll (not the leftover roll)
# go_home's floor: over the board, no point of the arm below the tallest piece + HOME_FLOOR_MARGIN, in real height (forward kinematics minus the expected sag), outside the column
# the arm starts in. On the long arm on 2026-12-06 the straight joint line home dipped the gripper to 30-49 mm (real) and swept out over the square it had just worked: a placed pawn knocked over.
HOME_FLOOR = _os_mod.environ.get("IK_HOME_FLOOR", "1") == "1"
HOME_FLOOR_MARGIN = float(_os_mod.environ.get("IK_HOME_FLOOR_MARGIN_MM", "5")) / 1000.0
HOME_FLOOR_SAG = float(_os_mod.environ.get("IK_HOME_FLOOR_SAG_MM", "12")) / 1000.0     # m of sag at HOME_FLOOR_SAG_R from the pan axis, growing with the reach squared (long arm, shoulder spring on: the wrist loop's looks of 2026-12-06)
HOME_FLOOR_SAG_R = 0.436
HOME_FLOOR_SAG0 = float(_os_mod.environ.get("IK_HOME_FLOOR_SAG0_MM", "0")) / 1000.0     # m: a constant part of the expected sag (a board model calibrated under power already holds the mid-reach sag: the rig sets setup.home_floor, see Twin)
HOME_DIRECT_LEAD = _os_mod.environ.get("IK_HOME_DIRECT_LEAD", "1") == "1"     # go_home tries the direct move home with the shoulder lift leading first (one segment: no stop between fold and pan)
HOME_FLOOR_COLUMN = 0.030       # m: radius around the start TCP where the arm may still be low (the square it has just worked)
HOME_LIFT_LEAD = 0.8            # go_home's fold: the shoulder lift moves at up to this fraction of the longest-travel joint's rate (real caps: lift 50, wrist flex 60 deg/s), so it finishes early without setting the fold's duration
PLACE_TOP_REL = _os_mod.environ.get("IK_PLACE_TOP_REL", "1") == "1"     # place_top adds the board's top to z_top (z_top is a height over the board; a board well above z = 0 had no column: #545). Default ON since #545; IK_PLACE_TOP_REL=0 restores the old absolute column
HELD_MARGIN_MM = {"N": float(_os_mod.environ.get("IK_HELD_MARGIN_KNIGHT_MM", "3.0"))}     # carry clearance added for the held piece's in-jaw tilt (by piece letter)
PLACE_LIFT = float(_os_mod.environ.get("IK_PLACE_LIFT", "0.0008"))      # m: piece base sits this far above the surface when released (release-shift diagnosis: 0 = set down to base contact)
def release_outcome(height, tilt_deg, touches_jaw, limit=0.006):
    """Why a piece is not standing on the board after the jaws opened: 'ok' (within `limit` m of the board), 'toppled' (tilted over 45 deg: it fell
    out of the grasp and lies on the board), 'held' (upright but high, still touching a jaw) or 'lost' (high, upright, nothing touching it)."""
    if height <= limit:
        return "ok"
    if tilt_deg > 45.0:
        return "toppled"
    return "held" if touches_jaw else "lost"


RELEASE_RATE = float(_os_mod.environ.get("IK_RELEASE_RATE", "0.3"))     # rad/s: jaw-opening speed at the release (#261: 1.5 let the squeezed pads spring the piece onto the board and the arm jumped, then dropped: release dips 0.1-3 mm)
GUARDED_PLACE = _os_mod.environ.get("IK_GUARDED_PLACE", "0") == "1"       # #261 (OPT-IN, off): final millimetres of the put-down descent slow and guarded, the descent stops at the first contact seen in the joint tracking error
GUARD_ZONE = float(_os_mod.environ.get("IK_GUARD_ZONE", "0.010"))         # m: the guarded stretch starts this far above the planned put-down TCP height
GUARD_BELOW = float(_os_mod.environ.get("IK_GUARD_BELOW", "0.006"))       # m: and may go this far below it (a piece that hangs high in the jaws touches down below the plan)
GUARD_SPEED = float(_os_mod.environ.get("IK_GUARD_SPEED", "0.004"))       # m/s along the guarded stretch
GUARD_THR_MM = float(_os_mod.environ.get("IK_GUARD_THR_MM", "0.3"))       # mm of tracking error above the free-descent baseline that means contact (a placeholder: to be tuned from the real recordings)


class TrackingErrorDetector:
    """Contact detector for the guarded touch-down, from what a real arm also reports: the measured TCP height (forward kinematics of the measured joints) against the commanded one. While the arm
    descends freely the gap measured minus commanded settles to a steady lag; at contact the arm stops and the command keeps going, so the gap rises at the commanded speed. The detector first waits
    until the gap is steady (it changed by less than `steady_mm` over the last `win` ticks, `need` times in a row: a soft loop takes longer to settle than the stiff default, and a rising gap during
    that settling is not contact), takes the mean of the last `win` steady gaps as the baseline, and reports contact when the gap exceeds it by `thr_mm` for `need` ticks in a row.
    update(z_meas_mm, z_cmd_mm) -> True at contact. Replaceable: set GUARD_DETECTOR (a factory returning an object with that method), e.g. a load-based one."""
    def __init__(self, thr_mm=None, win=5, steady_mm=0.05, need=2):
        self.thr = GUARD_THR_MM if thr_mm is None else thr_mm
        self.win, self.steady, self.need = win, steady_mm, need
        self.e, self.n_steady, self.base, self.n = [], 0, None, 0

    def update(self, z_meas_mm, z_cmd_mm):
        self.e.append(float(z_meas_mm) - float(z_cmd_mm))
        if len(self.e) <= self.win:
            return False
        if self.base is None:
            self.n_steady = self.n_steady + 1 if abs(self.e[-1] - self.e[-1 - self.win]) < self.steady else 0
            if self.n_steady >= self.need:
                self.base = float(np.mean(self.e[-self.win:]))
            return False
        self.n = self.n + 1 if self.e[-1] - self.base > self.thr else 0
        return self.n >= self.need


GUARD_DETECTOR = TrackingErrorDetector
UNLOAD_BEFORE_RELEASE = _os_mod.environ.get("IK_UNLOAD_BEFORE_RELEASE", "1") == "1"     # #261: before the jaw opens, back the put-down command off until the piece no longer presses on the board
UNLOAD_STEP = float(_os_mod.environ.get("IK_UNLOAD_STEP", "0.00005"))      # m: command raise per unload step
UNLOAD_MAX = float(_os_mod.environ.get("IK_UNLOAD_MAX", "0.003"))         # m: furthest the command is raised (more is a wedged piece, not a preload)
UNLOAD_PROBE = float(_os_mod.environ.get("IK_UNLOAD_PROBE", "0.0003"))      # m: the first raise of an unload (it measures how fast the board load falls with the raise)
UNLOAD_ITERS = int(_os_mod.environ.get("IK_UNLOAD_ITERS", "4"))          # moves an unload may take at most
UNLOAD_FORCE = float(_os_mod.environ.get("IK_UNLOAD_FORCE", "0.02"))      # N: the piece-board normal force that counts as unloaded
SEAT = _os_mod.environ.get("IK_SEAT", "0") == "1"                         # lower the held piece onto the board (contact) before the release
SEAT_SENSE = _os_mod.environ.get("IK_SEAT_SENSE", "oracle")               # "oracle": the simulator's piece height and piece-board contact; "load": only what the real servos report (present load / tracking error of the descending joints)
SEAT_F_THR = float(_os_mod.environ.get("IK_SEAT_F_THR", "0.02"))          # N.m: load rise over the free-descent baseline that means board contact
SEAT_E_THR = float(_os_mod.environ.get("IK_SEAT_E_THR", "0.0005"))         # rad: tracking-error rise that means board contact
SEAT_BASE_TICKS = (3, 9)                                                   # ticks of the descent that define the free-descent baseline
SEAT_MAX = float(_os_mod.environ.get("IK_SEAT_MAX", "0.005"))             # m: furthest below the planned height
SEAT_SPEED = float(_os_mod.environ.get("IK_SEAT_SPEED", "0.004"))         # m/s
SEAT_PRESS = float(_os_mod.environ.get("IK_SEAT_PRESS", "0.0005"))        # m: further after the first contact
STEP_OFF = _os_mod.environ.get("IK_STEP_OFF", "0") == "1"                # after the release, move the open gripper off the fixed pad before the retreat
RETREAT_RAMPS = (0.016, 0.008, 0.004, 0.0015, 0.0)     # m: #375, the height over which the retreat column's shift grows from 0 (search grid)
RETREAT_SHIFTS = (0.0005, 0.001, 0.0015, 0.002, 0.003)     # m: #375, the smallest shift of the retreat column away from the fixed pad that keeps min_clear to the piece just put down (search grid, never above STEP_OFF_MAX)
STEP_OFF_MAX = float(_os_mod.environ.get("IK_STEP_OFF_MAX", "0.0035"))   # m
SLOW_FRAC = 0.25         # fraction of free-space speed near contact
SLOW_ZONE = 0.050        # m above the board (x piece scale): below this TCP height the arm moves slowly


PIECE_LOST_MARGIN = 0.08       # rad: the jaw closing this far beyond the angle it held the piece at (measured after the close) means the piece is gone


def jaw_measured(srv):
    """The MEASURED jaw angle (the physical joint, what the real servo reports): `srv.q()` is the commanded pose, which does not change when the piece leaves the pads."""
    return float(srv.d.qpos[srv.rb["qadr"][5]])


def piece_lost(jaw_q, g_hold, margin=PIECE_LOST_MARGIN):
    """True when the measured jaw angle is `margin` beyond the angle it held the piece at (closing further = nothing between the pads)."""
    return jaw_q < g_hold - margin


class PieceLost(Exception):
    """The jaws closed on nothing while a piece was held: the piece slipped out in transit. Carries the TCP xy at the moment of the loss (where to look first)."""

    def __init__(self, msg, xy=None):
        super().__init__(msg)
        self.xy = None if xy is None else np.asarray(xy, float)[:2].copy()


def piece_lost_monitor(g_hold, log, sink=None, held=None, kind="", raise_exc=False, tcp_xy=None):
    """A per-tick hook that notices the jaws closing on nothing while a piece is held (`g_hold` here is the measured jaw angle with the piece between the pads). It always LOGS (once); with raise_exc it then raises PieceLost so the caller can stop the carry and recover
    (IK_PIECE_LOST=correct, opt-in); with raise_exc False it never changes the motion (IK_PIECE_LOST=log). Only the motor-protection guards stop the arm otherwise."""
    state = {"warned": False}

    def hook(srv):
        if not state["warned"] and piece_lost(jaw_measured(srv), g_hold):
            state["warned"] = True
            msg = f"PIECE_LOST ({kind}): {held} is no longer between the pads (jaw q {jaw_measured(srv):.3f} rad, holding angle {g_hold:.3f}); " + ("stopping the carry to recover" if raise_exc else "motion unchanged")
            log(msg)
            if sink is not None:
                sink.append(msg)
            if raise_exc:
                raise PieceLost(msg, tcp_xy() if tcp_xy is not None else None)
    return hook


class Skills(Motion):
    def ready_pose(self):
        """Hover pose above the board's near side (IK-valid, clear of everything): home <-> board transits go through it. With a rail axis the hover point is the board-centre line at the carriage's
        current stop (the board centre projected onto the stop's cross line), cached per stop."""
        cache = self.__dict__.setdefault("_ready_cache", {})
        key = round(float(self.kin.rail_x), 3)
        if key in cache:
            self._ready = cache[key]
            return self._ready
        if True:
            L = self.w.L
            x0, y0, yaw = L.robots[self.k]
            fwd = np.array([-np.sin(np.deg2rad(yaw)), np.cos(np.deg2rad(yaw))])
            pan = self.kin.pan_xy
            kh = L.tallest        # hover above the tallest piece (the real one)
            c = np.asarray(L.center, float)
            if self.rb.get("rail"):
                ax = np.asarray(self.rb["rail"]["axis"], float)
                c = c - ax * float((c - pan) @ ax)                          # the stop faces this point of the board's centre line
            for tilt, z, d in itertools.product((0, 10, 20, 30), tuple(L.top_max + kh + dz for dz in (0.16, 0.12, 0.09, 0.065, 0.045, 0.03)),
                                                (0.0, 0.03, -0.03, 0.06, -0.06)):      # prefer an upright hover, then high, then central
                p = np.array([c[0] + fwd[0] * d, c[1] + fwd[1] * d, z])      # above the board centre
                for seed in (HOME_Q[:5], np.array([0.0, -0.3, 0.9, 1.0, 0.0]), np.array([0.0, 0.2, 0.6, 1.0, 0.0])):
                    for yw in (np.arctan2(fwd[1], fwd[0]), np.arctan2(fwd[1], fwd[0]) + np.pi / 2):
                        q5, e, te, he = self.kin.solve(p, yw, tilt, seed, iters=80)
                        if e < 1e-3 and te < 3 and abs(he) < 0.1:
                            q6 = np.append(q5, 0.3)
                            if self.cl.min_dist(q6) > 0.008:
                                self._ready = cache[key] = q6
                                self.log(f"ready pose z={z:.3f} d={d} tilt={tilt}")
                                return self._ready
            raise Fail("home", "no ready pose")

    # ---- rail axis (#220): the carriage follows the work; moves only with the arm held still, at most RAIL_A with a piece in hand --------------------------------------------------------
    RAIL_A, RAIL_V = None, None                                 # override the carriage hop's m/s2 and m/s; None = the servo's own limits from the layout (rail_a_max, rail_v_max; the doc's 6b run used 1.0 / 0.5, benign for the arm and the piece)

    def _base_xy(self):
        x0, y0, yaw = self.w.L.robots[self.k]
        r = self.rb.get("rail")
        return np.array([x0, y0]) + (self.kin.rail_x * np.asarray(r["axis"], float) if r else 0.0)

    def rail_target(self, xy):
        """Carriage position (m along the rail) that puts the pan axis abreast of world point xy (the square faces the arm straight on), clipped to the travel."""
        r = self.rb.get("rail")
        if not r:
            return None
        x = float((np.asarray(xy[:2], float) - self.kin.pan0) @ np.asarray(r["axis"], float))
        return float(np.clip(x, r["lo"], r["hi"]))

    RAIL_MODE = _os_mod.environ.get("IK_RAIL_MODE", "station")   # "station" (default, user rule 2026-11-25): the carriage parks at the board's centre station and NEVER moves during a move; "follow" (legacy, opt-in): the carriage follows the work

    station_dx = None               # m along the rail from the board's centre line; None = the layout's `station_dx` (B-wood: -0.170 m, docs/SIMUL_RAIL.md "B-wood stations"); set to override)

    def rail_station(self):
        """Carriage position (m along the rail) of this board's fixed station: the pan axis abreast of the board's centre plus `station_dx`. The same every time."""
        x = self.rail_target(np.asarray(self.w.L.center, float))
        if x is None:
            return None
        r = self.rb["rail"]
        dx = self.station_dx if self.station_dx is not None else float(getattr(self.w.L, "station_dx", 0.0))
        return float(np.clip(x + dx, r["lo"], r["hi"]))

    def station_note(self, xy):
        """Why a square may be out of reach from the fixed station: where it is relative to the arm at the station (distance and bearing from the arm's forward axis) against the pan range."""
        L = self.w.L
        _x0, _y0, yaw = L.robots[self.k]
        fwd = np.array([-np.sin(np.deg2rad(yaw)), np.cos(np.deg2rad(yaw))])
        d = np.asarray(xy[:2], float) - self.kin.pan_xy
        bearing = float(np.degrees(np.arctan2(fwd[0] * d[1] - fwd[1] * d[0], fwd @ d)))
        return (f"UNREACHABLE_FROM_STATION: the square at ({xy[0] * 1000:.0f}, {xy[1] * 1000:.0f}) mm is {np.linalg.norm(d) * 1000:.0f} mm from the pan axis at {bearing:+.0f} deg from the arm's forward axis "
                f"(pan range {np.degrees(LO[0]):.0f}..{np.degrees(HI[0]):.0f} deg) with the carriage parked at the board's station x = {self.kin.rail_x:+.3f} m; the carriage does not move during a move, so the move is refused")

    def rail_to(self, xy):
        """Station mode (default): the carriage is parked at the board's centre station BEFORE the first motion of a move and never moves during it; this is a no-op once there. It hops (arm held, NOTHING in
        hand) only when it is somewhere else, i.e. between boards or after homing; with a piece in the jaws it refuses. Legacy RAIL_MODE='follow': the carriage follows the work (squares abreast of the arm)."""
        r = self.rb.get("rail")
        if not r:
            return
        if self.RAIL_MODE == "follow":
            x_t = self.rail_target(xy)
            if x_t is None or abs(x_t - self.kin.rail_x) < 0.002:
                return
            self.flush()
            if self.held is not None:
                self._lift_held(x_t)                    # the piece must clear its neighbours before the carriage moves
            self._rail_hop(x_t)
            return
        if self.slide_x is not None and abs(self.slide_x - self.kin.rail_x) < 0.002:
            return                                      # a graveyard slide brought the carriage here with the piece in hand
        x_s = self.rail_station()
        if abs(x_s - self.kin.rail_x) < 0.002:
            return
        if self.held is not None:
            raise Fail("rail", f"the carriage is at x = {self.kin.rail_x:+.3f} m but the board's station is x = {x_s:+.3f} m and a piece is in hand: the carriage never moves during a move")
        self.flush()
        self._rail_hop(x_s)
        self.log(f"rail: parked at the board's station x = {x_s:+.3f} m before the move")

    def _lift_held(self, x_t):
        """Raise the held piece (gripper closed) until its BASE clears every piece the hop would sweep it over, then the carriage can hop. Only the pieces within reach of the hop segment count (not the
        tallest on the board): the TCP of a long arm at this reach cannot rise much, and needs not to. The lift is an IK continuation from the current pose with the approach tilt allowed to drift
        (leaning wrist), as the carry arcs do. Refuses (Fail) when the reachable lift is below what the swept pieces need."""
        q = self.q_now()
        tcp = self.kin.fk(q[:5])[0]
        ax = np.asarray(self.w.L.rail_axis[:2], float)
        ax = ax / np.linalg.norm(ax)
        end = tcp[:2] + ax * (x_t - self.kin.rail_x)
        seg = end - tcp[:2]
        L2 = float(seg @ seg) + 1e-12
        r_h = max(self.spec(self.held)[2], 0.022)
        top_need, who = self.w.L.board_top, None
        for n in self.w.names:
            if n == self.held:
                continue
            pn = np.asarray(self.w.pos(n), float)
            pn = np.append(self.perc_xy(n), pn[2])          # xy as believed; the height only tells on-board from tray / fallen
            if pn[2] > self.w.L.board_top + 0.03 or pn[2] < self.w.L.board_top - 0.03:
                continue                                        # in a tray, in the air or fallen elsewhere
            t = float(np.clip((pn[:2] - tcp[:2]) @ seg / L2, 0.0, 1.0))
            d = float(np.linalg.norm(pn[:2] - (tcp[:2] + t * seg)))
            if d < r_h + max(self.spec(n)[2], 0.022) + 0.010:
                h = self.w.L.board_top + self.spec(n)[3]
                if h > top_need:
                    top_need, who = h, n
        zt = top_need + 0.012 + self.spec(self.held)[1]         # TCP height: swept top + margin + (TCP above the held piece's base)
        if tcp[2] >= zt - 0.002:
            return
        tilt_e, yaw_e = self.kin.tilt_yaw_deg(q[:5])
        qs, zh = None, zt
        while zh > tcp[2] + 0.004 and qs is None:                    # continuation upward from the CURRENT pose; the highest reachable height at or below the need
            pts = self.line([tcp[0], tcp[1], float(tcp[2])], [tcp[0], tcp[1], zh])
            n_ = len(pts)
            qs = self.ik_path(pts, [yaw_e] * n_, [tilt_e] * n_, q[:5], adapt=True)
            if qs is None:
                zh -= 0.012
        if qs is None or zh < zt - 0.006:
            got = (zh - self.w.L.board_top) * 1000 if qs is not None else (tcp[2] - self.w.L.board_top) * 1000
            raise Fail("carry", f"carriage hop: the held piece can reach {got:.0f} mm (TCP above the board), {(zt - self.w.L.board_top) * 1000:.0f} mm needed to clear {who}")
        self.log(f"rail hop: lifted the held piece to TCP {(zh - self.w.L.board_top) * 1000:.0f} mm above the board (needed {(zt - self.w.L.board_top) * 1000:.0f}, over {who})")
        self._go(self.with_g(qs[1:], q[5]))
        self.flush()

    # ---- sliding graveyard (user 2026-11-25: "ok maybe you can have the robot move along the slider then") -----------------------------------------------------------------------------------
    # The carriage slides ONLY to put a captured piece into its table slot; the move itself is made from the fixed station. Flow (Player._to_graveyard): pick the captured piece at the station ->
    # compact CARRY pose over the carriage plate (the piece hangs below the jaws, clear of the boards, clocks and pieces) -> slide at the layout's carriage acceleration -> place in the slot ->
    # rest pose -> slide back to the station.
    slide_x = None                                    # rail coordinate (m) of the slide target while a graveyard leg is in progress (rail_to lets the held piece be at it)
    CARRY_AHEAD = (0.12, 0.16, 0.08, 0.20)            # m ahead of the pan axis along the rail: hover positions tried for the carry pose
    CARRY_BASE_ABOVE_PLATE = 0.030                    # m: the held piece's base above the carriage plate top in the carry pose
    slide_log = None                                  # last leg: dict of what was measured (distance, time, the piece's offset in the jaws before and after the slide, clearance)

    def _carry_goal(self):
        """Joint pose (6) holding the piece over the carriage plate, a few cm ahead of the pan axis, or None."""
        L = self.w.L
        ax = np.asarray(L.rail_axis[:2], float); ax = ax / np.linalg.norm(ax)
        pan = np.asarray(self.kin.pan_xy, float)
        q0 = self.q_now()
        gh = self.spec(self.held)[1]
        z = float(L.arm_raise) + self.CARRY_BASE_ABOVE_PLATE + gh
        for a in self.CARRY_AHEAD:
            p = np.array([pan[0] + ax[0] * a, pan[1] + ax[1] * a, z])
            for t in (0.0, 5.0, -5.0, 10.0, -10.0, 15.0, -15.0):
                for yaw in (0.0, np.pi / 2, np.pi, -np.pi / 2):
                    for sd in [q0[:5]] + list(SEEDS):
                        q5, e, te, he = self.kin.solve(p, yaw, t, sd, iters=60)
                        if e < 6e-4 and te < 2.0 and abs(he) < 0.07:
                            return np.r_[q5, q0[5]], float(a)
        return None, None

    def carry_to_plate(self):
        """Held piece -> the compact carry pose over the carriage plate (collision-checked joint chains with the piece in the jaws, direct first, then the lifted arcs)."""
        goal, a = self._carry_goal()
        if goal is None:
            raise Fail("carry", "no carry pose over the carriage plate is reachable")
        q0 = self.q_now()
        chains = [[goal]] + [mids + [goal] for mids in self._mids(q0, goal)[1:]]
        paths = []
        for chain in chains:
            pts, prev = [], q0
            for q in chain:
                pts += self._joint_path(prev, q)
                prev = q
            paths.append((pts, self.check(pts, self.held, self.rel)))
        for thr in (PREF_CLEAR, 0.002, 0.0005):
            for ci, (pts, cl) in enumerate(paths):
                if cl >= thr:
                    self.log(f"carry_to_plate: chain {ci}/{len(paths)} at tier {thr*1000:.1f} mm (clearance {cl*1000:.1f} mm), hover {a*1000:.0f} mm ahead of the pan axis")
                    self._go(pts)
                    self.flush()
                    return cl
        raise Fail("carry", f"no collision-free path to the carry pose over the carriage plate (best {max(c for _, c in paths)*1000:.1f} mm)")

    def graveyard_leg(self, name, target_xy, x_world, where=None):
        """The held piece to a table slot with the carriage sliding: carry pose -> slide to x_world (m, world x of the pan axis) -> place -> rest -> slide back to the station."""
        w = self.w
        assert self.held == name, "graveyard_leg needs the captured piece in the jaws"
        r = self.rb["rail"]
        st = self.rail_station()
        x_slot = float(x_world - self.kin.pan0[0])           # rail coordinate: the pan axis is at pan0 + rail_x along the axis (+x)
        x_slot = float(np.clip(x_slot, r["lo"], r["hi"]))
        log = dict(station_x=st, slot_x=x_slot, slide_mm=round(abs(x_slot - st) * 1000, 1))
        t0 = float(w.d.time)
        off0 = np.asarray(w.pos(name)[:2]) - np.asarray(w.d.site_xpos[self.rb["site"]][:2])
        log["carry_clearance_mm"] = round(self.carry_to_plate() * 1000, 1)
        off1 = np.asarray(w.pos(name)[:2]) - np.asarray(w.d.site_xpos[self.rb["site"]][:2])
        self.slide_x = x_slot
        try:
            ts = float(w.d.time)
            self._rail_hop(x_slot)
            log["slide_s"] = round(float(w.d.time) - ts, 2)
            off2 = np.asarray(w.pos(name)[:2]) - np.asarray(w.d.site_xpos[self.rb["site"]][:2])
            log["offset_change_in_jaws_mm"] = round(float(np.linalg.norm(off2 - off1) * 1000), 2)
            if w.pos(name)[2] < w.L.board_top - 0.01 or np.linalg.norm(off2 - off1) > 0.008:
                raise Fail("carry", f"the captured piece shifted {np.linalg.norm(off2 - off1) * 1000:.1f} mm in the jaws (or fell) during the slide")
            self.place(np.asarray(target_xy, float), where=where)
        finally:
            self.slide_x = None
        self.go_home()
        ts = float(w.d.time)
        self._rail_hop(st)
        log["slide_back_s"] = round(float(w.d.time) - ts, 2)
        log["total_s"] = round(float(w.d.time) - t0, 2)
        self.slide_log = log
        self.log(f"graveyard leg: {log}")
        return log

    rail_driver = None            # the carriage driver (src/robot/carriage_driver.RailAxis: goto(x_m, on_tick) -> x_m reached). None = the sim's own profile below (#228)

    RAIL_FRAME_TOL = 0.005        # m: the driver and the twin must agree on the carriage position to this before a hop
    RAIL_CORRECT_MAX_M = 0.15     # a larger disagreement is not corrected by driving (a wrong home offset could send the carriage up to ~0.8 m off target): refused at once
    RAIL_CORRECT_TRIES = 2

    def _rail_frame_check(self, x0):
        """The carriage driver's measured position must match the twin's frame (planner x = driver x + home_offset) before a hop. When it does not (RAIL_FRAME_MISMATCH) the carriage is RE-DRIVEN to
        the planned position and the reading is verified again, at most RAIL_CORRECT_TRIES times; if it is still off, or the disagreement exceeds RAIL_CORRECT_MAX_M, the move is REFUSED with a clear
        message (a runaway carriage is a hardware-protection case). IK_RAIL_CORRECT=0 restores the old log-only behaviour; IK_RAIL_STRICT=1 refuses at once without correcting."""
        try:
            self.rail_driver.refresh()                                            # the live reading (a read only: strict mode must refuse before any write to the servo)
        except Exception:  # noqa: BLE001 - a bus fault here is reported by the hop itself
            pass
        err = self.rail_driver.x_m - x0
        if abs(err) <= self.RAIL_FRAME_TOL:
            return
        msg = (f"RAIL_FRAME_MISMATCH: carriage driver reports x = {self.rail_driver.x_m:+.3f} m but the twin's carriage is at {x0:+.3f} m "
               f"(home offset wrong, the belt slipped, or the twin was not synced after homing); a wrong offset can drive the carriage up to ~0.8 m off target")
        self.log(msg)
        import logging
        logging.getLogger("carriage").warning(msg)
        if _os_mod.environ.get("IK_RAIL_STRICT") == "1":
            raise Fail("rail", msg + " [IK_RAIL_STRICT=1: refused before moving]")
        if _os_mod.environ.get("IK_RAIL_CORRECT", "1") == "0":
            return                                                                 # legacy: log-only, the hop proceeds from the driver's (possibly wrong) frame
        if abs(err) > self.RAIL_CORRECT_MAX_M:
            raise Fail("rail", msg + f" [refused: {abs(err) * 1000:.0f} mm is more than the {self.RAIL_CORRECT_MAX_M * 1000:.0f} mm a correction may drive; check the home offset / belt]")
        srv = self.srv
        q_hold = (srv.q_cmd if srv.q_cmd is not None else srv.q()).copy()
        for attempt in range(1, self.RAIL_CORRECT_TRIES + 1):
            self.log(f"RAIL_CORRECTION {attempt}/{self.RAIL_CORRECT_TRIES}: re-driving the carriage from the measured {self.rail_driver.x_m:+.4f} m to the planned {x0:+.4f} m (arm held)")
            try:
                self.rail_driver.goto(x0, on_tick=lambda x_m: [srv.tick(q_hold) for _ in range(max(1, int(round(self.rail_driver.tick_s / srv.dt))))])
            except Exception as e:  # noqa: BLE001 - CarriageFault, LimitError, bus errors
                raise Fail("rail", f"carriage correction failed: {type(e).__name__}: {e}") from e
            err = self.rail_driver.x_m - x0
            if abs(err) <= self.RAIL_FRAME_TOL:
                self.log(f"RAIL_CORRECTION {attempt}: verified, the driver reads {self.rail_driver.x_m:+.4f} m (planned {x0:+.4f} m)")
                return
            self.log(f"RAIL_CORRECTION {attempt}: still {err * 1000:+.1f} mm off after the re-drive")
        raise Fail("rail", msg + f" [refused: still {err * 1000:+.1f} mm off after {self.RAIL_CORRECT_TRIES} correction attempts: a runaway carriage is a hardware-protection case, not driven further]")

    def _rail_hop_driver(self, x_t):
        """The hop is made by the carriage driver (real STS3215, or the simulated bus): it ramps, limits and homes by itself; the twin's carriage joint FOLLOWS the position it reports every control period,
        while the arm holds its commanded pose. A driver fault or soft-limit refusal is a Fail('rail')."""
        srv, w = self.srv, self.w
        r = self.rb["rail"]
        x0 = float(w.d.qpos[r["qadr"]])
        self._rail_frame_check(x0)
        q_hold = (srv.q_cmd if srv.q_cmd is not None else srv.q()).copy()
        ticks = {"n": 0}

        def follow(x_m):
            ticks["n"] += 1
            w.d.ctrl[r["act"]] = float(np.clip(x_m, r["lo"], r["hi"]))
            for _ in range(max(1, int(round(self.rail_driver.tick_s / srv.dt)))):
                srv.tick(q_hold)

        try:
            x_got = self.rail_driver.goto(x_t, on_tick=follow)
        except Exception as e:  # noqa: BLE001 - CarriageFault, LimitError, bus errors: the move did not happen
            raise Fail("rail", f"carriage driver: {type(e).__name__}: {e}") from e
        w.d.ctrl[r["act"]] = float(np.clip(x_got, r["lo"], r["hi"]))
        for _ in range(15):
            srv.tick(q_hold)
        w.kins[self.k].set_rail(float(w.d.qpos[r["qadr"]]))
        self._ev("rail")
        self.log(f"rail: carriage {x0:+.3f} -> {x_got:+.4f} m by the driver (asked {x_t:+.3f}, {ticks['n']} control periods, held={self.held})")

    def _rail_hop(self, x_t):
        if self.rail_driver is not None:
            return self._rail_hop_driver(x_t)
        srv, w = self.srv, self.w
        r = self.rb["rail"]
        x0 = float(w.d.qpos[r["qadr"]])
        D = abs(x_t - x0)
        sgn = 1.0 if x_t >= x0 else -1.0
        L = self.w.L
        a = self.RAIL_A if self.RAIL_A is not None else L.rail_a_max
        v = self.RAIL_V if self.RAIL_V is not None else L.rail_v_max
        ta = v / a
        if D < v * v / a:
            v = float(np.sqrt(D * a)); ta = v / a
        tc = max(D / v - ta, 0.0)
        T = 2 * ta + tc
        q_hold = (srv.q_cmd if srv.q_cmd is not None else srv.q()).copy()
        n = int(np.ceil(T / srv.dt))
        for i in range(1, n + 1):
            t = i * srv.dt
            if t < ta:
                s_ = 0.5 * a * t * t
            elif t < ta + tc:
                s_ = 0.5 * a * ta * ta + v * (t - ta)
            else:
                u_ = max(T - t, 0.0)
                s_ = D - 0.5 * a * u_ * u_
            w.d.ctrl[r["act"]] = x0 + sgn * min(s_, D)
            srv.tick(q_hold)
        w.d.ctrl[r["act"]] = x_t
        for _ in range(15):
            srv.tick(q_hold)
        w.kins[self.k].set_rail(float(w.d.qpos[r["qadr"]]))
        self._ev("rail")
        self.log(f"rail: carriage {x0:+.3f} -> {x_t:+.3f} m in {T:.2f} s (held={self.held})")

    def _joint_path(self, a, b, n_per_rad=14):
        n = max(2, int(np.ceil(np.abs(b[:5] - a[:5]).max() * n_per_rad)))
        return [a + (b - a) * i / n for i in range(1, n + 1)]

    def _executed(self, segs, q_start):
        """The joint path Servo.run_mj executes for these rest-to-rest segments (its smoothing spline through the waypoints), sampled every 0.01 rad of path;
        the densified waypoints when the servo times paths another way."""
        if not Servo.MINJERK:
            return self.densify([q for s in segs for q in s])
        from .traj import _spline
        out, prev = [], np.asarray(q_start, float)
        for seg in segs:
            pts = np.vstack([prev[None], np.asarray(seg, float)])
            pts = pts[[0] + [i for i in range(1, len(pts)) if np.abs(pts[i] - pts[i - 1]).max() > 1e-7]]
            if len(pts) < 2:
                continue
            dq = np.abs(np.diff(pts, axis=0))
            S = np.concatenate([[0], np.cumsum(dq[:, :5].max(1) + 0.3 * dq[:, 5])])        # run_mj's path parameter
            out += list(_spline(S, pts)(np.linspace(0, S[-1], max(60, int(S[-1] / 0.01)))))
            prev = pts[-1]
        return out

    def _lift_lead_path(self, a, b, n_per_rad=14):
        """_joint_path, except that the shoulder lift gets ahead: its share of the way is (1 - c) s + c (1 - (1 - s)^3), front-loaded, its rate at most
        HOME_LIFT_LEAD of the rate of the joint with the longest travel (never faster), so the arm rises before the wrist unfolds while that joint still sets
        the duration. A cubic in the path parameter, which run_mj's smoothing spline fits exactly: a lift that stopped dead mid-path left the spline free
        to wiggle 0.2 deg past the parking pose toward the stop (test_pacing_rig's rest test)."""
        d = np.abs(b[:5] - a[:5])
        n = max(2, int(np.ceil(d.max() * n_per_rad)))
        c = float(np.clip((HOME_LIFT_LEAD * d.max() / max(d[1], 1e-9) - 1.0) / 2.0, 0.0, 1.0))     # the lift's start rate (1 + 2c) x its mean stays under the cap
        out = []
        for i in range(1, n + 1):
            s = i / n
            q = a + (b - a) * s
            q[1] = a[1] + (b[1] - a[1]) * ((1.0 - c) * s + c * (1.0 - (1.0 - s) ** 3))
            out.append(q)
        return out

    def leave_home(self, lazy=False):
        """home -> ready (joint-space, checked). No-op unless the arm is parked at home. lazy=True: do not move at all; the caller plans its
        transport straight from the parking pose (no detour over the board centre) and calls leave_home() itself if that fails."""
        if not getattr(self, "at_home", True) or lazy:
            return
        q0 = self.q_now()
        r = self.ready_pose().copy()
        r[5] = q0[5]
        r[4] = q0[4]                       # roll is free at the hover pose: do not swing it
        for mid in self._mids(q0, r):
            pts, prev = [], q0
            for q in mid + [r]:
                pts += self._joint_path(prev, q)
                prev = q
            if self.check(pts, self.held, self.rel) >= self.min_clear:
                self._go(pts, defer=True)      # merged with the next transport: no stop at the ready pose
                self.at_home = False
                return
        raise Fail("home", "no collision-free path home->ready")

    @staticmethod
    def _mids(a, b):
        """Candidate via-poses between two arm poses: direct first, then arcs that lift the upper arm first."""
        out = [[]]
        seen = []
        for lift, elb, wf in ((-1.0, 0.0, 1.2), (-0.6, 0.3, 1.2), (-1.3, 0.2, 1.4), (-0.3, 0.0, 1.0)):
            # every via-pose inside THIS arm's joint range (the long arm's shoulder_lift stops at -0.995 rad, the spring post: -1.0 / -1.3 were outside it)
            lift, elb, wf = (float(np.clip(v, LO[j] + 0.005, HI[j] - 0.005)) for v, j in ((lift, 1), (elb, 2), (wf, 3)))
            if (lift, elb, wf) in seen:
                continue
            seen.append((lift, elb, wf))
            out.append([np.array([a[0] * 0.5 + b[0] * 0.5, lift, elb, wf, b[4], a[5]])])
            out.append([np.array([b[0], lift, elb, wf, b[4], a[5]])])
        return out

    def _dist_others(self, q6, released):
        """Smallest signed distance (m) of the arm at q6 to everything except the piece `released`: every other piece, the board, the trays, the floor, itself."""
        ig = (released,) if released else ()
        return float(self.cl.min_dist(q6, None, None, ignore=ig))

    def _dist_released(self, q6, released):
        """Signed distance (m) of the arm at q6 to the piece `released` alone (capped at 50 mm)."""
        return self.cl.piece_dist(q6, released)

    def _straight_up_ok(self, qs6, released):
        """THE rule of the straight-up lift (#322). Every solid except the piece the arm has just let go of keeps the FULL margin (min_clear) at every sample of the way up. The released piece alone is exempt from the
        margin, because an open pad stands at contact distance from the piece it just grasped (-0.7 mm in the model), but only while the arm moves AWAY from it: its distance must not decrease from one sample
        to the next, until it reaches PREF_CLEAR (after that any value counts). With `released` None nothing is exempt. No global threshold is lowered."""
        prev = None
        for q in self.densify(qs6):
            if self._dist_others(q, released) < self.min_clear:
                return False
            if released:
                d = self._dist_released(q, released)
                if prev is not None and prev < PREF_CLEAR and d < prev - 1e-4:
                    return False
                prev = d
        return True

    def _lift_straight_up(self, released=None):
        """#322: the first move of every way home from a LOW pose (at or near grasp height, among the pieces: after a failed attempt, a failed place, a refused retreat) is straight up at the current tilt and heading,
        the way the arm came down. go_home's direct joint path from such a pose swept the open pad sideways (43 mm while rising 30 mm) through the pawn it had just let go of and toppled it. No-op when the arm is
        parked, already above the slow zone, or no clear straight line up exists (then the old chains are tried as before)."""
        if getattr(self, "at_home", False) or self._pq:          # parked, or a retreat is already queued (it goes up first and merges with the way home: the normal end of a move)
            return
        q0 = self.q_now()
        p = np.asarray(self.kin.fk(q0[:5])[0], float)
        zb = self.w.L.board_top
        if p[2] >= zb + SLOW_ZONE * (self.tall / REF_KING_H) - 0.002:
            return
        tilt, yaw = self.kin.tilt_yaw_deg(q0[:5])
        pts = self.line(p, np.array([p[0], p[1], zb + self.z_top]))
        qs = self.ik_path(pts, [yaw] * len(pts), [tilt] * len(pts), q0[:5], adapt=True)
        if qs is None:
            return
        qs6 = self.with_g(qs, q0[5])
        if not self._straight_up_ok(qs6, released):
            return
        self.log(f"go_home: straight up from TCP {1000 * (p[2] - zb):.0f} mm to {1000 * self.z_top:.0f} mm above the board first")
        self._go(qs6[1:])

    def _rise_to_floor(self, released, col, top, z_floor, sag, sag0):
        """go_home's floor, when the arm already stands below it (2026-12-07: the wrist loop's look after a release leaves the gripper so low that the
        open jaw and the camera housing, outside the start column, are under the floor before anything moves; then no path home holds the floor and go_home
        fell back to a slower one): first straight up at the current tilt and heading, by just enough to clear the floor (at most 80 mm), the way #322's lift
        leaves a low pose. Its own clearance rule (_straight_up_ok) applies; no-op when the start already holds the floor or no clear straight line exists."""
        if getattr(self, "at_home", False) or self._pq:
            return
        q0 = self.q_now()
        low0 = self.cl.lowest_over_board([q0], col, top, sag, HOME_FLOOR_SAG_R, self.kin.pan_xy, sag0)
        if low0 >= z_floor:
            return
        p = np.asarray(self.kin.fk(q0[:5])[0], float)
        dz = min(z_floor - low0 + 0.008, 0.08)
        tilt, yaw = self.kin.tilt_yaw_deg(q0[:5])
        pts = self.line(p, p + np.array([0.0, 0.0, dz]))
        qs = self.ik_path(pts, [yaw] * len(pts), [tilt] * len(pts), q0[:5], adapt=True)
        if qs is None:
            return
        qs6 = self.with_g(qs, q0[5])
        if not self._straight_up_ok(qs6, released):
            return
        low1 = self.cl.lowest_over_board([qs6[-1]], col, top, sag, HOME_FLOOR_SAG_R, self.kin.pan_xy, sag0)
        self.log(f"go_home: the arm starts {1000 * low0:.0f} mm over the board, under the {1000 * z_floor:.0f} mm floor: straight up {1000 * dz:.0f} mm first ({1000 * low1:.0f} mm)")
        self._go(qs6[1:])

    def _predicted_min_dist(self, segs, q_start):
        """#568: -> (commanded, predicted) {piece or "static": smallest arm distance (m)} over the stream `segs` (rest-to-rest segments, the first starting at the servo's command `q_start`) would be commanded as, and over the
        stream the servo model predicts the real arm reaches (droop + lag, Servo.predict_measured), sampled every 3rd tick, trays and every piece included. None with the ideal servo (nothing to predict) or when the
        stream cannot be built (the run would be refused by run_mj anyway: that is its own failure, not this check's). Costs about one clearance evaluation per 3 ticks (~0.7 ms): ~0.1 s a candidate."""
        srv = self.srv
        if getattr(srv, "_rs", None) is None:
            return None
        q_save = None if srv.q_cmd is None else srv.q_cmd.copy()
        streams, cur = [], np.asarray(q_start, float).copy()
        try:
            for seg in segs:
                if not len(seg):
                    continue
                srv.q_cmd = cur.copy()
                q = srv.run_mj(seg, dry=True)
                if q is not None and len(q):
                    streams.append(np.asarray(q, float))
                    cur = streams[-1][-1].copy()
        except Exception:
            return None
        finally:
            srv.q_cmd = q_save
        if not streams:
            return None
        q = np.vstack(streams)
        pm = srv.predict_measured(q)
        held, rel = self.held, self.rel
        c, p = {}, {}
        for r in q[::3]:
            self.cl.min_dist(r, held, rel, per=c)
        for r in pm[::3]:
            self.cl.min_dist(r, held, rel, per=p)
        return c, p

    def go_home(self, park=False, released=None):
        """Current pose -> ready -> home. Queued (deferred) retreats are executed in the same trajectory. park=True: the POWER-DOWN pose (w.park_q) instead of the
        between-moves home (they differ when the centred home, which is not power-off safe, is in use)."""
        self._lift_straight_up(released)
        if HOME_FLOOR:
            q_ = self.q_now()
            self._rise_to_floor(released, np.asarray(self.kin.fk(q_[:5])[0][:2], float), self.w.L.top_max, self.tall + HOME_FLOOR_MARGIN,
                                getattr(self, "home_floor_sag", HOME_FLOOR_SAG), getattr(self, "home_floor_sag0", HOME_FLOOR_SAG0))
        q0 = self.q_now()
        r = self.ready_pose().copy()
        r[5] = q0[5]
        r[4] = q0[4]
        goal = np.array((self.w.park_q if park else self.w.home_q)[self.k], float).copy()
        goal[5] = q0[5]
        if not PARK_AT_HOME_ROLL:
            goal[4] = q0[4]              # the parked wrist roll does not matter: keep it (saves up to 2.5 rad of roll swing)
        # PARK_AT_HOME_ROLL: with a side-mounted wrist housing the roll DOES matter (at roll 0.9 rad the housing sits 17 mm into the floor, at roll 0 it is 13.6 mm above): park at the home pose's roll
        # fold first, then pan: raise/fold the arm to the parking shape at the CURRENT pan (it leaves the board's height first), then swing the folded arm to the
        # parked pan. A pan swing with the arm still stretched at 2 cm above the board sweeps every piece in its arc (g004 ply 3: the whole black back rank).
        fold = np.array([q0[0], goal[1], goal[2], goal[3], q0[4], q0[5]])
        fold[1:4] = np.clip(fold[1:4], LO[1:4], HI[1:4])        # a parking pose that rests ON a stop (outside the planning range) is reached only by the LAST leg: the fold-then-pan must not pan with a joint in the stop band
        chains = [[fold, goal]] + [[goal]] + [mids + [goal] for mids in self._mids(q0, goal)[1:]] + [mids + [r, goal] for mids in self._mids(q0, r)]       # direct, lifted arcs straight home, then via the ready pose
        chains += [[r] + list(reversed(mid)) + [goal] for mid in self._mids(goal, r)]       # ... and the reversed arcs leave_home uses (parking pose reachable by direct OR arc)
        # candidates (path, split): split = index where a fold-then-pan path is cut into its two rest-to-rest segments, so the arm reaches the parking shape (the measured
        # rest) monotonically and one smoothed trajectory cannot round the corner past it toward the stop. First the shoulder-lead fold: the fold with the shoulder lift
        # finishing early (_lift_lead_path), which raises the arm before the wrist unfolds. Same end poses and, since the lift never outruns the wrist flex, the same time
        # on the real arm or less; the straight joint line (next) tipped the gripper ~40 mm down and outward first (2026-12-06, every hop).
        lead = self._lift_lead_path(q0, fold)
        cands = [(lead + self._joint_path(fold, goal), len(lead))] if HOME_FLOOR else []
        if HOME_FLOOR and HOME_DIRECT_LEAD:
            # first of all: the direct move home in ONE segment (pan and roll on the way, as the old planner's usual choice) with the shoulder lift leading. The wrist
            # flex still sets its duration, so it costs no time against the old direct path; the floor check decides whether it stays high enough (a stretched
            # arm panning low is what fold-then-pan was for, g004 ply 3), and the fold-then-pan candidates follow when it does not.
            cands.insert(0, (self._lift_lead_path(q0, goal), None))
        lead_ids = {id(c) for c in cands}             # the floor's own candidates; the rest are the old planner's, in its order
        for ci, chain in enumerate(chains):
            pts, prev = [], q0
            for q in chain:
                pts += self._joint_path(prev, q)
                prev = q
            cands.append((pts, len(self._joint_path(q0, fold)) if ci == 0 else None))
        sr = getattr(self.srv, "strict_range", None)
        cands = [c for c in cands if sr is None or band_violation(np.asarray(c[0], float)[:, :5], *sr) <= 0]
        old_order = [i for i, c in enumerate(cands) if id(c) not in lead_ids]      # the executor would refuse the rest: the stop band beyond the joint range is for the parking start / end only
        # the floor (HOME_FLOOR): first the candidates that keep every point of the arm over the board above the tallest piece (cheap, ~60 us a pose), then the collision check
        # (~0.7 ms a pose) only until one passes. The servo tracks the joint path with a few mm of error and the folded arm sweeps past the king/trays: preferring >= 5 mm
        # of clearance, then >= 2 mm, then the old 0.5 mm floor (first candidate wins within a tier).
        # a queued retreat (the end of every move: place -> retreat -> home) runs in the SAME trajectory as the first leg home, from where the servo is now: the floor is
        # evaluated on that merged spline, and the exempt column is the square the arm is working (the servo's pose now, not the end of the queued retreat)
        q_srv = np.asarray((self.srv.q_cmd if self.srv.q_cmd is not None else self.srv.q()), float).copy() if self._pq else q0
        col = np.asarray(self.kin.fk(q_srv[:5])[0][:2], float)
        top, z_floor = self.w.L.top_max, self.tall + HOME_FLOOR_MARGIN
        lows, clrs, exs = {}, {}, {}

        def ex(i):
            if i not in exs:         # the path the servo will run (the smoothing spline rounds the corner where the lift stops: 6 mm lower than the waypoints at g5)
                pts, split = cands[i]
                segs = [pts[:split], pts[split:]] if split else [pts]
                if self._pq:
                    segs[0] = list(self._pq) + list(segs[0])        # flush() runs the queued retreat together with the first segment
                exs[i] = self._executed(segs, q_srv)
            return exs[i]

        def low(i):
            if i not in lows:
                lows[i] = self.cl.lowest_over_board(ex(i), col, top, getattr(self, "home_floor_sag", HOME_FLOOR_SAG),
                                                    HOME_FLOOR_SAG_R, self.kin.pan_xy, getattr(self, "home_floor_sag0", HOME_FLOOR_SAG0))
            return lows[i]

        under = getattr(self, "tcp_under_ceiling", None)          # the rig's workspace box (set by the Twin): the safety layer refuses a plan whose TCP leaves it, and a lift
                                                                  # that leads raises the TCP (stock rig: 0.417 m against its 0.42 m top)

        def fits(i):
            return under is None or under(ex(i))

        def clr(i):
            if i not in clrs:
                clrs[i] = self.check(cands[i][0], self.held, self.rel)
            return clrs[i]

        preds = {}
        self.pred_s = 0.0                        # per go_home

        def pred(i):
            """#568: (min distance of the COMMANDED stream, min distance of the stream the real servo model is predicted to reach) of the path that will run (queued retreat + this candidate), or None
            with the ideal servo. The commanded joint path was all that was checked; the executed arm trails it by 14-30 mm in the sweep home (droop + lag) and touched a spare queen in a tray."""
            if i not in preds:
                pts, split = cands[i]
                segs = [pts[:split], pts[split:]] if split else [pts]
                if self._pq:
                    segs[0] = list(self._pq) + list(segs[0])
                import time
                t_p = time.time()
                preds[i] = self._predicted_min_dist(segs, q_srv)
                self.pred_s = getattr(self, 'pred_s', 0.0) + time.time() - t_p
            return preds[i]

        def pred_ok(i, thr):
            if i not in preds and len(preds) >= PRED_MAX:          # bounded planning time (~1.7 s per prediction at servo 1): past the cap a candidate is not trusted, the loop ends in the old choice with the WARNING
                return False
            r = pred(i)
            return r is None or predicted_ok(r[0], r[1], thr)

        tiers = (PREF_CLEAR, 0.002, 0.0005)
        pick = None
        if HOME_FLOOR:
            pick = next(((i, thr) for thr in tiers for i in range(len(cands)) if low(i) >= z_floor and fits(i) and clr(i) >= thr and pred_ok(i, thr)), None)
            if pick is None:
                self.log(f"go_home: WARNING no path home keeps the arm above the {1000 * z_floor:.0f} mm floor over the board; taking the old planner's choice")
        # no path holds the floor (or HOME_FLOOR is off): exactly the old planner's choice, its candidates in its order, the first clear one. Ranking them by
        # height picked another path instead, and near-equal heights made the pick depend on the platform (CI 2026-12-07: on GitHub's runners the retreat then
        # dragged the released pawn 1.03 mm, test_retreat_keeps_released_piece; 0.40 mm here)
        for order in (old_order, range(len(cands))):
            for thr in (tiers if pick is None else ()):
                ok = [i for i in order if clr(i) >= thr]
                if HOME_FLOOR:
                    ok = [i for i in ok if fits(i)] or ok
                if ok:
                    pick = (ok[0], thr)
                    break
        if pick is None:
            raise Fail("home", "no collision-free path home")
        ci, thr = pick
        pts, split = cands[ci]
        pr_ = pred(ci)                            # the old-choice fallback was never predicted: do it now so the WARNING below can tell
        if pr_ is not None and not predicted_ok(pr_[0], pr_[1], thr):
            self.log(f"go_home: WARNING no candidate keeps the predicted executed path at the tier: chosen candidate {ci} is predicted {min(pr_[1].values()) * 1000:.1f} mm from {min(pr_[1], key=pr_[1].get)} (commanded {min(pr_[0].values(), default=1.0) * 1000:.1f} mm); proceeding with it")
        self.log(f"go_home: candidate {ci}/{len(cands)} chosen at tier {thr*1000:.1f} mm (predicted executed clearance {('n/a' if pr_ is None else '%.1f mm' % (min(pr_[1].values(), default=1.0) * 1000))}, {len(preds)} predicted in {getattr(self, 'pred_s', 0.0):.2f} s; clearance {clr(ci)*1000:.1f} mm"
                 + (f", lowest point over the board {1000 * low(ci):.0f} mm, floor {1000 * z_floor:.0f} mm" if HOME_FLOOR else "")
                 + f"; {len(clrs)} collision-checked), {len(pts)} pts, q0 {np.round(q0, 2)}")
        if split:
            self._go(pts[:split])
            self._go(pts[split:])
        else:
            self._go(pts)
        self.at_home = True
        self._kind = "park"
        self._emit("home")
        self._ev("home")
        return True

    def park(self):
        """Move to the power-down pose (w.park_q): the only place where the servos may be switched off when the between-moves home is `powered_only`."""
        return self.go_home(park=True)

    avoid_place_yaws = ()       # #322: put-down headings the twin's placement retry excludes; empty unless a retry is running (every planner, not only the twin, reads it in _plan_place_yaws)
    powered = True              # False only after power_down() (the sim's single torque-off path)
    POWER_DOWN_TOL = 0.03       # rad: every joint within this of the park pose before torque goes off

    def power_down(self):
        """The ONLY torque-off path of the sim: park first, verify the arm is at the park pose, then mark the servo unpowered. Raises Fail('park') and leaves the arm
        powered if parking is impossible (never cut torque in the centred home: the arm would fall onto the near rank, issue #113)."""
        if self.held is not None:
            raise Fail("park", "cannot power down with a piece in the jaws")
        self.park()
        q = self.q_now()
        err = float(np.abs(q[:4] - np.asarray(self.w.park_q[self.k], float)[:4]).max())
        if err > self.POWER_DOWN_TOL:
            raise Fail("park", f"not at the park pose before power-down (off by {err:.3f} rad)")
        self.powered = False
        return True

    # ---- pick ------------------------------------------------------------------------------------
    def pick(self, name, c_xy):
        """Grasp piece `name` believed at c_xy. A piece that slips out of the jaws during the lift is looked for where it fell and re-grasped (PIECE_LOST correction)."""
        try:
            return self._pick_once(name, c_xy)
        except PieceLost as e:
            return self._recover_lost(name, e)

    def _pick_once(self, name, c_xy):
        """Grasp piece `name` whose centre is believed at c_xy (world xy). On success self.held = name. On ANY failure the grasp diagnostics hook is unregistered (it closes over this Motion: left on the world's servo it kept the
        Motion and its model copy alive for good, and ran on every tick)."""
        try:
            return self._pick(name, c_xy)
        except BaseException:
            self._drop_grasp_hook()
            raise

    def _drop_grasp_hook(self):
        h = getattr(self, "_grasp_hook", None)
        if h is not None and h in self.srv.hooks:
            self.srv.hooks.remove(h)
        self._grasp_hook = None

    def close(self):
        """Detach this Motion from its world now (collection also works: the hooks registered here are weak)."""
        self._drop_grasp_hook()

    def _pick(self, name, c_xy):
        """Grasp piece `name` whose centre is believed at c_xy (world xy). On success self.held = name."""
        w = self.w
        typ, gh, rg, hh = self.spec(name)
        self._ev("pick_start")
        self.rail_to(c_xy)
        self.focus = name
        self._kind = "approach"
        self.leave_home(lazy=LAZY_HOME)
        seed = self.ready_pose()[:5] if getattr(self, "at_home", True) else self.q_now()[:5]       # IK seed: a board-side pose when parked
        sc_ = self.tall / REF_KING_H
        keep = None
        for bump in tuple(b_ * sc_ for b_ in GRASP_BUMPS):     # grasp a little higher when the gripper body is the obstacle
            self.gh_bump = bump
            plan = self.plan_descent(name, c_xy, seed, self.z_top)
            if plan is not None and not plan.get("blocked"):
                break
            if plan is not None and (keep is None or plan["clear"] > keep[0]["clear"]):
                keep = (plan, bump)
        if (plan is None or plan.get("blocked")) and keep is not None and keep[0]["clear"] >= RELAXED_CLEAR and keep[0].get("nb", 1.0) >= self.nb_min:
            plan, self.gh_bump = {k: v for k, v in keep[0].items() if k != "blocked"}, keep[1]      # relaxed second tier
            bump = keep[1]
        if plan is None:
            raise Fail("plan_grasp", "IK infeasible for every yaw/tilt" + (" | " + self.station_note(np.asarray(c_xy, float)) if self.rb.get("rail") and self.RAIL_MODE != "follow" else ""))
        blocked0 = bool(plan.get("blocked"))
        if blocked0 and self.refiner is None:
            raise Fail("plan_grasp", f"no collision-free gripper yaw (best clearance {plan['clear']*1000:.1f} mm)")
        # (with the wrist camera a plan that is blocked at the believed square centre is not fatal: hover, look, and plan the
        #  descent on the refined centre, where the clearance is the real one)
        qs = plan["qs"]
        g_open = plan["g_open"]
        try:                                              # log the target margin and the neighbour clearance of this grasp SEPARATELY
            others_ = tuple(n_ for n_ in self.w.names if n_ != name)
            q_ = self.with_g(qs, g_open)
            tm_, nb_ = self.check(q_, ignore=others_), self.check(q_, ignore=(name,))
            self.grasp_log.append(dict(piece=name, target_margin_mm=round(min(tm_, 0.05) * 1000, 2), neighbour_mm=round(min(nb_, 0.05) * 1000, 2),
                                       rg_plan_mm=round(plan["rg"] * 1000, 1), contract=plan.get("contract"), yaw=round(float(np.degrees(plan["yaw"]))), tilt=plan["tilt"]))
        except Exception:
            pass
        top_tcp = self.kin.fk(qs[0])[0]
        self.srv.q_cmd = self.srv.q_cmd.copy()
        # open while travelling
        try:
            path = self.travel_either(top_tcp, plan, qs, g_open, label="travel_to_pick")          # straight from wherever the arm is
        except Fail:
            if not getattr(self, "at_home", True):
                raise
            self.leave_home()                                                                       # fall back: via the ready pose
            path = self.travel_either(top_tcp, plan, qs, g_open, label="travel_to_pick")
        self.at_home = False
        self.est_xy = np.asarray(c_xy, float)
        self.log(f"pick {name}: plan tilt {plan['tilt']} yaw {np.degrees(plan['yaw']):.0f} top tcp {np.round(top_tcp,3)} top tilt {self.kin.tilt_yaw_deg(qs[0][:5])[0]:.1f} q_top {np.round(qs[0][:5],2)} q_now {np.round(self.q_now()[:5],2)}")
        qs0 = qs
        g_hold = None
        for attempt in range(2 if (self.refiner is not None and not getattr(self, "single_attempt", False)) else 1):      # single_attempt: an OFFLINE plan (the real runner's twin) cannot retry on a world its own failed close changed
            qs = qdesc = qs0
            if self.refiner is not None:
                # hover above the believed position, look with the wrist camera, shift the descent onto the refined centre
                if attempt == 0:
                    self._go(path)
                self.srv.wait(0.12)
                est, sc = self.refiner(self, name, c_xy)
                self.refine_log.append(dict(name=name, guess=np.asarray(c_xy, float).tolist(), est=est.tolist(), score=float(sc),
                                            attempt=attempt))
                if self.hover_gate is not None and attempt == 0:
                    self.hover_gate(name, est, sc)
                d_est = np.linalg.norm(est - c_xy)
                if sc > (0.12 if attempt == 0 else 0.0) and d_est < 0.5 * self.w.L.square:
                    self.set_perceived(name, est, WRIST_SIGMA_M)        # the wrist look sets the target's believed position (the scan was only its prior)
                self.log(f"  refine call {name} attempt {attempt}: aim {np.round(np.asarray(c_xy, float), 4)} est {np.round(est, 4)} shift {d_est*1000:.1f} mm score {sc:.2f} (accept {'>0.12' if attempt == 0 else '>0'}, range 0.7..{0.5*self.w.L.square*1000:.0f} mm)")
                if 0.0007 < d_est < 0.5 * self.w.L.square and sc > (0.12 if attempt == 0 else 0.0):
                    # keep the grasp heading/tilt, continue the IK from the hover pose (same branch, no joint jump); accepted
                    # only if the whole shifted column is collision-free
                    tcp_n = self.tcp_from_center(est, plan["rg"], plan["yaw"])
                    zs_ = [self.kin.fk(q)[0][2] for q in qs0]
                    pts = [np.array([tcp_n[0], tcp_n[1], z]) for z in zs_]
                    qn = self.ik_path(pts, [plan["yaw"]] * len(pts), [plan["tilt"]] * len(pts), self.q_now()[:5])
                    if qn is not None:
                        self.log(f"  refine {name}: shift {d_est*1000:.1f} mm (score {sc:.2f}); shifted column clearance {self.check(self.with_g(qn, g_open), ignore=())*1000:.1f} mm, to the neighbours {self.check(self.with_g(qn, g_open), ignore=(name,))*1000:.1f} mm (need {self.nb_min*1000:.1f}), blocked0 {blocked0}")
                    else:
                        self.log(f"  refine {name}: shift {d_est*1000:.1f} mm (score {sc:.2f}); shifted column IK infeasible")
                    if (not blocked0) and qn is not None and np.abs(qn[0] - self.q_now()[:5]).max() < 0.25 and \
                            self.check(self.with_g(qn, g_open), ignore=()) >= self.min_clear and \
                            self.check(self.with_g(qn, g_open), ignore=(name,)) >= self.nb_min and \
                            self.slide_nb(name, est, plan["yaw"], plan["tilt"], qn, g_open, plan["rg"]) >= max(self.nb_min, 0.0006):          # the shifted column keeps the neighbour clearance too, and so does the slide that follows it
                        qs = qdesc = qn
                        self.est_xy = np.asarray(est, float)
                        self.refine_log[-1]["applied"] = True
                        self._go(self.with_g(qs, g_open))
                        qs = None
                    else:                      # shifted column blocked: re-plan the descent on the refined centre, bridge checked
                        c0_ = np.asarray(c_xy, float)
                        for a_ in (1.0, 0.7, 0.45, 0.2):          # the full refined shift may not fit between the neighbours: take the largest partial shift that does
                            est_a = c0_ + a_ * (np.asarray(est, float) - c0_)
                            plan2 = self.plan_descent(name, est_a, self.q_now()[:5], self.z_top)
                            if (plan2 is None or plan2.get("blocked")) and not self.no_relax:      # other headings did not clear: horizontal slide-in at the grasp height, 0.4 mm margin
                                mc0, si0 = self.min_clear, self.slide_in
                                self.min_clear, self.slide_in = min(mc0, 0.0004), True
                                try:
                                    plan2 = self.plan_descent(name, est_a, self.q_now()[:5], self.z_top)
                                finally:
                                    self.min_clear, self.slide_in = mc0, si0
                            self.log(f"  refine replan x{a_}: {'none' if plan2 is None else ('blocked' if plan2.get('blocked') else 'ok')}" + ("" if plan2 is None else f" (clear {plan2['clear']*1000:.1f} mm, nb {plan2.get('nb', -1)*1000:.1f} mm, yaw {np.degrees(plan2['yaw']):.0f} tilt {plan2['tilt']})"))
                            if plan2 is not None and not plan2.get("blocked"):
                                q2 = plan2["qs"]
                                bridge = self._joint_path(self.q_now(), np.append(q2[0], g_open))
                                if np.abs(q2[0] - self.q_now()[:5]).max() < 0.6 and self.check(bridge, ignore=()) >= self.min_clear:
                                    plan, qs0, qdesc = plan2, q2, q2
                                    self.est_xy = np.asarray(est_a, float)
                                    self.refine_log[-1]["applied"] = "replan" if a_ == 1.0 else f"replan x{a_}"
                                    self._go(bridge + self.with_g(q2[1:], g_open))
                                    qs = None
                                    break
                    if blocked0 and qs is not None:
                        raise Fail("plan_grasp", "no collision-free grasp on the refined centre either")
                    if qs is not None and d_est > self.grasp_tol() and sc > 0.4:
                        # cb-rix3: the look says the piece is farther from where this descent aims than the jaws can absorb (grasp_tol), and the refined centre could not be applied from this
                        # hover (its column or fixed-pad slide meets a neighbour, or the heading that clears it cannot be bridged to). Descending anyway closes the jaws beside the piece:
                        # it is pushed, never held, and the move ends 'target not occupied' (it did, at 2 mm: the old limit was 5 mm). 1) re-plan the whole pick from the measured centre
                        # (heading chosen for it, hover over it), once; 2) otherwise refuse and say why. (An announced j'adoube inside the move is the Player's job, not done here.)
                        self._open(g_open)
                        if not getattr(self, "_repick", False):
                            self._repick = True
                            self.log(f"  refine {name}: {d_est*1000:.1f} mm off is over the grasp tolerance {self.grasp_tol()*1000:.1f} mm and cannot be applied from this hover: re-planning the pick from the measured centre")
                            try:
                                return self._pick(name, np.asarray(est, float))
                            finally:
                                self._repick = False
                        raise Fail("plan_grasp", f"refined centre ({d_est*1000:.1f} mm off, tolerance {self.grasp_tol()*1000:.1f} mm) cannot be applied, and a re-plan from the measured centre did not help")
                if blocked0 and qs is not None and not (0.0007 < d_est < 0.5 * self.w.L.square and sc > (0.12 if attempt == 0 else 0.0)):
                    raise Fail("plan_grasp", "blocked at the square centre and the wrist look gave no usable refinement")
                if qs is not None:
                    self._go(self.join_column([self.q_now()], qs, plan["yaw"], plan["tilt"], g_open))
            else:
                self._go(path + self.join_column(path, qs, plan["yaw"], plan["tilt"], g_open))   # transport + descent as one trajectory
            self.srv.wait(0.05)
            if typ in FIXED_PAD_TYPES and plan.get("yaw") is not None and self.fixed_pad_first:
                self._seat_fixed_pad(name, plan, rg, g_open)
            g_hold = self._close(g_open)              # close on the piece until the jaw stalls
            if g_hold is not None:
                break
            if attempt == 0 and self.refiner is not None:     # missed: reopen, back up to the hover pose, look again, retry once
                self._open(g_open)
                self._go(self.with_g(qdesc[::-1], g_open))
                c_xy = self.est_xy
        if g_hold is None:
            raise Fail("grasp", "jaw closed on nothing")
        if KNIGHT_FACING_GUARD and typ == "knight":
            # the jaws stopped wider than the collar: the head or neck is on the gripper body (the knight faces outside the range the grasp was planned for).
            # Never lift it: open, back out and refuse (the player pauses; a retry would push the knight again).
            held_gap, want_gap = self.gap_of(g_hold + 0.05), KNIGHT_COLLAR_GAP * self.w.L.square / 0.057
            self.log(f"  knight grip: jaws stopped at a {held_gap*1000:.1f} mm gap, collar {want_gap*1000:.1f} mm")
            if held_gap > want_gap + KNIGHT_GAP_TOL:
                self._open(g_open)
                self._go(self.with_g(qdesc[::-1], g_open))
                self.flush()
                raise Fail("facing", f"knight facing outside the known range ({name}: jaws stopped {1000*(held_gap-want_gap):.1f} mm wider than the collar)")
        gb = self.rb["gbody"]
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = w.d.xmat[gb].reshape(3, 3), w.d.xpos[gb]
        Tp = np.eye(4)
        if self.mode == "oracle" or self.hold_oracle:      # ORACLE (flagged): the true piece pose in the hand (a real robot lifts the piece and looks at it)
            Tp[:3, :3], Tp[:3, 3] = w.mat(name), w.pos(name)
        else:                                        # believed hold pose: piece pressed against the fixed pad (r_g from the TCP
            tcp = w.d.site_xpos[self.rb["site"]]     # along -jaw axis), upright, base on the board; transverse error stays unseen
            j = np.array([np.cos(plan["yaw"]), np.sin(plan["yaw"])])
            n_ = np.array([-j[1], j[0]])                  # transverse direction (along the pad): the jaws do not move the piece along it, so the refined estimate gives it
            half_gap = 0.5 * self.gap_of(g_hold + 0.05)       # the jaws' own reading: pad-to-pad gap where they stalled (g_hold is the stall angle - 0.05)
            r_axial = (half_gap - HOLD_AXIAL_OFFSET_MM.get(typ, 0.0) / 1000.0) if typ in HOLD_GAP_TYPES else rg      # knights: the collar is narrower than the nominal radius, so the centre sits half the MEASURED gap from the fixed pad
            base_ = np.array([tcp[0] - r_axial * j[0], tcp[1] - r_axial * j[1]])
            t_ = float(np.clip((np.asarray(self.est_xy, float) - base_) @ n_, -0.02, 0.02)) if getattr(self, "est_xy", None) is not None else 0.0
            self.hold_transverse_mm = round(t_ * 1000, 1)
            Tp[:3, 3] = [base_[0] + t_ * n_[0], base_[1] + t_ * n_[1], w.L.top_at(tcp[:2]) + 0.0003]
            try:                                           # DIAGNOSTIC ONLY (reads the simulator's true pose): the believed-vs-true in-jaw offset, per piece
                tru = w.pos(name)
                self.hold_log.append(dict(piece=name, typ=typ, half_gap_mm=round(half_gap * 1000, 1), rg_mm=round(rg * 1000, 1),
                                          axial_nominal_mm=round(float((tru[:2] - np.array([tcp[0] - rg * j[0], tcp[1] - rg * j[1]])) @ j) * 1000, 1),
                                          axial_gap_mm=round(float((tru[:2] - np.array([tcp[0] - half_gap * j[0], tcp[1] - half_gap * j[1]])) @ j) * 1000, 1),
                                          axial_used_mm=round(float((tru[:2] - base_) @ j) * 1000, 1), trans_mm=round(float((tru[:2] - Tp[:2, 3]) @ n_) * 1000, 1),
                                          z_mm=round(float(tru[2] - Tp[2, 3]) * 1000, 1), tilt_deg=round(float(w.tilt_deg(name)), 1), plan_tilt=plan["tilt"], gh_mm=round(gh * 1000, 1)))
            except Exception:
                pass
        self.rel = np.linalg.inv(T) @ Tp
        self.slip_applied_z = 0.0
        self.set_in_jaw_slip_z(_in_jaw_slip.expected_slip_z(self.w.typ[name], getattr(self.w, 'pad_model', _in_jaw_slip.DEFAULT_PAD)))          # #261: the believed pose includes the expected slip (table empty: no change)
        self.held = name
        self.grasp_plan = dict(plan, g_hold=g_hold)
        w.where[name] = ("hand",)
        self.tilt_used.append(abs(plan["tilt"]))
        self._kind = "carry"
        self.hold_q = jaw_measured(self.srv)                          # the measured jaw angle with the piece between the pads: the reference for PIECE_LOST
        self.log(f"grasp {name}: piece {np.round(w.pos(name) * 1000, 1)} mm after the close, TCP {np.round(w.d.site_xpos[self.rb['site']] * 1000, 1)} mm, g_hold {g_hold:.3f}, jaw gap {1000 * self.gap_of(g_hold):.1f} mm, tilt {w.tilt_deg(name):.1f}")
        if os.environ.get("IK_GRASP_DIAG"):
            self._grasp_diag(name, plan)
        self._emit("grasp", name, self.w.L.square_of_xy(self.w.pos(name)[:2]))
        self._ev("grasped")
        return plan

    pad_centre = None          # #555: None = the module default (ON); the real Twin sets it from setup.pad_centre (default False: a real arm is not told to slide by a predicted servo error)

    def _pad_centre_on(self):
        if PAD_CENTRE_ENV is not None:
            return PAD_CENTRE_ENV != "0"
        return True if self.pad_centre is None else bool(self.pad_centre)

    def _seat_fixed_pad(self, name, plan, rg, g_open):
        """Fixed-pad-first: the descent stands the fixed pad off the piece by (upper-bound radius - radius at the grip) + GRIP_MARGIN (the jaw column passes the crown); before closing, slide the
        TCP horizontally toward the piece until the fixed pad is FIXED_PAD_TOUCH from it, so the moving jaw does not push the piece (up to 12 mm per close at the old stand-off, which became
        the in-jaw offset and tilt, hence 5-10 mm placement errors for bishops and rooks)."""
        w = self.w
        j = np.array([np.cos(plan["yaw"]), np.sin(plan["yaw"])])
        c = np.asarray(self.est_xy if getattr(self, "est_xy", None) is not None else w.pos(name)[:2], float)
        tcp = np.asarray(w.d.site_xpos[self.rb["site"]], float).copy()
        stand = float((tcp[:2] - c) @ j) - rg                       # fixed-pad face to the piece surface along the closing axis (m), from the ESTIMATED centre
        move = stand - FIXED_PAD_TOUCH                              # stop a hair short of contact
        if move < 5e-4 or move > 0.02:
            self.log(f"  fixed-pad-first: stand-off {stand*1000:.1f} mm, no slide")
            move = 0.0
        # #555: the TCP is also off the piece ALONG the pad (the stiff servo sags 2-5 mm sideways at the descent bottom, by heading): the pawn then sits near a pad end, slides out of the jaws in the first
        # 0.2 s of the carry (d7d5, h7h5, a7a5), or the pad lands on it and shoves it (b7b5, c7c5, f7f5). Centre the TCP on the piece along the pad in the same slide.
        n = np.array([-j[1], j[0]])
        lat = float((tcp[:2] - c) @ n) if self._pad_centre_on() else 0.0
        if abs(lat) < 5e-4 or abs(lat) > 0.01:
            lat = 0.0
        if move == 0.0 and lat == 0.0:
            return
        tcp_n = tcp.copy()
        tcp_n[:2] -= move * j + lat * n
        qn = self.ik_path([tcp_n], [plan["yaw"]], [plan["tilt"]], self.q_now()[:5])
        if qn is None:
            self.log("  fixed-pad-first: IK failed, no slide")
            return
        if self.check(self.with_g(qn, g_open), ignore=(name,)) < max(self.nb_min, 0.0006):
            self.log("  fixed-pad-first: the slide would meet a neighbour, no slide")
            return
        self.log(f"  fixed-pad-first: sliding {move*1000:.1f} mm toward the piece (stand-off {stand*1000:.1f} mm), {-lat*1000:.1f} mm along the pad")
        self._go([np.append(qn[0], g_open)])
        self.srv.wait(0.1)

    def _grip_watch(self):
        """Log-only grip check (ik_chess.grip_check, the SAME state machine the real recorder runs on the real jaw): fed every tick of the close and the hold; it never changes the motion."""
        try:
            from .grip_check import GripWatch, sim_params
            return GripWatch(sim_params(-0.17, self.g_for_gap(0.004), self.g_for_gap(0.060)))
        except Exception:          # noqa: BLE001
            return None

    def _grip_feed(self, gw, srv, cmd, gm):
        if gw is None:
            return
        try:
            load = 100.0 * float(srv.d.actuator_force[srv.rb["act"][5]]) / 1.0          # the gripper actuator's force as a % of its 1 N.m force range: the sim's Present_Load
            for ev in gw.update(srv.t, cmd, gm, load):
                self.grip_events.append(dict(ev, load_pct=round(load, 1), t_sim=round(float(srv.t), 2)))
                self.log(f"grip_check: {ev['event']} {ev.get('verdict', '')} (log only, nothing stopped)")
        except Exception:          # noqa: BLE001
            pass

    def _close(self, g_open, rate=1.2):
        self.flush()
        srv = self.srv
        cmd = g_open
        base = srv.q_cmd.copy()
        prev = None
        still = 0
        gi = 5
        gw = self._grip_watch()
        while cmd > -0.17:
            cmd = max(-0.17, cmd - rate * srv.dt)
            q = base.copy()
            q[gi] = cmd
            srv.tick(q)
            gm = srv.q()[gi]
            self._grip_feed(gw, srv, cmd, gm)
            if prev is not None and (cmd - gm) > 0.02 and abs(gm - prev) < 0.0015:
                still += 1
            else:
                still = 0
            prev = gm
            if still >= 4:
                hold = gm - 0.05
                q[gi] = hold
                for _ in range(int(0.25 / srv.dt)):
                    srv.tick(q)
                    self._grip_feed(gw, srv, hold, srv.q()[gi])
                return hold
        gm = srv.q()[gi]
        if gm < self.g_for_gap(0.004):
            return None
        hold = gm - 0.05              # stall not detected on the way (heavy / large piece): still keep a squeeze command below the contact
        q[gi] = hold
        for _ in range(int(0.25 / srv.dt)):
            srv.tick(q)
            self._grip_feed(gw, srv, hold, srv.q()[gi])
        return hold

    # ---- place -----------------------------------------------------------------------------------
    def set_in_jaw_slip_z(self, dz):
        """#261: set the in-jaw z slip (m, actual minus believed along the gripper frame's z) the believed held pose includes; replaces the previous value (the table's, or an earlier measurement).
        The hook for a value measured at grasp time (wrist camera, real servo load); also used with the table value right after the close."""
        self.rel = np.array(self.rel, float)
        self.rel[2, 3] += float(dz) - float(self.slip_applied_z)
        self.slip_applied_z = float(dz)

    def _off(self, q5):
        """World vector (piece base centre - TCP) for the held piece at arm pose q5."""
        p, R = self.kin.fk(q5)
        Tg = np.eye(4)
        Tg[:3, :3] = R
        Tg[:3, 3] = self.kin.d.xpos[self.kin.gbody]
        return (Tg @ self.rel)[:3, 3] - p

    def place_column(self, target_xy, yaw, tilt, z_hi, q_seed, base_z=None):
        """TCP column that lands the HELD piece's base centre on target_xy; returns list of q5 (top first)."""
        zb = self.w.L.top_at(target_xy) + PLACE_LIFT if base_z is None else base_z
        q = np.asarray(q_seed, float)
        off = np.array([0.0, 0.0, 0.0])
        tcp_bot = None
        # fixed-point iterate TCP so the held piece's base lands on target
        guess = np.array([target_xy[0], target_xy[1], zb + self.spec(self.held)[1]])
        for _ in range(4):
            qb = self.ik_path([guess], [yaw], [tilt], q)
            if qb is None:
                return None
            q = qb[0]
            off = self._off(q)
            guess = np.array([target_xy[0], target_xy[1], zb]) - off
        for lean in LEANS:
            zh = guess[2] + (z_hi - zb)
            while zh > guess[2] + 0.035:
                pts = self.line([guess[0], guess[1], zh], guess)
                n = len(pts)
                tl = [tilt + lean * (i / max(n - 1, 1)) for i in range(n)]       # bottom-up: leaning grows toward the top
                qs = self.ik_path(pts[::-1], [yaw] * n, tl, qb[0])
                if qs is not None:
                    return qs[::-1]
                zh -= 0.012
        return None

    def plan_place(self, target_xy, q_seed):
        name = self.held
        typ, gh, rg, hh = self.spec(name)
        g_hold, g_open = self.grasp_plan["g_hold"], self.g_for_gap(2 * rg + self.open_extra)
        best = None
        yl = np.asarray(YAWS + self.yaw_offset, float)
        if PLACE_FACING and typ == "knight" and not getattr(self, "_place_any_yaw", False):
            yg = float(self.grasp_plan["yaw"])                 # the facing rides with the jaw heading: keep it (inside the prior) unless nothing is reachable
            near = yl[np.abs((yl - yg + np.pi) % (2 * np.pi) - np.pi) <= 0.45]
            if len(near):
                self._place_any_yaw = True
                try:
                    p_near = self.plan_place_yaws(target_xy, q_seed, near)
                finally:
                    self._place_any_yaw = False
                if p_near is not None and not p_near.get("blocked"):
                    return p_near
                self.log("  knight cannot be put down facing as picked: using any heading")
        return self.plan_place_yaws(target_xy, q_seed, yl)

    def plan_place_yaws(self, target_xy, q_seed, yaws):
        return self._clear_search("place", self.held, self._plan_place_yaws(target_xy, q_seed, yaws), lambda: self._plan_place_yaws(target_xy, q_seed, yaws))

    def _plan_place_yaws(self, target_xy, q_seed, yaws):
        name = self.held
        typ, gh, rg, hh = self.spec(name)
        g_hold, g_open = self.grasp_plan["g_hold"], self.g_for_gap(2 * rg + self.open_extra)
        best = None
        found = None                     # wide_search: the best acceptable put-down over the tilts tried so far
        for tilt in self.tilts_for(target_xy):
            good = []
            for yaw in self.yaw_order(yaws, target_xy):
                if self._over_budget():
                    break
                if any(abs((yaw - a_ + np.pi) % (2 * np.pi) - np.pi) < 1e-6 for a_ in self.avoid_place_yaws):
                    continue
                qs = self.place_column(target_xy, yaw, tilt, self.place_top(target_xy), q_seed)
                if qs is None:
                    continue
                c1 = self.check(self.with_g(qs, g_hold), name, self.rel)
                c2 = self.check(self.with_g(qs, g_open), name, self.rel)
                good.append((min(c1, c2), yaw, tilt, qs))
                if min(c1, c2) >= GOOD_CLEAR:
                    break
            ok = [c for c in good if c[0] >= self.min_clear]
            if ok:
                b = max(ok, key=lambda c: c[0])
                cand = dict(clear=b[0], yaw=b[1], tilt=b[2], qs=b[3], g_open=g_open)
                if not self.wide_search or b[0] >= PREF_CLEAR:
                    return cand if found is None or b[0] >= found["clear"] else found
                if found is None or b[0] > found["clear"]:
                    found = cand
                continue
            if good and (best is None or max(c[0] for c in good) > best["clear"]):
                b = max(good, key=lambda c: c[0])
                best = dict(clear=b[0], yaw=b[1], tilt=b[2], qs=b[3], g_open=g_open, blocked=True)
        return found if found is not None else best

    def _guarded_place(self, full, plan, g_hold, qs_full):
        """#261, opt-in guarded move (Will and Grossman 1975; Mason 1981): drive the put-down path normally down to GUARD_ZONE above the planned put-down TCP, then lower slowly (GUARD_SPEED) from there
        to GUARD_BELOW below it, tick by tick, and stop at the first contact the detector reports (GUARD_DETECTOR, tracking error by default). The command is then re-solved at the MEASURED TCP height
        through IK (same xy and orientation; the servo keeps its holding torque, which a command equal to the present joints would zero), so the jaws open without a push. Returns the retreat column
        with its lowest points replaced by the pose the arm stands in."""
        srv, kin = self.srv, self.kin
        zs = [float(kin.fk(q[:5])[0][2]) for q in full]
        z_plan = zs[-1]
        idx = max([i for i, z in enumerate(zs) if z >= z_plan + GUARD_ZONE] or [0])
        self._go(full[:idx + 1])
        q_seed = np.asarray(srv.q_cmd, float)[:5]
        p0 = np.asarray(kin.fk(q_seed)[0], float)
        tilt_e, yaw_e = kin.tilt_yaw_deg(q_seed)
        zl = np.arange(p0[2], z_plan - GUARD_BELOW - 1e-9, -0.0005)
        if len(zl) < 3:
            self._go(full[idx + 1:])
            return qs_full
        pts = [np.array([p0[0], p0[1], z]) for z in zl]
        qd = self.ik_path(pts, [yaw_e] * len(pts), [tilt_e] * len(pts), q_seed)
        if qd is None:
            self.log("guarded place: IK failed for the guarded stretch: unguarded descent")
            self._go(full[idx + 1:])
            return qs_full
        det = GUARD_DETECTOR()
        step_per_tick = GUARD_SPEED * srv.dt / 0.0005
        n_ticks = int(np.ceil((len(zl) - 1) / step_per_tick))
        contact = None
        for k in range(1, n_ticks + 1):
            f = min(k * step_per_tick, len(zl) - 1)
            i0 = int(np.floor(f))
            i1 = min(i0 + 1, len(zl) - 1)
            q5 = np.asarray(qd[i0], float) + (np.asarray(qd[i1], float) - np.asarray(qd[i0], float)) * (f - i0)
            cmd = np.asarray(srv.q_cmd, float).copy()
            cmd[:5] = q5
            srv.tick(cmd)
            z_meas = float(kin.fk(np.asarray(srv.q(), float)[:5])[0][2]) * 1000
            z_cmd = float(kin.fk(q5)[0][2]) * 1000
            if det.update(z_meas, z_cmd):
                contact = dict(tick=k, of=n_ticks, z_meas_mm=round(z_meas, 3), z_cmd_mm=round(z_cmd, 3), below_plan_mm=round((z_plan * 1000 - z_meas), 3))
                break
        if contact is None:
            self.guard_log.append(dict(piece=self.held, contact=None, ticks=n_ticks))
            self.log(f"guarded place: no contact within {GUARD_BELOW * 1000:.1f} mm below the plan: stopping at the bottom of the stretch")
            return qs_full
        z_cur = float(kin.fk(np.asarray(srv.q(), float)[:5])[0][2])
        p_cmd = np.asarray(kin.fk(np.asarray(srv.q_cmd, float)[:5])[0], float)
        qn = self.ik_path([np.array([p_cmd[0], p_cmd[1], z_cur])], [yaw_e], [tilt_e], np.asarray(srv.q_cmd, float)[:5])
        if qn is not None:
            q_a = np.asarray(srv.q_cmd, float).copy()
            q_b = q_a.copy()
            q_b[:5] = qn[0]
            for j in range(1, 11):
                srv.tick(q_a + (q_b - q_a) * (j / 10))
            srv.wait(0.1)
        contact["recommanded"] = qn is not None
        self.guard_log.append(dict(piece=self.held, contact=contact, ticks=n_ticks))
        self.log(f"guarded place: contact at tick {contact['tick']} of {n_ticks}, TCP {contact['below_plan_mm']:+.2f} mm below the planned height; command re-solved at the measured height")
        keep = [q for q in qs_full if float(kin.fk(np.asarray(q, float)[:5])[0][2]) >= z_cur + 0.0003]
        return keep + ([np.asarray(qn[0], float)] if qn is not None else [np.asarray(qs_full[-1], float)])

    def _board_load(self, name):
        """Sum of the normal contact forces (N) between piece `name` and the board surface. In the sim this stands for the load/tracking-error rise a real servo reports."""
        w = self.w
        gs, surf = set(int(g) for g in self.cl.piece_g[name]), self.cl.surf_g
        f6, tot = np.zeros(6), 0.0
        for i in range(w.d.ncon):
            c = w.d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in gs and g2 in surf) or (g2 in gs and g1 in surf):
                mujoco.mj_contactForce(w.m, w.d, i, f6)
                tot += abs(float(f6[0]))
        return tot

    def _board_load_window(self, name, seconds=0.06):
        """Largest piece-board load (N) over `seconds` of holding the present command. A single reading flickers to 0 on alternate ticks (the contact list of the last substep), so one sample cannot tell loaded from free."""
        peak = [0.0]

        def hook(srv):
            peak[0] = max(peak[0], self._board_load(name))
        self.srv.hooks.append(hook)
        try:
            self.srv.wait(seconds)
        finally:
            self.srv.hooks.remove(hook)
        return peak[0]

    def _unload_before_release(self, name, plan):
        """#261: the put-down command is a little below where the piece meets the board (it stands higher in the jaws / tilted than the believed pose), so the arm presses the piece onto the board and, when
        the jaw opens, relaxes down by that much (invariant no_release_dip: TCP may not go down while the jaw opens). Raise the command in a few moves (a probe, then a secant on the board load), through IK like any pose, until the board no longer
        carries the piece (the servo keeps its holding torque; a command equal to the present joints would zero it), THEN open the jaw."""
        if not UNLOAD_BEFORE_RELEASE or GUARDED_PLACE:
            return None
        raised, f = 0.0, self._board_load_window(name)
        f_start = f
        weight = float(self.w.m.body_mass[self.w.bid[name]]) * 9.81          # a piece resting on the board and carried by it alone loads it with its weight: that is "unloaded" (more is the arm pressing, less is the arm lifting it)
        f_free = weight + UNLOAD_FORCE
        qc = np.asarray(self.srv.q_cmd, float)
        p0 = np.asarray(self.kin.fk(qc[:5])[0], float)
        hist = [(0.0, f)]
        for _ in range(UNLOAD_ITERS):
            if f <= f_free or raised >= UNLOAD_MAX:
                break
            # ONE move to the next raise (a move costs ~0.4 s whatever its length, so 0.05 mm steps cost 8 s per mm): a short probe first, then the secant of (raise, load) aimed 10 % short of the free load
            if len(hist) < 2 or hist[-2][1] - hist[-1][1] <= 1e-6:
                target = raised + UNLOAD_PROBE
            else:
                slope = (hist[-2][1] - hist[-1][1]) / (hist[-1][0] - hist[-2][0])          # N per m of raise
                target = raised + max(UNLOAD_STEP, 0.9 * (f - f_free) / slope)
            target = min(target, UNLOAD_MAX)
            q5, e_, te_, he_ = self.kin.solve(p0 + np.array([0.0, 0.0, target]), plan["yaw"], plan["tilt"], qc[:5], iters=60, tol=1e-6)          # tight tolerance: ik_path accepts a 0.3 mm error, which returns the seed for a step this small
            if e_ > 1e-4 or te_ > 0.5 or abs(he_) > 0.02:
                break
            qc = np.append(q5, float(self.srv.q_cmd[5]))
            self._go([qc])
            raised = target
            f = self._board_load_window(name)
            hist.append((raised, f))
        if raised > 0.0:
            self.log(f"release: {name}: put-down preload removed, command raised {raised * 1000:.2f} mm (board load {f_start:.2f} -> {f:.2f} N)")
            self.srv.wait(0.1)
            return np.asarray(qc, float)
        return None

    def _seat(self, name, plan, target_xy, qs):
        """The held piece hangs a few mm above the board (it slides up in the foam pads while the jaws close and the arm lifts it; the planned height assumes it did not: queen 3.7 mm,
        king 2-3.4 mm in the 30-ply audit), so the release is a drop that tilts it and shifts it 3-4 mm. Lower the gripper slowly (SEAT_SPEED) until the piece's base touches
        the board (the sim's piece-board contact stands for the load / joint-error rise a real servo shows), press SEAT_PRESS further so a tilted base sits flat, then release."""
        if not SEAT:
            return
        w, srv = self.w, self.srv
        gs = set(int(g) for g in self.cl.piece_g[name])
        surf = self.cl.surf_g

        def seated():
            if w.pos(name)[2] > w.L.top_at(target_xy) + 0.0003:          # a tilted piece touches the board with one edge while its centre still hangs 2 mm high: not seated yet
                return False
            for i in range(w.d.ncon):
                c = w.d.contact[i]
                g1, g2 = int(c.geom1), int(c.geom2)
                if (g1 in gs and g2 in surf) or (g2 in gs and g1 in surf):
                    return True
            return False
        load = SEAT_SENSE == "load"
        if not load and seated():
            return
        qd = self.place_column(np.asarray(target_xy, float)[:2], plan["yaw"], plan["tilt"], self.place_top(target_xy), np.asarray(qs[-1], float)[:5], base_z=w.L.top_at(target_xy) + PLACE_LIFT - SEAT_MAX)
        if qd is None:
            return
        q0 = srv.q_cmd.copy()
        q1 = np.append(np.asarray(qd[-1], float)[:5], q0[5])
        n = max(1, int(SEAT_MAX / SEAT_SPEED / srv.dt))
        act = list(self.rb["act"][:5])
        f_hist, e_hist = [], []
        extra, k_or, nbad = None, None, 0
        for k in range(1, n + 1):
            srv.tick(q0 + (q1 - q0) * (k / n))
            if k_or is None and seated():
                k_or = k                                           # where the simulator's piece/board contact says it is seated (comparison / diagnostics only in load mode)
            f_hist.append(np.array([w.d.actuator_force[a_] for a_ in act]))
            e_hist.append(srv.q()[:5] - srv.q_cmd[:5])
            if load:
                if extra is None and k > SEAT_BASE_TICKS[1]:
                    f0 = np.mean(f_hist[SEAT_BASE_TICKS[0]:SEAT_BASE_TICKS[1]], axis=0)
                    e0 = np.mean(e_hist[SEAT_BASE_TICKS[0]:SEAT_BASE_TICKS[1]], axis=0)
                    dF = float(np.abs(f_hist[-1] - f0).max())
                    dE = float(np.abs(e_hist[-1] - e0).max())
                    nbad = nbad + 1 if (dF > SEAT_F_THR or dE > SEAT_E_THR) else 0
                    if os.environ.get("IK_SEAT_DIAG"):
                        self.log(f"SEAT_SIGNAL {name} k{k}: dLoad {dF:.4f} N.m dErr {dE:.5f} rad oracle_seated {k_or is not None}")
                    if nbad >= 2:
                        extra = k + max(1, int(SEAT_PRESS / SEAT_SPEED / srv.dt))
            elif extra is None and k_or is not None:
                extra = k + max(1, int(SEAT_PRESS / SEAT_SPEED / srv.dt))
            if extra is not None and k >= extra:
                break
        self.seat_log.append(dict(piece=name, mode=SEAT_SENSE, ticks=k, of=n, sensed=extra is not None, oracle_tick=k_or, below_mm=round(1000 * SEAT_MAX * k / n, 2)))
        self.log(f"release: {name} seated ({SEAT_SENSE}) after {k} of {n} steps ({1000 * SEAT_MAX * k / n:.1f} mm below the planned height; oracle contact at step {k_or}){'' if extra is not None else ' WITHOUT contact (capped)'}")
        srv.wait(0.1)

    def _retreat_shift(self, name, plan, target_xy, qs, g_ret):
        """#375: the retreat column after the release, checked against the piece just put down (the planner never did: the place search ignores the piece in the jaws, and the retreat runs later, merged into the
        next move, where the guard counts that piece). The fixed pad stands GRIP_MARGIN off the piece's stem at the grasp height, but a crown or flare above it is wider: a straight lift can leave the gripper body
        0.2 to 0.7 mm inside the piece's model for the first 25 mm (king b_K_0, capsules c7/c8/c10/c11 beside the castling rook, at #217's lower grasp heights). When the straight retreat does not keep
        min_clear to everything once it has left the contact range (check_leaving), shift the whole retreat column away from the fixed pad (along the jaw axis, the direction piece -> pad) by the smallest
        step of RETREAT_SHIFTS that does; the straight retreat stays when it already passes or nothing passes. min_clear is not touched."""
        if self.spec(name)[0] == "knight":
            return qs
        j = np.array([np.cos(plan["yaw"]), np.sin(plan["yaw"])])
        base = self.check_leaving(self.with_g(qs[::-1], g_ret), None, None)
        if base >= self.min_clear:
            return qs
        P = [np.asarray(self.kin.fk(np.asarray(q, float)[:5])[0], float) for q in qs]          # the planned retreat's TCP points, top first
        zb = P[-1][2]
        for s_ in RETREAT_SHIFTS:
            for ramp in RETREAT_RAMPS:
                # the shift grows with the height above the release pose (0 at the bottom, the gentlest ramp that works: the retreat then starts exactly where the arm stands, no sideways step, no dip below the release pose, invariant no_release_dip); ramp 0 = the whole column shifted at once, the last resort when the arm already stands inside the piece's model
                pts = [p_ + s_ * (min(1.0, (p_[2] - zb) / ramp) if ramp > 0 else 1.0) * np.array([j[0], j[1], 0.0]) for p_ in P]
                q2 = self.ik_path(pts[::-1], [plan["yaw"]] * len(pts), [plan["tilt"]] * len(pts), np.asarray(qs[-1], float)[:5])
                if q2 is None:
                    continue
                qs2 = [np.asarray(q, float)[:5] for q in q2][::-1]
                c = self.check_leaving(self.with_g(qs2[::-1], g_ret), None, None)
                if c >= self.min_clear:
                    self.log(f"release: {name}: the straight retreat keeps only {base*1000:.2f} mm: the column is shifted {s_*1000:.1f} mm away from the fixed pad over its first {ramp*1000:.0f} mm ({c*1000:.2f} mm)")
                    return qs2
        self.log(f"release: {name}: the straight retreat keeps only {base*1000:.2f} mm and no shift of up to {RETREAT_SHIFTS[-1]*1000:.1f} mm keeps {self.min_clear*1000:.1f} mm: retreating straight")
        return qs

    def _step_off(self, name, plan, target_xy, qs, g_ret):
        """Release done, jaws open, but a piece that leans on a pad (a pawn tilts 4 deg onto the fixed pad as the jaws open) is lifted by the retreat: the foam pad (friction 2.2)
        carries it up 8 mm and drops it 2 mm off (e2e4 at border 0.015). Where the sim reports a pad touching the piece, slide the open gripper horizontally AWAY from the
        touching side (contact normal, not an assumed jaw axis) until the contact is gone, then retreat along the shifted column. Returns the column to retreat along."""
        if not STEP_OFF:
            return qs
        w, srv = self.w, self.srv
        gs = set(int(g) for g in self.cl.piece_g[name])
        skip = set(int(g) for g in self.cl.surf_g)

        def touch_dir():
            d, n = np.zeros(2), 0
            for i in range(w.d.ncon):
                c = w.d.contact[i]
                g1, g2 = int(c.geom1), int(c.geom2)
                if (g1 in gs) == (g2 in gs) or float(c.dist) > 0.0002:
                    continue
                o = g2 if g1 in gs else g1
                if o in skip or w.m.geom_bodyid[o] == 0:
                    continue
                nrm = np.array(c.frame[:3], float) * (1.0 if g1 in gs else -1.0)           # from the piece towards the gripper
                d += nrm[:2]
                n += 1
            return (d / np.linalg.norm(d)) if n and np.linalg.norm(d) > 1e-6 else None
        d0 = touch_dir()
        if d0 is None:
            return qs
        _j = np.array([np.cos(plan["yaw"]), np.sin(plan["yaw"])])
        self.log(f"release: STEP_OFF_DIAG {name}: contact normal (piece->pad) . jaw axis j = {float(d0 @ _j):+.2f} (+1: fixed pad on the +j side as the geometric model assumes), along transverse {float(d0 @ np.array([-_j[1], _j[0]])):+.2f}")
        qs2 = self.place_column(np.asarray(target_xy, float)[:2] + STEP_OFF_MAX * d0, plan["yaw"], plan["tilt"], self.place_top(target_xy), np.asarray(qs[-1], float)[:5])
        if qs2 is None:
            return qs
        c = self.check(self.with_g(qs2, g_ret), None, None, (name,))
        if c < self.min_clear:
            self.log(f"release: step-off of {1000 * STEP_OFF_MAX:.1f} mm not clear ({1000 * c:.1f} mm): retreating straight")
            return qs
        q0 = srv.q_cmd.copy()
        q1 = np.append(np.asarray(qs2[-1], float)[:5], q0[5])
        n = max(1, int(STEP_OFF_MAX / 0.004 / srv.dt))
        k_end = n
        for k in range(1, n + 1):
            srv.tick(q0 + (q1 - q0) * (k / n))
            if touch_dir() is None:
                k_end = min(n, k + 3)
                break
        for k in range(k + 1, k_end + 1):
            srv.tick(q0 + (q1 - q0) * (k / n))
        srv.wait(0.15)
        self.log(f"release: {name}: gripper stepped {1000 * STEP_OFF_MAX * k_end / n:.1f} mm off the touching pad; contact {'gone' if touch_dir() is None else 'STILL THERE'}")
        return qs2

    def _carry_plan(self, target_xy):
        """Plan the put-down column and the carry to it under the CURRENT corridor mode. Returns (plan, g_hold, qs_full, qs, path, col): `path` the carry, `col` the joining column. Moves nothing."""
        plan = self.plan_place(target_xy, self.q_now()[:5])
        if plan is not None and plan.get("blocked") and plan["clear"] >= RELAXED_CLEAR:
            plan = {k: v for k, v in plan.items() if k != "blocked"}               # relaxed second tier
        if plan is None:
            raise Fail("plan_place", "IK infeasible for every yaw/tilt" + (" | " + self.station_note(np.asarray(target_xy, float)) if self.rb.get("rail") and self.RAIL_MODE != "follow" else ""))
        if plan.get("blocked"):
            raise Fail("plan_place", f"no collision-free approach (best {plan['clear']*1000:.1f} mm)")
        g_hold = self.grasp_plan["g_hold"]
        qs_full = qs = plan["qs"]
        if self._corridor_on():          # the carry joins the column at the entry height (low); the retreat after the release still climbs the whole column
            zs_ = [float(self.kin.fk(q)[0][2]) for q in qs]
            need = zs_[-1] + self.entry_len(target_xy)
            ia = max([i for i, z in enumerate(zs_) if z >= need - 1e-9] or [0])
            qs = qs[ia:]
        top_tcp = self.kin.fk(qs[0])[0]
        path = self.travel_either(top_tcp, plan, qs, g_hold, label="carry", held=self.held, rel=self.rel)
        return plan, g_hold, qs_full, qs, path, self.join_column(path, qs, plan["yaw"], plan["tilt"], g_hold, self.held, self.rel)

    def _low_path_clear(self, target_xy):
        """#299, the user's rule: the low carry is for moves whose low path is clear, not for risky ones (a knight coming out from behind its pawns). The straight low path of the carried piece, from where it stands to the
        target, is CLEAR when no other piece is on it in the sense of carry.on_corridor with PREF_CLEAR (5 mm) as the plan-view clearance: within r_held + r_piece + 5 mm of the path (a neighbour the path only
        moves away from does not count). Existing geometry and the existing 5 mm; chosen from no scorecard cell."""
        r_h, _ = self.piece_dims(self.held)
        poly = np.array([np.asarray(self.w.pos(self.held)[:2], float), np.asarray(target_xy, float)[:2]])
        hit = _carry.on_corridor(poly, r_h, self.obstacles(exclude=(self.held,)), xy_clear=PREF_CLEAR)
        if hit:
            self.log(f"carry: risky move, the low carry is not tried ({', '.join(o[0] for o in hit)} on the straight low path)")
        return not hit

    def _carry_choice(self, target_xy):
        """#299: with the low carry switched on, the WHOLE carry (corridor entry height, column top, arc) is planned both ways and the low one is used only when it keeps at least the clearance of the normal carry
        (the housing counted, the held piece included); otherwise the move is planned exactly as with the low carry off (and a low carry that fails to plan falls back to it)."""
        global CARRY_CORRIDOR
        self.carry_kept_low = False
        if not (CARRY_CORRIDOR and self._corridor_on()):
            return self._carry_plan(target_xy)

        def meas(res):
            hv, self.cl.housing_veto = self.cl.housing_veto, MOUNT_REACH
            try:
                return self.check_leaving(list(res[4]) + list(res[5]), self.held, self.rel)
            finally:
                self.cl.housing_veto = hv
        low = None
        if not self._low_path_clear(target_xy):
            self.carry_decisions = getattr(self, "carry_decisions", []) + [dict(kept="normal", reason="risky")]
            CARRY_CORRIDOR = False                    # a risky move is not tried low (the user's rule, #299): exactly the normal carry
            try:
                return self._carry_plan(target_xy)
            finally:
                CARRY_CORRIDOR = True
        try:
            low = self._carry_plan(target_xy)
        except Fail as e:
            self.log(f"carry: the low carry does not plan ({e}): the normal carry")
        CARRY_CORRIDOR = False
        try:
            normal = self._carry_plan(target_xy)
        except Fail:
            if low is None:
                raise
            self.carry_kept_low = True
            return low
        finally:
            CARRY_CORRIDOR = True
        if low is None:
            return normal
        c_low, c_normal = meas(low), meas(normal)
        self.carry_decisions = getattr(self, "carry_decisions", []) + [dict(low_mm=round(c_low * 1000, 4), normal_mm=round(c_normal * 1000, 4), kept="low" if c_low >= c_normal - TIE_EPS else "normal")]          # #299: what the planner judged (the scorecard reports it next to the executed clearance)
        if c_low >= c_normal - TIE_EPS:          # float noise only (1 micrometre): the same limiting pose gives values that differ in the 6th digit (e2-e4 long arm: 30.87 vs 30.87 mm refused on a float); a real loss is refused
            self.log(f"carry: low carry kept (clearance {c_low*1000:.2f} mm, the normal carry's {c_normal*1000:.2f} mm)")
            self.carry_kept_low = True
            return low
        self.log(f"carry: low carry refused ({c_low*1000:.2f} mm against the normal carry's {c_normal*1000:.2f} mm): the normal carry")
        return normal

    def place(self, target_xy, where=None, target_label=None):
        """Carry the held piece to target_xy and set it down. A piece lost in transit is re-grasped where it fell and the place is retried (PIECE_LOST correction)."""
        name = self.held
        try:
            return self._place_once(target_xy, where, target_label)
        except PieceLost as e:
            self._recover_lost(name, e)
            return self._place_once(target_xy, where, target_label)

    def _place_once(self, target_xy, where=None, target_label=None):
        """Carry the held piece to target_xy and set it down; opens, retreats vertically. Returns the plan."""
        w = self.w
        name = self.held
        assert name is not None
        self.rail_to(target_xy)                      # carry hop (arm held still, piece in the jaws) when the target is not abreast of the arm
        plan, g_hold, qs_full, qs, path, col = self._carry_choice(target_xy)
        if self.carry_log and self.carry_log[-1].get("label") == "carry":
            self.carry_log[-1]["peak_tcp_mm"] = round(float(max(self.kin.fk(q[:5])[0][2] for q in path) - self.w.L.board_top) * 1000, 1)
        if GUARDED_PLACE:
            qs_full = self._guarded_place(path + col, plan, g_hold, qs_full)
        else:
            t_carry0 = self.srv.t
            try:
                self._go(path + col)
            except Fail as e:
                if e.phase != "torque" or not getattr(self, "carry_kept_low", False):
                    raise
                # #299: the low carry was chosen on the plan, but the executor refused its smoothed path (the smoother cut a corner of the merged lift-and-slide path near a neighbour: test_twin [shift_mm2]); nothing was
                # executed (the refusal comes before the first tick) and the queue is cleared: carry the piece the normal way. The decision is recorded.
                ran = float(self.srv.t - t_carry0)          # simulated seconds that ran before the refusal: 0 when the guard refused the trajectory before the first tick; anything else is a real state change
                self.log(f"carry: the executor refused the low carry's path ({e}) after {ran:.3f} s of simulated time ({int(round(ran / self.srv.dt))} ticks): the normal carry, planned from the CURRENT state (never re-run from the start, #88)")
                self.carry_decisions = getattr(self, "carry_decisions", []) + [dict(kept="normal", reason="torque refused the low carry", why=str(e)[:160], ticks_before_refusal=int(round(ran / self.srv.dt)))]
                global CARRY_CORRIDOR
                CARRY_CORRIDOR = False
                try:
                    plan, g_hold, qs_full, qs, path, col = self._carry_plan(target_xy)
                finally:
                    CARRY_CORRIDOR = True
                self.carry_kept_low = False
                self._go(path + col)
        qs = qs_full                         # the retreat climbs the whole column
        self.srv.wait(0.05)
        self._seat(name, plan, target_xy, qs)
        e_pre = float(np.linalg.norm(w.pos(name)[:2] - np.asarray(target_xy)[:2]) * 1000)          # diagnostics: in the jaws, before the release
        xy_pre = w.pos(name)[:2].copy()
        self.log(f"place {name}: piece {np.round(w.pos(name) * 1000, 1)} mm, TCP {np.round(self.srv.d.site_xpos[self.rb['site']] * 1000, 1)} mm, grip q {self.srv.q()[5]:.3f}, target {np.round(np.asarray(target_xy) * 1000, 1)}")
        z_pre, tilt_pre = float(w.pos(name)[2] - w.L.board_top) * 1000, float(w.tilt_deg(name))      # diagnostics: height of the piece above the board and its tilt in the jaws, before the release
        g_rel = max(plan["g_open"], self.g_for_gap(self.gap_of(plan["g_open"]) + self.release_extra)) if self.release_extra > 0 else plan["g_open"]      # knights: open wider, the asymmetric head wedged in the jaws and was lifted away with the retreat (ply 46)
        if g_rel > plan["g_open"] and self._open_clear(name, g_rel) < MIN_CLEAR:           # the wider release opening would meet a neighbour: open only as far as the planned (checked) g_open
            self.log(f"release: {name}: the wider opening ({self._open_clear(name, g_rel) * 1000:.1f} mm to a neighbour) is refused, opening to the planned gap only")
            g_rel = plan["g_open"]
        _rd = self._retreat_diag(name) if os.environ.get("IK_RELEASE_DIAG") else None
        if _rd is not None:
            self.log(f"RELEASE_DIAG start {name} (in the jaws, error {e_pre:.1f} mm)")
            self.srv.hooks.append(_rd)
        q_unloaded = self._unload_before_release(name, plan)
        _tcp0 = self.srv.d.site_xpos[self.rb["site"]].copy()          # diagnostics: how far the pad/TCP moves while the jaw opens (arm relaxing after the squeeze)
        _tcpmax = [np.zeros(3)]

        def _tcp_hook(srv, _t0=_tcp0, _m=_tcpmax):
            d_ = srv.d.site_xpos[self.rb["site"]] - _t0
            if np.linalg.norm(d_) > np.linalg.norm(_m[0]):
                _m[0] = d_.copy()
        self.srv.hooks.append(_tcp_hook)
        _post = []                                         # #111/#109: the piece's motion in the 40 control ticks (0.8 s) after the opening starts: displacement from the in-jaw position, height above the board, tilt
        def _post_hook(srv, _n=name, _xy=xy_pre, _post=_post):
            if len(_post) < 40:
                _post.append((float(np.linalg.norm(w.pos(_n)[:2] - _xy) * 1000), float(w.pos(_n)[2] - w.L.board_top) * 1000, float(w.tilt_deg(_n))))
        self.srv.hooks.append(_post_hook)
        self._open(g_rel, rate=RELEASE_RATE)
        self.srv.wait(0.4)
        self.srv.hooks.remove(_post_hook)
        self.srv.hooks.remove(_tcp_hook)
        _jv = np.array([np.cos(plan["yaw"]), np.sin(plan["yaw"])])
        _tcp_open = (round(float(_tcpmax[0][:2] @ _jv) * 1000, 2), round(float(_tcpmax[0][2]) * 1000, 2))      # (along the jaw axis, vertical) mm
        if _rd is not None:
            self.srv.hooks.remove(_rd)                 # let the released piece settle (0.3 s, see release_diag) BEFORE the release is recorded: the drag baseline is the settled pose
        zb_ = w.L.top_at(target_xy)
        # the open moving jaw still touches the released piece (g_open is only just wider than it): the retreat would drag it up and over (h6 pawn, ply 16).
        # Open further, step by step, until the jaw is clear of it (or fully open).
        for _ in range(8):
            if not self._robot_touches(name) or self.srv.q_cmd[5] >= float(self._ga.max()) - 1e-3:
                break
            g_next = min(float(self._ga.max()), float(self.srv.q_cmd[5]) + 0.08)
            if self._open_clear(name, g_next) < MIN_CLEAR:
                raise Fail("release", f"{name} still touches the open jaw and a wider opening would meet a neighbour ({self._open_clear(name, g_next) * 1000:.1f} mm)")
            self._open(g_next, rate=RELEASE_RATE)
            self.srv.wait(0.15)
            self.log(f"release: {name} still touches the open jaw {self._robot_touches(name)}: opened to {self.srv.q_cmd[5]:.3f}")
        if w.pos(name)[2] > zb_ + 0.006:                 # still hanging in the jaws (a wedged knight head): open fully, then wiggle the wrist roll
            self.log(f"release: {name} still {1000*(w.pos(name)[2]-zb_):.0f} mm above the board after opening: opening fully and wiggling")
            if self.log_ik:
                gs_ = set(int(g) for g in self.cl.piece_g[name])
                cs_ = []
                for i_ in range(w.d.ncon):
                    c_ = w.d.contact[i_]
                    if int(c_.geom1) in gs_ or int(c_.geom2) in gs_:
                        cs_.append((w.m.geom(int(c_.geom1)).name or w.m.body(w.m.geom_bodyid[int(c_.geom1)]).name, w.m.geom(int(c_.geom2)).name or w.m.body(w.m.geom_bodyid[int(c_.geom2)]).name, round(float(c_.dist) * 1000, 1)))
                self.log(f"   knight pos {np.round(w.pos(name), 4)} tilt {w.tilt_deg(name):.0f} target {np.round(target_xy, 4)} yaw {np.degrees(plan['yaw']):.0f} tilt_plan {plan['tilt']}; contacts {cs_[:8]}")
            if self._open_clear(name, float(self._ga.max())) < MIN_CLEAR:
                raise Fail("release", f"{name} stuck in the gripper and opening fully would meet a neighbour ({self._open_clear(name, float(self._ga.max())) * 1000:.1f} mm)")
            self._open(float(self._ga.max()))
            self.srv.wait(0.3)
            for dr in (0.12, -0.24, 0.12):
                if w.pos(name)[2] <= zb_ + 0.006:
                    break
                qq = self.srv.q_cmd.copy()
                qq[4] += dr
                for _ in range(int(0.25 / self.srv.dt)):
                    self.srv.tick(qq)
        why = release_outcome(float(w.pos(name)[2] - zb_), float(w.tilt_deg(name)), bool(self._robot_touches(name)))
        if why != "ok":
            raise Fail("release", {"toppled": f"{name} toppled onto the board (tilt {w.tilt_deg(name):.0f} deg): it was lost from the grasp before or during the release",
                                   "held": f"{name} stuck in the gripper",
                                   "lost": f"{name} is {1000 * (w.pos(name)[2] - zb_):.0f} mm above the board, upright, and not in the jaws"}[why])
        g_ret = max(g_rel, float(self.srv.q_cmd[5]))
        if self.spec(name)[0] != "knight":                   # the knight release is handled above (wedged head); no step-off there
            qs = self._step_off(name, plan, target_xy, qs, g_ret)
            qs = self._retreat_shift(name, plan, target_xy, qs, g_ret)
        self.place_log.append(dict(piece=name, err_in_jaws_mm=round(e_pre, 1), height_mm=round(z_pre, 2), tilt_in_jaws=round(tilt_pre, 1), tcp_move_open_mm=_tcp_open, open_shift_mm=(round(float((w.pos(name)[:2] - xy_pre) @ np.array([np.cos(plan['yaw']), np.sin(plan['yaw'])]) * 1000), 1), round(float((w.pos(name)[:2] - xy_pre) @ np.array([-np.sin(plan['yaw']), np.cos(plan['yaw'])]) * 1000), 1)), err_released_mm=round(float(np.linalg.norm(w.pos(name)[:2] - np.asarray(target_xy)[:2]) * 1000), 1),
                                   tilt=plan["tilt"], yaw_deg=round(float(np.degrees(plan["yaw"])), 0),
                                   post_mm=[round(p_[0], 2) for p_ in _post[::5]], post_z_mm=[round(p_[1], 2) for p_ in _post[::5]], post_tilt=[round(p_[2], 1) for p_ in _post[::5]]))
        self.tilt_used.append(abs(plan["tilt"]))
        self._kind = "retreat"
        self._emit("release", name, (f"tray:{where[1]}:{where[2]}" if where and where[0] == "tray" else (where[1] if where else self.w.L.square_of_xy(target_xy))))
        self._ev("released")
        w.where[name] = where or ("sq", w.L.square_of_xy(target_xy))
        if getattr(w, "perceived", None) is not None:                  # the planner knows where it just set the piece down (the target, +- the placement error); a tray piece is no longer on the board
            if (where or ("sq",))[0] == "tray":
                w.perceived.pop(name, None)
            else:
                w.perceived[name] = (float(target_xy[0]), float(target_xy[1]), PLACE_SIGMA_M)
        if getattr(self, '_grasp_hook', None) in self.srv.hooks:
            self.srv.hooks.remove(self._grasp_hook)
        self.held = None
        self._placed = name
        # retreat straight up; DEFERRED so it blends into the next transport (the next primitive flushes)
        # the retreat keeps the jaw as wide as it is NOW: the touch loop above may have opened it beyond g_rel, and a retreat row at g_rel would close it
        # again onto the piece (king ply 37: grip 0.335 -> 0.153 in 0.2 s, the jaw tilted the king to 10 deg and slid it 5-6 mm)
        rp = self.with_g(qs[::-1], g_ret)
        if q_unloaded is not None:          # the command was raised before the opening: the retreat starts from THERE, not from the planned put-down pose below it (the first waypoints would dip the TCP by the raise)
            z_r = float(self.kin.fk(q_unloaded[:5])[0][2])
            rp = [np.append(q_unloaded[:5], g_ret)] + [q for q in rp if float(self.kin.fk(np.asarray(q, float)[:5])[0][2]) > z_r + 1e-4]
        self._go(rp, defer=True)
        self.min_clear = MIN_CLEAR
        return plan

    RECOVER_MAX = 2          # attempts to find and re-grasp a piece lost in transit

    def _recover_lost(self, name, exc):
        """A piece slipped out of the jaws in transit (PIECE_LOST). Open the jaws, look where it fell (the pick's own wrist look refines the position, searching a few cm around the TCP at the loss) and
        re-grasp it from its measured pose. When it cannot be found or reached after RECOVER_MAX attempts, report it with Fail('lost') and leave things consistent: nothing held, jaws open, the piece
        wherever it is (the arbiter sees where it really stands; FIDE: an announced adjust within the robot's own move)."""
        guess = exc.xy if exc.xy is not None else np.asarray(self.w.pos(name)[:2], float)
        last = None
        for attempt in range(1, self.RECOVER_MAX + 1):
            self.log(f"PIECE_LOST correction {attempt}/{self.RECOVER_MAX}: {name} fell near ({guess[0] * 1000:.0f}, {guess[1] * 1000:.0f}) mm; opening the jaws, looking and re-grasping")
            self.held = None
            self.rel = None
            try:
                self.flush()
                self._open(self.grasp_plan["g_open"])
                self._pick_once(name, guess)
                self.log(f"PIECE_LOST correction {attempt}: {name} re-grasped")
                return None
            except PieceLost as e2:
                last = e2
                guess = e2.xy if e2.xy is not None else guess
            except Fail as f:
                last = f
                break
        self.held = None
        self._pq, self._pc = [], []
        self.log(f"PIECE_LOST correction failed for {name}: {last}")
        raise Fail("lost", f"{name} was lost in transit and could not be re-grasped ({last}); it was left where it fell, nothing is held")

    def _open_clear(self, name, g):
        """Clearance (m) of the gripper AT THE CURRENT POSE with the jaw opened to `g`, against everything but the piece being released: the opening widths the release adds beyond the planned
        g_open (castling rook, knight, 'open further until clear of the piece') were not checked, and the opened jaw went into a neighbour (game 1 O-O: -0.26 mm into the g7 bishop)."""
        return self.cl.min_dist(np.append(np.asarray(self.srv.q_cmd, float)[:5], g), None, None, (name,))

    def _open(self, g_open, rate=1.5):
        self.flush()
        srv = self.srv
        q = srv.q_cmd.copy()
        while q[5] < g_open:
            q[5] = min(g_open, q[5] + rate * srv.dt)
            srv.tick(q)


def _put_down(self):
    """A grasp succeeded but the following place failed (a re-centring that cannot be completed): put the piece straight back where it was picked,
    retracing the grasp column in reverse (it is the one descent known to be collision-free), open and retreat. Never leave a piece in the jaws."""
    name = self.held
    qs = self.grasp_plan["qs"]
    g_hold, g_open = self.grasp_plan["g_hold"], self.grasp_plan["g_open"]
    top = np.append(np.asarray(qs[0], float)[:5], g_hold)
    pts = self._joint_path(self.q_now(), top, n_per_rad=30)
    if self.check(pts, name, self.rel) < self.min_clear:
        raise Fail("put_down", "no clear path back to the pick column")
    self._go(pts + self.with_g(qs, g_hold))
    self.srv.wait(0.05)
    self._open(g_open)
    self.srv.wait(0.1)
    self._emit("release", name, self.w.L.square_of_xy(self.w.pos(name)[:2]), "put back after a failed re-centring")
    self.w.where[name] = ("sq", self.w.L.square_of_xy(self.w.pos(name)[:2]))
    self.held, self.rel = None, None
    self._go(self.with_g(qs[::-1], g_open), defer=True)


Skills.put_down = _put_down


