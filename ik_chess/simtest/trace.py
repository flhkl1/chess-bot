"""Per-tick record of the EXACT commanded stream (what `Servo.tick` receives: the final smoothed trajectory) plus what the world looked like."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass
class StreamTrace:
    """Parallel per-tick lists; `arrays()` gives numpy views. One row per control tick (50 Hz) of any robot."""
    t: list = field(default_factory=list)
    arm: list = field(default_factory=list)            # robot index that ticked
    q_cmd: list = field(default_factory=list)          # 6 joint targets (rad), gripper last
    q: list = field(default_factory=list)              # 6 measured joints
    tcp: list = field(default_factory=list)            # measured TCP (world, m)
    held: list = field(default_factory=list)           # piece in the jaws of that arm (name or None)
    focus: list = field(default_factory=list)          # piece being grasped / placed (the one allowed to touch)
    clear: list = field(default_factory=list)          # arm/held-piece clearance to everything else (m), NaN when not sampled
    hclear: list = field(default_factory=list)         # camera/housing geoms (contype 0: invisible to MuJoCo contacts) to pieces, board, other arm links: explicit mj_geomDistance (m), NaN when not sampled
    hheld: list = field(default_factory=list)          # camera/housing geoms to the piece IN THE JAWS only (m; NaN when nothing is held or not sampled): log only, see housing_held_clearance
    pmargin_contact: list = field(default_factory=list)   # cross-check by MuJoCo's contact distances, comparison only
    pmargin_aabb: list = field(default_factory=list)   # (tick, margin_mm, piece, square) by the previous axis-aligned measure, for comparison only
    pmargin: list = field(default_factory=list)        # (tick, margin_mm, piece, square) of the WORST piece-vs-board/floor margin, sampled every `piece_every` ticks (negative: tunnelled)
    clear_who: dict = field(default_factory=dict)      # tick -> (geom1, geom2, body1, body2) of the closest pair, for samples below 2 mm
    limits: tuple = None                               # (lo, hi) of joints 0-4

    def arrays(self):
        return dict(t=np.array(self.t), arm=np.array(self.arm), q_cmd=np.array(self.q_cmd), q=np.array(self.q),
                    tcp=np.array(self.tcp), clear=np.array(self.clear), hclear=np.array(self.hclear))

    def arm_rows(self, k):
        return np.flatnonzero(np.array(self.arm) == k)

    def digest(self):
        """sha256 of the commanded stream rounded to 1e-9 rad: identical for identical runs."""
        import hashlib
        a = self.arrays()
        h = hashlib.sha256()
        h.update(np.round(a["q_cmd"], 9).tobytes())
        h.update(np.round(a["t"], 9).tobytes())
        h.update(np.asarray(a["arm"], np.int8).tobytes())
        return h.hexdigest()


HOUSING_TAGS = ("wristmount_", "wristhw_")       # the measured housing + bracket (scene.py, layout.wrist_geoms) and the official hex-nut mount + camera module (wrist_hw.py)


def housing_geoms(m, k):
    """Geom ids of robot k's wrist camera hardware (collision-free geoms included: contype 0 / group 2)."""
    import mujoco
    out = []
    for g in range(m.ngeom):
        n = m.geom(g).name or ""
        if n.startswith(f"r{k}_") and any(t in n for t in HOUSING_TAGS):
            out.append(g)
    return out


def _scratch(world):
    """A private copy of the world's MjData for the trace's measurements. The measurements call mj_kinematics / mj_collision, which refresh d.xpos, d.site_xpos and d.contact: on the LIVE data that changes
    what every hook and planner read between two ticks (they otherwise see the values of the previous step), so tracing a move could change its outcome (team27-measured e2e4: without the trace the pawn
    holds, with it the pawn pivots out of the jaws on the lift; #261). Measure on a copy."""
    import mujoco
    d2 = getattr(world, "_trace_scratch", None)
    if d2 is None:
        d2 = world._trace_scratch = mujoco.MjData(world.m)
    mujoco.mj_copyData(d2, world.m, world.d)
    return d2


def housing_clearance(world, mo, k, distmax=0.05):
    """(distance m, (housing geom, other geom)) of the closest approach of robot k's camera/housing geoms to every piece, the board/tray/table and the arm's own proximal links, by EXPLICIT
    mj_geomDistance on the live data. These geoms are added with contype 0 (the measured housing: it must not push pieces in the physics; the hex-nut mount has a visual and a group-3 collision
    mesh), so neither mj_collision nor Clearance.min_dist ever reports them. NaN when the robot has none (nothing to check); distmax when nothing is within 50 mm."""
    import mujoco
    m, d, cl = world.m, _scratch(world), mo.cl
    hs = housing_geoms(m, k)
    if not hs:
        return np.nan, None
    mujoco.mj_kinematics(m, d)
    others = [int(g) for gs in cl.piece_g.values() for g in gs] + [int(g) for g in cl.static_g] + [int(g) for g in cl.floor_g] + [int(g) for g in cl.proximal_g]
    hs_set = set(hs)
    best, who = distmax, None
    for h in hs:
        ph = d.geom_xpos[h]
        for o in others:
            if o in hs_set or np.linalg.norm(d.geom_xpos[o] - ph) > 0.25 + m.geom_rbound[o]:       # cheap prefilter on the bounding radius
                continue
            dist = mujoco.mj_geomDistance(m, d, h, o, distmax, None)
            if dist < best:
                best, who = float(dist), (m.geom(h).name, m.geom(o).name)
    return best, who


def housing_held_clearance(world, mo, k, held, distmax=0.05):
    """Distance (m) of robot k's camera/housing geoms to the piece it holds (explicit mj_geomDistance; NaN when nothing is held or the robot has no housing). The housing check above includes it
    among all pieces; this isolates the one piece that rides next to the camera through the whole carry. Log only."""
    import mujoco
    m, d, cl = world.m, _scratch(world), mo.cl
    hs = housing_geoms(m, k)
    if not hs or not held or held not in cl.piece_g:
        return np.nan
    best = distmax
    for h in hs:
        for o in cl.piece_g[held]:
            best = min(best, float(mujoco.mj_geomDistance(m, d, h, int(o), distmax, None)))
    return best


def lowest_z(world, name):
    """Lowest world z (m) of any collision geom of piece `name`: for each geom, centre z minus the extent of its local AABB along world z (rotation-aware, so tilted pieces and meshes count)."""
    m, d = world.m, world.d
    z = np.inf
    for g in np.flatnonzero(m.geom_bodyid == world.bid[name]):
        if m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0:
            continue
        R = d.geom_xmat[g].reshape(3, 3)
        c, h = m.geom_aabb[g, :3], m.geom_aabb[g, 3:]
        z = min(z, float(d.geom_xpos[g][2] + R[2] @ c - np.abs(R[2]) @ h))
    return z


def surface_geom_ids(m):
    """The geoms a piece must not sink into: the board slab, the trays and the other `surf_` solids, the board squares, and the floor plane (by name, like Clearance.surf_g / floor_g)."""
    out = {}
    for g in range(m.ngeom):
        n = m.geom(g).name or ""
        if n == "floor":
            out[g] = "floor"
        elif n == "board_slab" or n.startswith(("tray", "surf_", "sq_")):
            out[g] = "surface"
    return out


def piece_penetration(world):
    """-> {piece name: {"surface": mm, "floor": mm}} deepest penetration of each piece into the board/tray surface and into the floor plane, from MuJoCo's own contact distances (mj_collision on the current
    state; negative dist = overlap). Pieces in no such contact are absent."""
    import mujoco
    m, d = world.m, _scratch(world)
    mujoco.mj_kinematics(m, d)
    mujoco.mj_collision(m, d)
    surf = surface_geom_ids(m)
    body_name = {int(b): n for n, b in world.bid.items()}
    out = {}
    for i in range(d.ncon):
        c = d.contact[i]
        g1, g2 = int(c.geom1), int(c.geom2)
        for gp, go in ((g1, g2), (g2, g1)):
            n = body_name.get(int(m.geom_bodyid[gp]))
            if n is not None and go in surf:
                pen = max(0.0, -1000.0 * float(c.dist))
                rec = out.setdefault(n, {"surface": 0.0, "floor": 0.0})
                rec[surf[go]] = max(rec[surf[go]], pen)
    return out


def piece_margins_contact(world, surface_tol=0.001, floor_tol=0.0005):
    """CROSS-CHECK only (not the verdict): -> [(margin_mm, name, square|None)] sorted worst first, the allowed penetration (1 mm into the board surface, 0.5 mm into the floor plane) minus the penetration
    measured from MuJoCo's contact distances. Blind to a piece that is in no contact with a board/floor geom (e.g. fully through the board)."""
    L = world.L
    pens = piece_penetration(world)
    out = []
    for name in world.names:
        rec = pens.get(name, {"surface": 0.0, "floor": 0.0})
        margin = min(1000 * surface_tol - rec["surface"], 1000 * floor_tol - rec["floor"])
        sq = None
        xy = world.pos(name)[:2]
        cx, cy = L.center
        if abs(xy[0] - cx) < 4 * L.square and abs(xy[1] - cy) < 4 * L.square:
            try:
                sq = L.square_of_xy(xy)
            except Exception:
                sq = None
        out.append((round(margin, 2), name, sq))
    return sorted(out)


def true_lowest_z(world, name):
    """TRUE lowest world z (m) of the piece's collision geometry (#261): mesh vertices transformed by the geom pose (a mesh collides as its convex hull, whose lowest point is a vertex), the exact extreme
    point for a box / sphere / capsule / cylinder / ellipsoid. Unlike `lowest_z` (axis-aligned box of each geom) it does not overstate a tilted round base."""
    import mujoco
    m, d = world.m, world.d
    z = np.inf
    for g in np.flatnonzero(m.geom_bodyid == world.bid[name]):
        if m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0:
            continue
        R = d.geom_xmat[g].reshape(3, 3)
        c = float(d.geom_xpos[g][2])
        r2 = R[2]                                    # world z of a local point v: c + r2 @ v
        t = m.geom_type[g]
        sz = m.geom_size[g]
        if t == mujoco.mjtGeom.mjGEOM_MESH:
            mid = int(m.geom_dataid[g])
            a, n = int(m.mesh_vertadr[mid]), int(m.mesh_vertnum[mid])
            v = np.asarray(m.mesh_vert[a:a + n], float)
            lo = float(np.min(v @ r2)) if len(v) else 0.0
        elif t == mujoco.mjtGeom.mjGEOM_BOX:
            lo = -float(np.abs(r2) @ sz[:3])
        elif t == mujoco.mjtGeom.mjGEOM_SPHERE:
            lo = -float(sz[0])
        elif t == mujoco.mjtGeom.mjGEOM_CAPSULE:
            lo = -float(sz[1] * abs(r2[2]) + sz[0])
        elif t == mujoco.mjtGeom.mjGEOM_CYLINDER:
            lo = -float(sz[1] * abs(r2[2]) + sz[0] * np.hypot(r2[0], r2[1]))
        elif t == mujoco.mjtGeom.mjGEOM_ELLIPSOID:
            lo = -float(np.linalg.norm(r2 * sz[:3]))
        else:                                        # anything else: the conservative axis-aligned bound
            cc, h = m.geom_aabb[g, :3], m.geom_aabb[g, 3:]
            lo = float(r2 @ cc - np.abs(r2) @ h)
        z = min(z, c + lo)
    return z


def piece_margins(world, surface_tol=0.001, floor_tol=0.0005):
    """-> [(margin_mm, name, square|None)] sorted worst first. margin = the TRUE lowest point of the piece's collision geometry (`true_lowest_z`) minus its limit: the LOCAL BOARD SURFACE minus 1 mm for a piece
    standing over the board footprint (`world.local_surface_z(xy)` when the world has one; else L.board_top), and always the floor plane (z = 0) minus 0.5 mm. Negative = the piece went through the board or
    the floor, in contact or not (#261: the axis-aligned bound `piece_margins_aabb` overstates a tilted round base by up to sqrt(2) r sin(tilt); the contact distances `piece_margins_contact` do not see a
    piece that is in no contact). Same thresholds as before."""
    L = world.L
    cx, cy = L.center
    half = 4 * L.square
    out = []
    for name in world.names:
        zl = true_lowest_z(world, name)
        if not np.isfinite(zl):
            continue
        xy = world.pos(name)[:2]
        margin = zl + floor_tol
        sq = None
        if abs(xy[0] - cx) < half and abs(xy[1] - cy) < half:
            surf = world.local_surface_z(xy) if hasattr(world, "local_surface_z") else L.board_top
            margin = min(margin, zl - (surf - surface_tol))
            try:
                sq = L.square_of_xy(xy)
            except Exception:
                sq = None
        out.append((round(1000 * margin, 2), name, sq))
    return sorted(out)


def piece_margins_aabb(world, surface_tol=0.001, floor_tol=0.0005):
    """The previous measure, kept for comparison: lowest point of the piece by its axis-aligned bounding boxes minus its limit (the local board surface minus 1 mm, the floor minus 0.5 mm)."""
    L = world.L
    cx, cy = L.center
    half = 4 * L.square
    out = []
    for name in world.names:
        zl = lowest_z(world, name)
        if not np.isfinite(zl):
            continue
        xy = world.pos(name)[:2]
        margin = zl + floor_tol
        sq = None
        if abs(xy[0] - cx) < half and abs(xy[1] - cy) < half:
            surf = world.local_surface_z(xy) if hasattr(world, "local_surface_z") else L.board_top
            margin = min(margin, zl - (surf - surface_tol))
            try:
                sq = L.square_of_xy(xy)
            except Exception:
                sq = None
        out.append((round(1000 * margin, 2), name, sq))
    return sorted(out)


def attach(world, skills, clear_every=3, player=None, piece_every=5):
    """Hook every robot's tick. Clearance (a MuJoCo collision query) is sampled every `clear_every` ticks of an arm; 0 disables it."""
    tr = StreamTrace()
    cnt = [0] * world.nrob

    def hook(srv):
        k = srv.k
        mo = skills[min(k, len(skills) - 1)] if skills else None
        tr.t.append(world.clock.t)
        tr.arm.append(k)
        tr.q_cmd.append(np.array(srv.q_cmd, float))
        q = srv.q()
        tr.q.append(q)
        tr.tcp.append(world.kins[k].fk(q[:5])[0])
        held = mo.held if mo is not None else None
        tr.held.append(held)
        tr.focus.append(mo.focus if mo is not None else None)
        c = np.nan
        cnt[k] += 1
        if clear_every and mo is not None and cnt[k] % clear_every == 0:
            ig = {mo.focus} if mo.focus else set()
            if player is not None:          # the pieces this ply handles on purpose (mover, victim, castling rook, re-centred): the arm grasps them by design (Player._touch_hook's own notion)
                ig |= set(player.handled) | {x for x in (player.ctx or {}).values() if isinstance(x, str)} | {s_.focus for s_ in skills if s_.focus}
            ig = tuple(ig)
            c, who = mo.cl.min_dist(np.array(srv.q_cmd, float), held, mo.rel if held else None, ignore=ig, detail=True)
            c = float(c)
            if c < 0.002:
                tr.clear_who[len(tr.t) - 1] = (who, held, mo.focus)
        tr.clear.append(c)
        hc = np.nan
        if clear_every and mo is not None and cnt[k] % clear_every == 0:
            hc, hwho = housing_clearance(world, mo, k)
            if hc == hc and hc < 0.002:
                tr.clear_who[('housing', len(tr.t) - 1)] = hwho
        tr.hclear.append(hc)
        hh = np.nan
        if clear_every and mo is not None and held and cnt[k] % clear_every == 0:
            hh = housing_held_clearance(world, mo, k, held)
        tr.hheld.append(hh)
        if piece_every and len(tr.t) % piece_every == 0:
            worst = piece_margins(world)[0]
            tr.pmargin.append((len(tr.t) - 1, worst[0], worst[1], worst[2]))
            wa = piece_margins_aabb(world)[0]
            tr.pmargin_aabb.append((len(tr.t) - 1, wa[0], wa[1], wa[2]))
            wc = piece_margins_contact(world)[0]
            tr.pmargin_contact.append((len(tr.t) - 1, wc[0], wc[1], wc[2]))

    tr.limits = world.servos[0]._joint_limits()
    world.clock.hooks.append(hook)
    return tr
