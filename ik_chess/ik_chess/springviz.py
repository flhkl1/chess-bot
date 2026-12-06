"""Shoulder gravity spring of the long arm, drawn as a real helical extension spring with end hooks (issue #101).

The physics lives in `scene._add_spring` (a spatial tendon between the sites `spring_base` on `shoulder` and `spring_arm` on
`upper_arm`); MuJoCo draws a tendon as a thin straight tube, or a floating arc when it is slack, which looks like nothing. Here:
  * the tendon is hidden (`HIDE_GROUP`), the printed post (on `shoulder`) and ear + pin (on `upper_arm`) of the print kit
    (hardware/so101_extended_print/stl/springs/world/) are added as visual meshes (`add_print_features`);
  * `draw(scn, model, data)` appends a helix of capsules (wire, hook loops around the two pins) to an mjvScene after
    `update_scene`, from the live anchor positions, so it stretches with the shoulder lift every frame. Slack (< free length, the arm
    is leaning back) the coils stay close-wound and the spring sags as an arc, as a real one does.
Rendering only: nothing here touches contacts or forces."""
from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np

KIT = Path(__file__).resolve().parents[2] / "hardware" / "so101_extended_print" / "stl" / "springs" / "world"
FEATURES = (("shoulder", "base_anchor_features_world.stl"), ("upper_arm", "arm_hook_posts_world.stl"))   # body, mesh in the arm-XML world frame (mm)
HIDE_GROUP = 4                       # tendon group that the default visualisation options do not draw
WIRE_D = 0.0012                      # m: wire diameter of the Amazon 12 mm OD stainless spring (print kit README, "Choosing and testing")
OD = 0.012                           # m: coil outer diameter
L0 = 0.070                           # m: hook-to-hook free length
HOOK_R = 0.0054                      # m: centreline radius of the end loop: hook ID ~8.5 mm + wire 1.2 mm (CREEYA 1.2 x 12 x 70, print kit README), round the 6.49 mm-across-corners octagon pin
SEGS = 14                            # capsules per coil turn
LOOP_SEGS = 28
STEEL = dict(rgba=(0.80, 0.82, 0.85, 1.0), specular=0.9, shininess=0.95, reflectance=0.12)


def add_print_features(spec, model, data):
    """Add the print kit's spring post / ear + pin to `spec` (the arm spec) as visual-only meshes in the bodies' local frames.
    `model`, `data`: the arm compiled and forwarded at q = 0 (the kit's meshes are in that arm-XML world frame, mm)."""
    for body, fn in FEATURES:
        f = KIT / fn
        if not f.exists():
            continue
        name = "springkit_" + f.stem
        spec.add_mesh(name=name, file=str(f), scale=[0.001, 0.001, 0.001])
        bid = model.body(body).id
        R = data.xmat[bid].reshape(3, 3).T
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, R.flatten())
        b = next(bb for bb in spec.bodies if bb.name == body)
        b.add_geom(name=name + "_vis", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name, pos=list(-R @ data.xpos[bid]), quat=list(q),
                   contype=0, conaffinity=0, group=2, rgba=[1, 0.82, 0.12, 1], density=0)


def spring_robots(model):
    """Robot prefixes ('r0_', ...) that carry a spring."""
    return [model.site(i).name[:-len("spring_base")] for i in range(model.nsite) if model.site(i).name.endswith("spring_base")]


def _arc_solve(c, s):
    """Half-angle theta of a circular arc of length s and chord c <= s (sin(theta)/theta = c/s)."""
    r = min(c / s, 1.0)
    if r > 1 - 1e-9:
        return 0.0
    lo, hi = 1e-6, np.pi * 0.98
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if np.sin(mid) / mid > r:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def centreline(A, B, n, hook_r=HOOK_R, s_body=None):
    """Spring geometry between the two pin centres A, B (world), pin axis n (unit): returns (body_pts (m,3) the coil centreline from
    the start of the first turn to the end of the last, tangents (m,3), loop join points (Pa, Pb), unit sag direction)."""
    s_body = L0 - 2 * hook_r if s_body is None else s_body
    t0 = (B - A) / np.linalg.norm(B - A)
    p = np.cross(n, t0)                                    # in-plane perpendicular to the chord
    if p @ np.array([0, 0, -1.0]) < 0:
        p = -p                                             # sag downward
    th = 0.0
    for _ in range(6):                                     # the join points depend on the end tangents, which depend on the sag
        ta = np.cos(th) * t0 + np.sin(th) * p              # start tangent leans toward the bulge
        tb = np.cos(th) * t0 - np.sin(th) * p
        Pa, Pb = A + hook_r * ta, B - hook_r * tb
        ch = np.linalg.norm(Pb - Pa)
        th = _arc_solve(ch, s_body) if ch < s_body else 0.0
    ta = np.cos(th) * t0 + np.sin(th) * p
    tb = np.cos(th) * t0 - np.sin(th) * p
    Pa, Pb = A + hook_r * ta, B - hook_r * tb
    ch = np.linalg.norm(Pb - Pa)
    tc = (Pb - Pa) / ch
    pc = np.cross(n, tc)
    if pc @ np.array([0, 0, -1.0]) < 0:
        pc = -pc
    return Pa, Pb, tc, pc, th, max(ch, 1e-6), s_body


def polyline(A, B, n, turns=None, hook_r=HOOK_R):
    """The whole spring as a list of 3-D points (loop A, coil, loop B), plus the wire's per-point type (0 loop, 1 coil)."""
    Pa, Pb, tc, pc, th, ch, s_body = centreline(A, B, n, hook_r)
    if turns is None:
        turns = round((L0 - 2 * hook_r) / WIRE_D)
    m = turns * SEGS + 1
    u = np.linspace(0.0, 1.0, m)
    if th > 1e-4:                                          # circular arc of length s_body through Pa, Pb
        R = s_body / (2 * th)
        ang = (u - 0.5) * 2 * th                           # from -th to +th about the arc centre
        mid = 0.5 * (Pa + Pb)
        # the arc bulges toward pc: position along chord = R sin(ang), height above the chord = R (cos(ang) - cos(th))
        C = mid + (R * np.sin(ang))[:, None] * tc + (R * (np.cos(ang) - np.cos(th)))[:, None] * pc
        T = np.cos(ang)[:, None] * tc - np.sin(ang)[:, None] * pc
        T /= np.linalg.norm(T, axis=1, keepdims=True)
    else:
        C = Pa + u[:, None] * (Pb - Pa)
        T = np.tile(tc, (m, 1))
    V = np.cross(n, T)                                     # in-plane radial direction
    phi = 2 * np.pi * turns * u
    ramp = np.clip(np.minimum(u * turns, (1 - u) * turns) / 0.75, 0, 1)    # the wire funnels from the loop to the coil radius
    ramp = ramp * ramp * (3 - 2 * ramp)
    rad = 0.5 * (OD - WIRE_D) * ramp
    pts = C + rad[:, None] * (np.cos(phi)[:, None] * n + np.sin(phi)[:, None] * V)
    # end loops: circles about the pin centre in the plane normal to the pin axis, from the pin's far side round to the join point
    def loop(Pc, P_join):
        e1 = (P_join - Pc) / np.linalg.norm(P_join - Pc)
        e2 = np.cross(n, e1)
        a = np.linspace(0, 2 * np.pi, LOOP_SEGS + 1)
        return Pc + hook_r * (np.cos(a)[:, None] * e1 + np.sin(a)[:, None] * e2)
    la = loop(A, Pa)[::-1]                                 # ends at Pa
    lb = loop(B, Pb)                                       # starts at Pb
    return np.concatenate([la, pts[1:-1], lb])


def draw(scn, model, data, prefixes=None, wire_r=0.5 * WIRE_D * 1.15):
    """Append the springs to `scn` (an mjvScene, after update_scene). Returns the number of geoms added."""
    prefixes = spring_robots(model) if prefixes is None else prefixes
    eye = np.eye(3).flatten()
    n0 = scn.ngeom
    for pf in prefixes:
        A = data.site_xpos[model.site(pf + "spring_base").id].copy()
        B = data.site_xpos[model.site(pf + "spring_arm").id].copy()
        n = data.xaxis[model.joint(pf + "shoulder_lift").id].copy()
        n /= np.linalg.norm(n)
        pts = polyline(A, B, n)
        if scn.ngeom + len(pts) >= scn.maxgeom:
            break
        for p0, p1 in zip(pts[:-1], pts[1:]):
            g = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), eye, np.array(STEEL["rgba"], np.float32))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, wire_r, p0, p1)
            g.specular, g.shininess, g.reflectance = STEEL["specular"], STEEL["shininess"], STEEL["reflectance"]
            scn.ngeom += 1
    return scn.ngeom - n0
