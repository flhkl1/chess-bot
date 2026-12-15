"""Hardware primitives as raw meshes (metres) for the Blender job, plus the pin geometry of the two spring anchors.
Pin stack numbers: README section 2 / BOM 'Spring pin hardware' / ASSEMBLY step 8: DIN 9021 washer OD 15 x 1.2 (ID 5.3), ISO 7380 M5 head dia 9.5 x 2.75,
thin nut DIN 439 AF 8 x 2.7, hook plane y=-18.3, collar face y=-16, outer washer inner face y=-20.6; boss y -16..+11 (bracket) / -16..-6.5 (upper arm)."""
import numpy as np, json, pathlib
HERE = pathlib.Path(__file__).parent
STEEL = (0.56, 0.61, 0.68); WASHER = (0.74, 0.77, 0.82); NUT = (0.47, 0.52, 0.58); SPRING = (0.78, 0.80, 0.84)
def _frame(axis):
    a = np.asarray(axis, float); a /= np.linalg.norm(a); r = np.cross(a, [0, 0, 1.0]) if abs(a[2]) < .9 else np.cross(a, [1.0, 0, 0]); r /= np.linalg.norm(r); return a, r, np.cross(a, r)
def revolve(profile, p0, axis, seg=40):
    """profile = [(r, s)] along the axis (s in m from p0); closed surface of revolution."""
    a, u, v = _frame(axis); V = []; F = []; n = len(profile)
    for r, s in profile:
        for k in range(seg):
            t = 2*np.pi*k/seg; V.append(np.asarray(p0)+a*s+u*r*np.cos(t)+v*r*np.sin(t))
    for i in range(n-1):
        for k in range(seg): F.append((i*seg+k, i*seg+(k+1) % seg, (i+1)*seg+(k+1) % seg, (i+1)*seg+k))
    return V, F
def prim(V, F, col, name="hw"): return dict(prim="mesh", v=np.asarray(V).tolist(), f=[list(map(int, f)) for f in F], col=col, name=name)
def mm(x): return x/1000.0
def ring_part(p0, axis, r_out, r_in, t, col, hexa=False, seg=48):
    """washer / nut (annulus extruded t along axis from p0)."""
    a, u, v = _frame(axis); V = []; F = []
    def rad(ang): return r_out if not hexa else r_out*np.cos(np.pi/6)/np.cos(((ang+np.pi/6) % (np.pi/3))-np.pi/6)
    for z in (0, t):
        for k in range(seg):
            ang = 2*np.pi*k/seg; V.append(p0+a*z+(u*np.cos(ang)+v*np.sin(ang))*rad(ang))
        for k in range(seg):
            ang = 2*np.pi*k/seg; V.append(p0+a*z+(u*np.cos(ang)+v*np.sin(ang))*r_in)
    o0, i0, o1, i1 = 0, seg, 2*seg, 3*seg
    for k in range(seg):
        k2 = (k+1) % seg
        F += [(o0+k, o0+k2, o1+k2, o1+k), (i0+k2, i0+k, i1+k, i1+k2), (o0+k, i0+k, i0+k2, o0+k2), (o1+k2, i1+k2, i1+k, o1+k)]
    return prim(V, F, col)
def m5_button(p_under, axis_to_tip, length_mm):
    """ISO 7380 M5: head sits on the side opposite the tip.  p_under = under-head point (m); axis_to_tip points from head to tip."""
    a = np.asarray(axis_to_tip, float); a /= np.linalg.norm(a)
    prof = [(0, -2.75), (2.0, -2.70), (3.5, -2.35), (4.5, -1.5), (4.75, -0.6), (4.75, 0.0), (2.5, 0.0), (2.5, length_mm), (2.2, length_mm+0.3), (0, length_mm+0.3)]
    V, F = revolve([(mm(r), mm(s)) for r, s in prof], p_under, a, 40); return prim(V, F, STEEL, "bolt")
def hook_ring(center, axis, w_mm=2.4, id_mm=9.6, wire=1.2):
    a, u, v = _frame(axis); R = mm(id_mm/2+wire/2); r = mm(wire/2); turns = 2; n = 80; seg = 10; pts = []
    for i in range(n+1):
        t = i/n; ang = 2*np.pi*turns*t; pts.append(np.asarray(center)+a*mm(w_mm)*(t-0.5)+u*R*np.cos(ang)+v*R*np.sin(ang))
    return tube_along(pts, r, SPRING, seg)
def tube_along(pts, r, col, seg=10, name="spring"):
    pts = [np.asarray(p, float) for p in pts]; n = len(pts); V = []; F = []; ref = np.array([0, 0, 1.0])
    for i, p in enumerate(pts):
        d = pts[min(i+1, n-1)]-pts[max(i-1, 0)]; d /= np.linalg.norm(d); a = np.cross(d, ref)
        if np.linalg.norm(a) < 1e-3: a = np.cross(d, [1.0, 0, 0])
        a /= np.linalg.norm(a); b = np.cross(d, a)
        for k in range(seg): t = 2*np.pi*k/seg; V.append(p+a*r*np.cos(t)+b*r*np.sin(t))
    for i in range(n-1):
        for k in range(seg): F.append((i*seg+k, i*seg+(k+1) % seg, (i+1)*seg+(k+1) % seg, (i+1)*seg+k))
    return prim(V, F, col, name)
def spring(p0, p1, bulge_dir=None, bulge_mm=0.0, od_mm=12.0, wire=1.2, coils=43, hook_mm=7.0):
    """Extension spring from hook centre p0 to hook centre p1: 2 end hooks + coil body (spine may bow by bulge)."""
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float); L = np.linalg.norm(p1-p0); ax = (p1-p0)/L
    bd = np.zeros(3) if bulge_dir is None else np.asarray(bulge_dir, float)
    R = mm(od_mm/2-wire/2); n = coils*14; pts = []
    for i in range(n+1):
        t = i/n; spine = p0+(p1-p0)*t+bd*mm(bulge_mm)*4*t*(1-t); pts.append((spine, 2*np.pi*coils*t))
    a, u, v = _frame(ax)
    P = [s+u*R*np.cos(g)+v*R*np.sin(g) for s, g in pts]
    return tube_along(P, mm(wire/2), SPRING, 8)
def line(p0, p1, r=0.0006, col=(0.2, 0.55, 0.95)):
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float); a = (p1-p0)/np.linalg.norm(p1-p0)
    V, F = revolve([(r, 0), (r, np.linalg.norm(p1-p0))], p0, a, 10); d = prim(V, F, col); return d
def arrow(p0, p1, r=0.0016, col=(0.1, 0.4, 0.95)):
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float); L = np.linalg.norm(p1-p0); a = (p1-p0)/L; h = min(0.012, L*0.35)
    V, F = revolve([(0, 0), (r, 0), (r, L-h), (r*3, L-h), (0, L)], p0, a, 16); return prim(V, F, col, "arrow")
def solid_cyl(p0, p1, r, col, seg=40):
    p0 = np.asarray(p0, float); p1 = np.asarray(p1, float); L = np.linalg.norm(p1-p0); a = (p1-p0)/L
    V, F = revolve([(0, 0), (r, 0), (r, L), (0, L)], p0, a, seg); return prim(V, F, col)

# ---------------- the two spring anchors -------------------------------------------------------------------
Y_HOOK, Y_COLLAR = -18.3, -16.0
ANCH = {"bracket": dict(part="bracket", y_boss_in=11.0, bolt=40, hook="bracket_hook_print_mm", yd="bracket_ypin_print_dir"),
        "upper_arm": dict(part="upper_arm", y_boss_in=-6.5, bolt=25, hook="upper_arm_hook_print_mm", yd="upper_arm_ypin_print_dir")}
def anchor_frame(S, pose, which):
    """world origin (m) of the kit-frame point (x_hook, y=Y_HOOK, z_hook) of the anchor and the unit vector of kit +y (toward the arm's far side).  OUTER = -y."""
    a = ANCH[which]; M = np.array(S["poses"][pose][a["part"]]); sc = 0.001
    p = np.array(S["report"][a["hook"]]); yd = np.array(S["report"][a["yd"]]); yd /= np.linalg.norm(yd)
    return M[:3, :3]@(p*sc)+M[:3, 3], M[:3, :3]@yd
def pin_stack(S, pose, which, explode=0.0, with_spring_hook=True, hook_gap=0.0):
    """Hardware of one anchor; explode > 0 (mm) separates the stack along the pin axis (outer items outward, inner items inward)."""
    a = ANCH[which]; o, yd = anchor_frame(S, pose, which)
    P = lambda y: o+yd*mm(y-Y_HOOK)                       # point on the pin axis at kit y
    e = explode; objs = []
    # outer side (y decreasing): hook plane -18.3, outer washer -20.6..-21.8, head -21.8..-24.55
    y_w1 = -20.6-1.2-1.0*e*1.0; y_head_u = -21.8-1.8*e; L = a["bolt"]
    objs.append(m5_button(P(y_head_u), yd, L))
    # washer 1: from inner face (y_w1+1.2, closer to boss) outward to y_w1
    objs.append(ring_part(P(y_w1+1.2), -yd, mm(7.5), mm(2.65), mm(1.2), WASHER))
    # inner side: washer 2 then nut, starting at the boss inner face
    yb = a["y_boss_in"]; y_w2 = yb+1.0*e; y_nut = yb+1.2+2.0*e
    objs.append(ring_part(P(y_w2), yd, mm(7.5), mm(2.65), mm(1.2), WASHER))
    objs.append(ring_part(P(y_nut), yd, mm(4.0), mm(2.5), mm(2.7), NUT, hexa=True))
    if with_spring_hook: objs.append(hook_ring(P(Y_HOOK-0.9*e-0.0), yd))
    return objs
