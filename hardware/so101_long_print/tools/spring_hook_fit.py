"""Hook fit, pin strength and print-bed check for the printed spring anchors (issue #104).  Run: python tools/spring_hook_fit.py
Reads the generated STLs (stl/springs, stl/long_arm, stl/split), measures the pin from the mesh, and prints the numbers quoted in README.md.
Needs trimesh numpy shapely (the kit venv)."""
import json, pathlib, sys
import numpy as np, trimesh
from shapely.geometry import Polygon
from shapely import affinity
ROOT = pathlib.Path(__file__).resolve().parents[1]
F = json.load(open(ROOT / "tools/spring_frames.json")); AXIS = np.array(F["lift_axis_world_mm"])
HOOKS = {"base post (shoulder)": ("stl/springs/world/base_anchor_features_world.stl", np.array([AXIS[0] - 110.0, AXIS[1], AXIS[2] + 40.0])),
         "arm ear": ("stl/springs/world/arm_hook_posts_world.stl", np.array([AXIS[0] - 25.0, AXIS[1], AXIS[2] + 58.0]))}

# ---- the spring: CREEYA 22 pcs kit, the 1.2 x 12 x 70 mm size (https://www.amazon.com/dp/B0D1N3DKYJ) -------------------------------------
WIRE, OD, L_OVERALL = 1.2, 12.0, 70.0         # mm, as listed (overall length = outside of one hook to outside of the other)
HOOK_ID_MIN, HOOK_ID_NOM = 7.5, 8.5           # mm: not listed; the product photos show open C-hooks of OD about 10-11.5 mm (ID 8-9.3); the kit requires >= 7.5, MEASURE on arrival
D_MEAN = OD - WIRE
G = (69e3, 77e3)                              # N/mm^2: 304 stainless wire 69-77 GPa
BODY = L_OVERALL - 2 * 9.0                    # coil body length (hooks ~9 mm each end, from the photos)
N_A = BODY / WIRE
K = [g * WIRE ** 4 / (8 * D_MEAN ** 3 * N_A) for g in G]
print(f"spring {WIRE} x {OD} x {L_OVERALL} mm: coils about {N_A:.0f}, rate k = G d^4 / (8 D^3 N) = {K[0]:.2f}-{K[1]:.2f} N/mm (G 69-77 GPa; spec 0.30)")

# ---- pin geometry from the meshes ---------------------------------------------------------------------------------------------------
rows = {}
for name, (fn, hook) in HOOKS.items():
    m = trimesh.load(ROOT / fn, force="mesh")
    sec = m.section(plane_origin=[hook[0], hook[1], hook[2]], plane_normal=[0, 1, 0])   # pin cross-section in the spring plane (y = -18.3)
    p2, T = sec.to_2D()
    polys = [Polygon(e) for e in p2.discrete if len(e) > 3]
    pin = min(polys, key=lambda q: q.centroid.distance(__import__("shapely.geometry", fromlist=["Point"]).Point(*(np.linalg.inv(T) @ np.append(hook, 1))[:2])))
    cen = pin.centroid; ca = np.array(pin.exterior.coords) - [cen.x, cen.y]; r = np.linalg.norm(ca, axis=1)
    mrr = pin.minimum_rotated_rectangle; xs = np.array(mrr.exterior.coords)
    af = min(np.linalg.norm(xs[1] - xs[0]), np.linalg.norm(xs[2] - xs[1]))
    I = pin.area  # placeholder to keep names short
    # second moment of area about a centroidal axis, averaged over directions (octagon: nearly isotropic)
    Is = []
    for a in np.linspace(0, 180, 19):
        q = affinity.rotate(pin, a, origin=(cen.x, cen.y)); xy = np.array(q.exterior.coords)
        from shapely.geometry import box as sbox
        # I_x = integral y^2 dA via polygon formula
        x, y = xy[:-1, 0] - cen.x, xy[:-1, 1] - cen.y; x1, y1 = np.roll(x, -1), np.roll(y, -1); cr = x * y1 - x1 * y
        Is.append(abs(np.sum((x * x + x * x1 + x1 * x1) * cr) / 12.0))   # I_y
    I_min, cmax = min(Is), r.max()
    # y-extent of the features: collar / hook zone / flange from the section of the mesh along the pin axis
    ys = np.linspace(-30, -5, 251); ext = []
    for y in ys:
        s2 = m.section(plane_origin=[hook[0], y, hook[2]], plane_normal=[0, 1, 0])
        if s2 is None: ext.append(0.0); continue
        P, T2 = s2.to_2D(); pl = [Polygon(e) for e in P.discrete if len(e) > 3]
        c0 = (np.linalg.inv(T2) @ np.append(hook, 1))[:2]
        near = [q for q in pl if q.distance(__import__("shapely.geometry", fromlist=["Point"]).Point(*c0)) < 1.0]
        ext.append(max((np.hypot(*(np.array(q.exterior.coords) - c0).T).max() for q in near if q.area < 400), default=0.0))   # skip the ear / strut body
    ext = np.array(ext); rr = {}
    zone = ys[(ext > 0.5) & (ext < cmax + 0.2)]
    rows[name] = dict(af=af, corner=2 * cmax, area=pin.area, I=I_min, zone=(zone.min(), zone.max()) if len(zone) else None,
                      flange_r=ext[ys < -20.5].max() if (ys < -20.5).any() else 0, collar_r=ext[(ys > -16) & (ys < -12)].max())
    print(f"{name}: pin across-flats {af:.2f} mm, across-corners {2*cmax:.2f} mm, I_min {I_min:.1f} mm^4 (circle D6: {np.pi*6**4/64:.1f}), "
          f"hook gap y {rows[name]['zone'][0]:.1f}..{rows[name]['zone'][1]:.1f} mm, collar across-corners {2*rows[name]['collar_r']:.1f}, flange across-corners {2*rows[name]['flange_r']:.1f}")

# ---- hook fit ------------------------------------------------------------------------------------------------------------------------------
pin_c = min(r["corner"] for r in rows.values()), max(r["corner"] for r in rows.values())
print(f"\nhook fit: pin across-corners {pin_c[1]:.2f} mm; hook ID {HOOK_ID_NOM} mm nominal -> radial clearance {(HOOK_ID_NOM-pin_c[1])/2:.2f} mm; at the {HOOK_ID_MIN} mm minimum {(HOOK_ID_MIN-pin_c[1])/2:.2f} mm "
      f"(old 12 mm diamond: {(HOOK_ID_NOM-12)/2:.2f} mm = did not fit)")
assert (HOOK_ID_MIN - pin_c[1]) / 2 >= 0.4, "hook-fit tolerance violated"

# ---- strength (hand calculation, cantilever pin on its collar) ---------------------------------------------------------------------------
Kt = 2.0                                       # sharp inside corner at the collar of a printed pin (conservative)
SIG = dict(along=45.0, across=20.0, across_creep=8.0)   # MPa: PLA yield along the layers; across layers (pin printed standing up, lift axis up); across, derated for sustained load
I, c = rows["arm ear"]["I"], rows["arm ear"]["corner"] / 2
print("\npin stress sigma = Kt * F * lever * c / I  (Kt = 2):")
for tag, Fn, lever in (("5 N, arm vertical (sustained)", 5.0, 2.3), ("10.5 N, PARKED at the rest pose q=[-110,14,87,-83] (permanent, #136)", 10.5, 2.3), ("working max 26 N, hook mid-gap", 26.0, 2.3), ("31.7 N at the lift stops, hook mid-gap", 31.7, 2.3),
                       ("spring cap 40 N, hook jammed on the flange", 40.0, 2.8), ("measured-rate worst case 37 N, hook jammed", 37.0, 2.8)):
    s = Kt * Fn * lever * c / I
    print(f"  {tag}: {s:.1f} MPa  SF {SIG['along']/s:.1f} (along layers 45)  {SIG['across']/s:.1f} (across layers 20)  {SIG['across_creep']/s:.1f} (across, sustained 8)")

# ---- print-bed fit (convex hull of the footprint, rotated in 1 degree steps) -----------------------------------------------------------------
BEDS = {"X1C 256x256": (256, 256), "MK3S+ 250x210": (250, 210)}
def fits(path, bed):
    m = trimesh.load(path, force="mesh"); hull = Polygon(m.convex_hull.vertices[:, :2]).convex_hull
    best = None
    for a in range(0, 180):
        b = affinity.rotate(hull, a, origin="centroid").bounds; w, h = b[2] - b[0], b[3] - b[1]
        if w <= bed[0] and h <= bed[1]: return True, (w, h, a)
        if best is None or w * h < best[0]: best = (w * h, w, h)
    return False, best[1:]
print("\nprint-bed fit of the changed parts (as printed, the STL frame is the bed):")
parts = ["stl/springs/Rotation_Pitch_SO101_springpost.stl", "stl/long_arm/Upper_arm_SO101_plus140_spring.stl",
         "stl/split/Upper_arm_SO101_plus140_spring_split_A.stl", "stl/split/Upper_arm_SO101_plus140_spring_split_B.stl"]
ok = True
for p in parts:
    out = []
    for bn, bed in BEDS.items():
        f, d = fits(ROOT / p, bed); out.append(f"{bn}: {'fits' if f else 'NO'} ({d[0]:.0f}x{d[1]:.0f})")
    print(f"  {p.split('/')[-1]}: " + "; ".join(out))
