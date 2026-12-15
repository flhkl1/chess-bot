"""Icons for the extra tools + the 3.1 close-up of the fork end meeting motor 2's horns with the 4 + 4 screw spots.  python fix_job.py <outdir>"""
import json, sys, pathlib, math, numpy as np, trimesh
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J, hw
out = pathlib.Path(sys.argv[1]); mm = hw.mm; Z = np.array([0, 0, 1.0]); X = np.array([1.0, 0, 0]); S = J.scene()
def box(c, size, col): M = np.eye(4); M[:3, 3] = c; return dict(prim="box", M=M.tolist(), size=list(size), col=col)
F = []
def thumb(k, objs, ortho, tgt=(0, 0, 0), az=-40, el=28): F.append(dict(out=str(out/f"th_{k}.png"), res=[360, 360], cam=dict(target=list(tgt), az=az, el=el, ortho=ortho, dist=1.5), objs=objs))
st = (0.55, 0.60, 0.66)
thumb("hexkey", [hw.solid_cyl(np.array([0, 0, 0]), np.array([0, 0, 0.06]), 0.0015, st), hw.solid_cyl(np.array([0, 0, 0]), np.array([0.025, 0, 0]), 0.0015, st)], 0.1, tgt=(0.01, 0, 0.03))
thumb("spanner", [box((0, 0, 0), (0.1, 0.014, 0.004), st), hw.ring_part(np.array([0.05, 0, -0.002]), Z, 0.011, 0.0042, 0.004, st, hexa=True)], 0.14, tgt=(0.02, 0, 0))
thumb("hacksaw", [box((0, 0, 0.0), (0.12, 0.003, 0.003), st), box((-0.06, 0, -0.03), (0.003, 0.003, 0.06), st), box((0.06, 0, -0.03), (0.003, 0.003, 0.06), st), box((0, 0, -0.06), (0.12, 0.002, 0.006), (0.7, 0.7, 0.75)), box((-0.072, 0, -0.03), (0.018, 0.012, 0.012), (0.9, 0.35, 0.1))], 0.2, tgt=(0, 0, -0.03))
thumb("file", [box((0, 0, 0), (0.1, 0.012, 0.003), (0.45, 0.47, 0.5)), hw.solid_cyl(np.array([-0.05, 0, 0]), np.array([-0.085, 0, 0]), 0.006, (0.9, 0.35, 0.1))], 0.16, tgt=(-0.015, 0, 0))
thumb("marker", [hw.solid_cyl(np.array([0, 0, 0]), np.array([0, 0, 0.1]), 0.006, (0.15, 0.15, 0.2)), hw.solid_cyl(np.array([0, 0, 0.1]), np.array([0, 0, 0.115]), 0.0045, (0.9, 0.2, 0.2))], 0.15, tgt=(0, 0, 0.055))
thumb("tape", [hw.ring_part(np.array([0, 0, 0]), Z, 0.025, 0.0095, 0.019, (0.93, 0.88, 0.7))], 0.09, tgt=(0, 0, 0.01))
# --- fork-end close-up for 3.1
p = next(q for q in S["parts"] if q["id"] == "upper_arm"); m = trimesh.load(p["stl"], force="mesh"); M = np.array(S["poses"]["zero"]["upper_arm"])
v = (m.vertices*p["scale"]*1000)@M[:3, :3].T+M[:3, 3]*1000
ax = np.array(S["joint_axes"]["shoulder_lift"]["axis"]); c = np.array(S["joint_axes"]["shoulder_lift"]["pos"])*1000
r = v-c; a = r@ax; rad = np.linalg.norm(r-np.outer(a, ax), axis=1)
u = np.cross(ax, [0, 0, 1.0]); u /= np.linalg.norm(u); w = np.cross(ax, u)
sel = (abs(a+13.54) < 0.15)&(rad < 14)&(rad > 4.5); ang = np.degrees(np.arctan2((r[sel]@w), (r[sel]@u)))
# hole pattern: the four screw holes sit at 90 degree spacing; take the phase from the vertices of the small hole loops
ph = np.degrees(np.angle(np.mean(np.exp(1j*np.radians(ang*4)))))/4
faceA, faceB = -13.54, float(a[rad < 16].max())
marks = []
for plane in (faceA, faceB):
    for k in range(4):
        t = np.radians(ph+90*k); pos = c+ax*plane+(u*np.cos(t)+w*np.sin(t))*7.0; marks.append(pos/1000)
objs = J.objs(S, "zero", only={"motor2", "upper_arm", "bracket", "motor_holder_base"})
for pos in marks:
    sgn = 1 if (pos*1000-c)@ax > 20 else -1
    objs.append(hw.solid_cyl(pos+ax*0.0004*sgn, pos+ax*0.0034*sgn, 0.0022, (0.1, 0.4, 0.95)))
for nm, plane, sg in (("A", faceA, -1), ("B", faceB, 1)):
    dv = ax*sg+u*0.18+np.array([0, 0, 0.12]); dv /= np.linalg.norm(dv); az_, el_ = math.degrees(math.atan2(dv[1], dv[0])), math.degrees(math.asin(dv[2]))
    cen = c/1000+ax*plane/1000; cam = J.cam(cen, az_, el_, 0.06)
    F.append(dict(out=str(out/f"inset_3_1{nm}.png"), res=[800, 800], cam=cam, objs=objs))
json.dump(dict(res=[1000, 1000], transparent=True, frames=F), open(out/"fix_job.json", "w")); json.dump(dict(marks=[list(map(float, x)) for x in marks], phase_deg=float(ph), faces=[faceA, faceB]), open(out/"inset_3_1.json", "w")); print("phase", ph, faceB)
