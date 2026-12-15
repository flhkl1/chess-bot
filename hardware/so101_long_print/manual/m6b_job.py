"""Module 6 spring check pages: 7 mm drill bit through the hook; 1 kg hang test.  python m6b_job.py <outdir>"""
import json, sys, pathlib, numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import hw
out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
Y = np.array([0, 1.0, 0]); Z = np.array([0, 0, 1.0]); X = np.array([1.0, 0, 0]); mm = hw.mm
DARK = (0.22, 0.24, 0.28); WHITE = (0.95, 0.95, 0.97); YEL = (0.98, 0.86, 0.35)
def box(c, size, col, M=None):
    Mm = np.eye(4); Mm[:3, 3] = c; return dict(prim="box", M=Mm.tolist(), size=list(size), col=col)
def bit(p0, axis, L=70, d=7.0):
    a = np.asarray(axis, float); a /= np.linalg.norm(a)
    return [hw.solid_cyl(p0, p0+a*mm(L), mm(d/2), (0.35, 0.38, 0.42)), hw.solid_cyl(p0+a*mm(L), p0+a*mm(L+45), mm(5.0), (0.2, 0.2, 0.22))]
def ruler(x, ztop, zbot, depth=0.004):
    objs = [box((x, 0, (ztop+zbot)/2), (0.022, depth, ztop-zbot), YEL)]
    n = int((ztop-zbot)/0.005)
    for i in range(n+1):
        z = ztop-i*0.005; L = 0.012 if i % 2 == 0 else 0.007
        objs.append(box((x+0.011-L/2, -depth/2-0.0004, z), (L, 0.0008, 0.0006), (0.1, 0.1, 0.1)))
    return objs
frames = {}
# hook check: spring end with its hook and a 7 mm bit through the hook loop
ring_c = np.array([0, 0, 0.0]); ax = X
sp = hw.spring(np.array([0, 0, 0.0]) + np.array([0.0, 0, 0]), np.array([0, 0, 0.0])+np.array([0, 0, 0.0])+np.array([0, 0, 0.0]), None, 0) if False else None
sp_body = hw.spring(np.array([0, 0, 0.0]), np.array([0, 0, 0.060]))
# the spring's end hook = a ring perpendicular to the spring axis would be a real loop; draw the loop as a ring whose axis is X (open C hook seen face-on)
hook = hw.hook_ring(np.array([0, 0, -0.0035]), X, w_mm=2.4, id_mm=9.6)
frames["hookcheck"] = dict(cam=dict(target=[0.01, 0, 0.02], az=-35, el=18, ortho=0.17, dist=1.5), objs=[sp_body, hook]+bit(np.array([-0.045, 0, -0.0035]), X, 75))
# hang test, two weights: about 0.5 kg (left) and about 1 kg (right); a ruler behind both
top = 0.20; sfree = 0.059; sA = sfree+0.0054; sB = sfree+0.0200; xs = (-0.04, 0.04)
objs = [box((0, 0.012, top+0.004), (0.20, 0.03, 0.008), (0.5, 0.5, 0.55))]
objs += ruler(0.0, top, top-0.13)
for x, L in ((xs[0], sA), (xs[1], sB)):
    objs.append(hw.spring(np.array([x, -0.006, top]), np.array([x, -0.006, top-L])))
    objs.append(hw.hook_ring(np.array([x, -0.006, top]), Y)); objs.append(hw.hook_ring(np.array([x, -0.006, top-L]), Y))
    objs.append(hw.line(np.array([x, -0.006, top-L]), np.array([x, -0.006, top-L-0.02]), 0.0007, (0.3, 0.3, 0.3)))
objs.append(box((xs[0], -0.006, top-sA-0.02-0.03), (0.05, 0.03, 0.06), WHITE)); objs.append(box((xs[1], -0.006, top-sB-0.02-0.045), (0.07, 0.04, 0.09), WHITE))
frames["hang"] = dict(cam=dict(target=[0, 0, top-0.10], az=-90, el=4, ortho=0.30, dist=1.5), objs=objs)
labels = dict(hang=dict(a=[xs[0], -0.006, top-sA], b=[xs[1], -0.006, top-sB], bagA=[xs[0], -0.006, top-sA-0.05], bagB=[xs[1], -0.006, top-sB-0.065]))
# thumbnails
th = {"t_bit": dict(cam=dict(target=[0, 0, 0.03], az=-40, el=25, ortho=0.14, dist=1.5), objs=bit(np.array([0, 0, 0]), Z, 70)),
      "t_bag": dict(cam=dict(target=[0, 0, 0], az=-40, el=25, ortho=0.14, dist=1.5), objs=[box((0, 0, 0), (0.07, 0.04, 0.09), WHITE)]),
      "t_ruler": dict(cam=dict(target=[0, 0, 0.05], az=-20, el=10, ortho=0.14, dist=1.5), objs=ruler(0, 0.10, 0.0))}
frames.update(th)
job = dict(res=[1400, 1400], transparent=True, frames=[])
for k, v in frames.items():
    fr = dict(out=str(out/f"{k}.png"), cam=v["cam"], objs=v["objs"])
    if k.startswith("t_"): fr["res"] = [320, 320]
    job["frames"].append(fr)
json.dump(job, open(out/"m6b_job.json", "w")); json.dump(labels, open(out/"m6b_labels.json", "w")); json.dump({k: v["cam"] for k, v in frames.items()}, open(out/"m6b_cams.json", "w"))
