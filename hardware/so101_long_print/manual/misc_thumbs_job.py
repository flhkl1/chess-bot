"""Simple icons for the parts page: cable, cork mat, foam strip, C-clamp, screwdriver, thread locker, scale, side cutters.  python misc_thumbs_job.py <outdir>"""
import json, sys, pathlib, numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import hw
out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); mm = hw.mm; Z = np.array([0, 0, 1.0]); X = np.array([1.0, 0, 0])
def box(c, size, col): M = np.eye(4); M[:3, 3] = c; return dict(prim="box", M=M.tolist(), size=list(size), col=col)
F = {}
def frame(k, objs, ortho, az=-40, el=28, tgt=(0, 0, 0)): F[k] = dict(out=str(out/f"th_{k}.png"), res=[360, 360], cam=dict(target=list(tgt), az=az, el=el, ortho=ortho, dist=1.5), objs=objs)
# cable: wavy 3-wire flat cable with a plug at each end
t = np.linspace(0, 1, 60); pts = [np.array([-0.07+0.14*u, 0.012*np.sin(u*9), 0.006*np.cos(u*7)]) for u in t]
frame("cable", [hw.tube_along(pts, 0.0022, (0.15, 0.15, 0.17), 10), box(pts[0]-X*0.0, (0.012, 0.009, 0.007), (0.95, 0.95, 0.9)), box(pts[-1], (0.012, 0.009, 0.007), (0.95, 0.95, 0.9))], 0.2, tgt=(0, 0, 0))
frame("mat", [box((0, 0, 0), (0.09, 0.09, 0.004), (0.74, 0.55, 0.36))], 0.15)
frame("foam", [box((0, 0, 0), (0.12, 0.012, 0.002), (0.12, 0.12, 0.13))], 0.15)
cl = (0.28, 0.45, 0.8)
frame("clamp", [box((0, 0, 0), (0.012, 0.012, 0.08), cl), box((0.028, 0, -0.034), (0.052, 0.012, 0.012), cl), box((0.028, 0, 0.034), (0.052, 0.012, 0.012), cl), hw.solid_cyl(np.array([0.045, 0, -0.028]), np.array([0.045, 0, 0.026]), 0.003, hw.STEEL), box((0.045, 0, 0.04), (0.02, 0.003, 0.003), hw.STEEL)], 0.12)
frame("screwdriver", [hw.solid_cyl(np.array([0, 0, 0]), np.array([0, 0, 0.06]), 0.009, (0.9, 0.35, 0.1)), hw.solid_cyl(np.array([0, 0, -0.07]), np.array([0, 0, 0]), 0.0022, hw.STEEL)], 0.17, tgt=(0, 0, -0.005))
frame("locker", [hw.solid_cyl(np.array([0, 0, 0]), np.array([0, 0, 0.03]), 0.009, (0.2, 0.35, 0.85)), hw.solid_cyl(np.array([0, 0, 0.03]), np.array([0, 0, 0.038]), 0.0045, (0.95, 0.95, 0.95))], 0.07, tgt=(0, 0, 0.018))
frame("scale", [box((0, 0, 0), (0.1, 0.075, 0.012), (0.9, 0.9, 0.92)), box((0, -0.01, 0.0065), (0.04, 0.02, 0.001), (0.15, 0.2, 0.15))], 0.15)
frame("cutters", [hw.solid_cyl(np.array([-0.045, 0, 0]), np.array([0.01, 0.0, 0]), 0.004, (0.85, 0.15, 0.1)), hw.solid_cyl(np.array([0.01, 0, 0]), np.array([0.055, 0.012, 0.0]), 0.0035, hw.STEEL), hw.solid_cyl(np.array([0.01, 0, 0]), np.array([0.055, -0.012, 0.0]), 0.0035, hw.STEEL)], 0.15)
json.dump(dict(res=[360, 360], transparent=True, frames=list(F.values())), open(out/"misc_job.json", "w")); print(len(F))
