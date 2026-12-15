"""Register the PRINTED parts (print-orientation STLs, mm) into the MuJoCo body frames of so101_long.xml.
 bracket + upper arm: exact rigid map from the kit's own world copies (stl/springs/world, same vertex order, made by tools/build_spring_anchors.py) -> Kabsch.
 forearm: stl/long_arm/Under_arm_SO101_plus150.stl is the print-orientation copy of a stretched link: trimmed ICP to the sim's ext150 mesh."""
import numpy as np, trimesh, mujoco, json, pathlib
from scipy.spatial import cKDTree
HW = pathlib.Path(__file__).resolve().parents[1]; REPO = HW.parents[1]
ARMS = REPO/"src/robot/arms"

def kabsch(A, B):
    ca, cb = A.mean(0), B.mean(0); H = (A-ca).T@(B-cb); U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T@U.T)); D = np.diag([1, 1, d]); R = Vt.T@D@U.T
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = cb-R@ca; return T

def icp(src, dst, T0, iters=60, trim=0.85):
    tree = cKDTree(dst); T = T0.copy()
    for _ in range(iters):
        p = src@T[:3, :3].T+T[:3, 3]; d, i = tree.query(p); k = d <= np.quantile(d, trim)
        T = kabsch(src[k], dst[i[k]])@T if False else kabsch(p[k], dst[i[k]])@T
    p = src@T[:3, :3].T+T[:3, 3]; d, _ = tree.query(p); return T, float(np.mean(d[d <= np.quantile(d, trim)])), float(np.median(d))

def sample(m, n=6000): return m.sample(n)
def axis_rots():
    out = []
    for a in range(3):
        for b in range(3):
            if a == b: continue
            for sa in (1, -1):
                for sb in (1, -1):
                    R = np.zeros((3, 3)); R[a, 0] = sa; R[b, 1] = sb; R[:, 2] = np.cross(R[:, 0], R[:, 1]); out.append(R)
    return out

def register_print_to_sim(print_stl, sim_stl, scale_sim=1000.0):
    P = trimesh.load(print_stl, force="mesh"); S = trimesh.load(sim_stl, force="mesh"); S.apply_scale(scale_sim)
    ps, ss = sample(P), sample(S, 8000); best = None
    for R in axis_rots():
        T0 = np.eye(4); T0[:3, :3] = R; T0[:3, 3] = S.centroid-R@P.centroid   # centroid-aligned guess
        T, e, med = icp(ps, ss, T0, iters=40)
        if best is None or e < best[1]: best = (T, e, med)
    T, e, med = icp(ps, ss, best[0], iters=80); return T, e, med   # print mm -> sim mesh frame (mm)

if __name__ == "__main__":
    T, e, med = register_print_to_sim(HW/"stl/long_arm/Under_arm_SO101_plus150.stl", ARMS/"assets/under_arm_so101_v1_ext150_lp.stl")
    print(np.round(T, 4), e, med)
