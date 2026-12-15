"""Swept-collision check for the motor insertion steps (2.3, 3.2, 4.3) and socket reachability.
 Servo mesh (with horns = sts3215_03a_v1, and the no-horn variant) is swept along +-x/y/z (world, zero pose) into the cumulative assembly; voxel occupancy at 0.5 mm.
 python collide.py <outdir> -> collide.json"""
import json, sys, pathlib, numpy as np, trimesh
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J
S = J.scene(); out = pathlib.Path(sys.argv[1]); P = 1.0   # voxel pitch (mm)
FULL = pathlib.Path(__file__).resolve().parents[3]/"ik_chess/ik_chess/assets/so101/assets"
cache = {}
def world_mesh(pid, stl=None, pose="zero"):
    p = next(q for q in S["parts"] if q["id"] == pid); path = stl or p["stl"]
    if path not in cache: cache[path] = trimesh.load(path, force="mesh")
    m = cache[path]; M = np.array(S["poses"][pose][pid]); v = m.vertices*p["scale"]*1000.0; v = v@M[:3, :3].T+M[:3, 3]*1000.0
    return trimesh.Trimesh(v, m.faces, process=False)
def vox_pts(mesh):
    vg = mesh.voxelized(P).fill(); return np.asarray(vg.points)
def key(pts): return set(map(tuple, np.floor(pts/P).astype(np.int64)))
def occ_static(pids, box):
    S_ = set()
    for pid in pids:
        m = world_mesh(pid); b = m.bounds
        if (b[1] < box[0]).any() or (b[0] > box[1]).any(): continue
        S_ |= key(vox_pts(m))
    return S_
def sweep(servo_pts, static, d, L=120, step=3.0):
    d = np.asarray(d, float); res = []
    for s in np.arange(0, L+1e-6, step):
        res.append(len(key(servo_pts+d*s) & static))
    return res
BAG1 = ["base", "base_motor_holder", "waveshare_plate", "motor1"]
STEPS = {"1.1": ("motor1", ["base", "waveshare_plate"]), "1.2": ("base_motor_holder", ["base", "waveshare_plate", "motor1"]),
         "2.1": ("bracket", BAG1), "2.2": ("motor_holder_base", BAG1+["bracket"]), "3.1": ("upper_arm", BAG1+["bracket", "motor_holder_base", "motor2"]),
         "4.1": ("under_arm", BAG1+["bracket", "motor_holder_base", "motor2", "upper_arm", "motor3"]), "4.2": ("motor_holder_wrist", BAG1+["bracket", "motor_holder_base", "motor2", "upper_arm", "motor3", "under_arm"]),
         "5.1": ("wrist_roll_pitch", BAG1+["bracket", "motor_holder_base", "motor2", "upper_arm", "motor3", "under_arm", "motor_holder_wrist", "motor4"])}
DIRS = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}
R = {}
for sid, (mid, vis) in STEPS.items():
    srv = world_mesh(mid); box = (srv.bounds[0]-130, srv.bounds[1]+130)
    # horn-less variant: the same servo frame with the no-horn mesh
    static = occ_static(vis, box); R[sid] = {}
    for tag, m in (("part", srv),):
        pts = vox_pts(m); base = len(key(pts) & static); R[sid][tag] = {"seated_overlap_voxels": base, "dirs": {}}
        for dn, d in DIRS.items():
            r = sweep(pts, static, d); R[sid][tag]["dirs"][dn] = dict(max_overlap_voxels=max(r), first_free_mm=next((i*3.0 for i, v in enumerate(r) if v <= 3 and all(x <= 3 for x in r[i:])), None), overlap_by_3mm=r[:40])
        print(sid, tag, "seated", base, {k: (v["max_overlap_voxels"], v["first_free_mm"]) for k, v in R[sid][tag]["dirs"].items()}, flush=True)
json.dump(R, open(out/"collide2.json", "w"), indent=1)
