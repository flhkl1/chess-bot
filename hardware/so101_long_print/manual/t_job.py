"""Module T (partial teardown of the stock follower): exploded removal steps.  python t_job.py <outdir>"""
import json, sys, pathlib, numpy as np, trimesh
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J, hw
S = J.scene("scene_stock.json"); out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); POSE = "zero"
AX = {k: np.array(v["axis"]) for k, v in S["joint_axes"].items()}; Z = np.array([0, 0, 1.0]); _c = {}
def mesh(pid):
    p = next(q for q in S["parts"] if q["id"] == pid)
    if p["stl"] not in _c: _c[p["stl"]] = trimesh.load(p["stl"], force="mesh")
    return p, _c[p["stl"]]
def centre(pid):
    p, m = mesh(pid); M = np.array(S["poses"][POSE][pid]); return M[:3, :3]@(m.bounds.mean(0)*p["scale"])+M[:3, 3]
def corners(pid, off):
    p, m = mesh(pid); M = np.array(S["poses"][POSE][pid]); b = m.bounds
    C = np.array([[x, y, z] for x in (b[0][0], b[1][0]) for y in (b[0][1], b[1][1]) for z in (b[0][2], b[1][2])])*p["scale"]; return (C@M[:3, :3].T+M[:3, 3]+np.array(off)).tolist()
def away(grp, ref, axis, dist=0.09):
    d = np.dot(np.mean([centre(g) for g in grp], 0)-centre(ref), axis); return axis*(1 if d >= 0 else -1)*dist
ALL = [p["id"] for p in S["parts"]]
STEPS = [("T.1", "Wrist and gripper off", ["wrist_roll_pitch", "motor5", "wrist_roll_follower", "moving_jaw", "motor6"], "motor4", "wrist_flex", "Wrist, gripper and camera leave as ONE piece."),
         ("T.2", "Motor 4 and holder out", ["motor4", "motor_holder_wrist"], "under_old", "wrist_flex", "Motor 4 and its wrist holder come out of the old forearm."),
         ("T.3", "Old forearm off motor 3", ["under_old"], "motor3", "elbow_flex", "Unscrew the old forearm from motor 3's horns."),
         ("T.4", "Motor 3 out", ["motor3"], "upper_old", "elbow_flex", "Motor 3 comes out of the old upper arm."),
         ("T.5", "Old upper arm off motor 2", ["upper_old"], "motor2", "shoulder_lift", "Unscrew the old upper arm from motor 2's horns."),
         ("T.6", "Motor 2 and its holder out", ["motor2", "motor_holder_base"], "bracket_old", None, "Motor 2 and the shoulder motor holder lift out of the old bracket."),
         ("T.7", "Old bracket off motor 1", ["bracket_old"], "motor1", None, "Unscrew the old bracket from motor 1's horn. Base and motor 1 stay.")]
frames = []; meta = []; removed = set()
for sid, title, grp, ref, axn, cap in STEPS:
    ex = (Z if sid == "T.6" else np.array([1.0, 0, 0]))*0.09
    vis = [p for p in ALL if p not in removed]; offs = {g: tuple(ex) for g in grp}
    objs = J.objs(S, POSE, only=set(vis), offsets=offs)
    c0 = np.mean([centre(g) for g in grp], 0); objs.append(hw.arrow(c0+ex*0.35, c0+ex*0.95, r=0.0022, col=(0.85, 0.15, 0.15)))
    cam = J.cam(c0+ex*0.5, -50, 25, 0.9); fo = sum([corners(g, (0, 0, 0)) + corners(g, tuple(ex)) for g in grp], [])
    frames.append(dict(out=str(out/f"t_{sid}.png"), cam=cam, objs=objs)); meta.append(dict(id=sid, title=title, caption=cap, cam=cam, focus=fo, group=grp))
    removed |= set(grp)
json.dump(dict(res=[1400, 1400], transparent=True, frames=frames), open(out/"t_job.json", "w")); json.dump(meta, open(out/"t_meta.json", "w"), indent=1); print(len(frames))
