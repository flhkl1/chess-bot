"""Modules 2-4 (new bracket, long upper arm, long forearm) as exploded step renders + thumbnails of every part.  python steps_job.py <outdir>"""
import json, sys, pathlib, math, numpy as np, trimesh
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J, hw
S = J.scene(); out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True); HW = pathlib.Path(__file__).resolve().parents[1]
POSE = "zero"; AX = {k: np.array(v["axis"]) for k, v in S["joint_axes"].items()}
_cache = {}
def centre(pid, pose=POSE):
    p = next(q for q in S["parts"] if q["id"] == pid)
    if p["stl"] not in _cache: _cache[p["stl"]] = trimesh.load(p["stl"], force="mesh")
    m = _cache[p["stl"]]; M = np.array(S["poses"][pose][pid]); return M[:3, :3]@(m.bounds.mean(0)*p["scale"])+M[:3, 3]
def corners(pid, off=(0, 0, 0), pose=POSE):
    p = next(q for q in S["parts"] if q["id"] == pid); centre(pid); m = _cache[p["stl"]]; M = np.array(S["poses"][pose][pid]); b = m.bounds
    C = np.array([[x, y, z] for x in (b[0][0], b[1][0]) for y in (b[0][1], b[1][1]) for z in (b[0][2], b[1][2])])*p["scale"]
    return (C@M[:3, :3].T+M[:3, 3]+np.array(off)).tolist()
def away(part, ref, axis, dist):
    d = np.dot(centre(part)-centre(ref), axis); return axis*(1 if d >= 0 else -1)*dist
BAG1 = ["base", "base_motor_holder", "waveshare_plate", "motor1"]
Z = np.array([0, 0, 1.0])
X = np.array([1.0, 0, 0])
DIRMAP = {"1.1": X, "1.2": Z, "2.1": X, "2.2": Z, "2.3": Z, "3.1": X, "3.2": X, "4.1": X, "4.2": X, "4.3": X, "5.1": X}   # swept-collision result (collide.py / collide2.py): the only free sliding direction in the zero pose
UNIT = ["wrist_roll_pitch", "motor5", "wrist_roll_follower", "moving_jaw", "motor6"]
FULLARM = BAG1+["bracket", "motor_holder_base", "motor2", "upper_arm", "motor3", "under_arm", "motor_holder_wrist", "motor4"]
STEPS = [  # id, module, title, caption, visible-before, new part, explode vector, ortho, parts box [(thumb, label, qty)]
 ("1.1", "Bag 1 · Base and motor 1", "Motor 1 into the base", "Motor 1 (horns on) into the base: 2 + 2 screws M2×6.", ["base", "waveshare_plate"], "motor1", None, 0.34, [("motor", "servo, horns on", 1), ("m2", "M2×6 screw", 4), ("m3", "M3×6 horn screw", 1)]),
 ("1.2", "Bag 1 · Base and motor 1", "Base motor holder", "Slide the base motor holder on: 1 screw M2×6 on each side.", ["base", "waveshare_plate", "motor1"], "base_motor_holder", None, 0.34, [("base_motor_holder", "base motor holder (reused: stays on your old base)", 1), ("m2", "M2×6 screw", 2)]),
 ("2.1", "Bag 2 · New shoulder bracket", "Bracket onto motor 1", "Bracket onto the motor 1 horn: 4 + 4 screws M3×6.", BAG1, "bracket", Z*0.08, 0.34, [("bracket", "NEW shoulder bracket", 1), ("m3", "M3×6 screw", 8)]),
 ("2.2", "Bag 2 · New shoulder bracket", "Shoulder motor holder", "Slide the shoulder motor holder on.", BAG1+["bracket"], "motor_holder_base", None, 0.34, [("motor_holder_base", "shoulder motor holder (reused: from your old arm, T.6)", 1)]),
 ("2.3", "Bag 2 · New shoulder bracket", "Motor 2 from the top", "Motor 2 (horns on) in from the top: 4 screws M2×6.", BAG1+["bracket", "motor_holder_base"], "motor2", Z*0.09, 0.34, [("motor", "servo, horns on", 1), ("m2", "M2×6 screw", 4)]),
 ("3.1", "Bag 3 · Long upper arm", "Upper arm onto motor 2", "NEW long upper arm onto the motor 2 horn: 4 + 4 screws M3×6.", BAG1+["bracket", "motor_holder_base", "motor2"], "upper_arm", None, 0.62, [("upper_arm", "NEW long upper arm", 1), ("m3", "M3×6 screw", 8)]),
 ("3.2", "Bag 3 · Long upper arm", "Motor 3 into the arm", "Motor 3 (horns on) into the upper arm: 4 screws M2×6.", BAG1+["bracket", "motor_holder_base", "motor2", "upper_arm"], "motor3", None, 0.62, [("motor", "servo, horns on", 1), ("m2", "M2×6 screw", 4)]),
 ("4.1", "Bag 4 · Long forearm", "Forearm onto motor 3", "NEW long forearm onto the motor 3 horn: 4 + 4 screws M3×6.", BAG1+["bracket", "motor_holder_base", "motor2", "upper_arm", "motor3"], "under_arm", None, 0.9, [("under_arm", "NEW long forearm", 1), ("m3", "M3×6 screw", 8)]),
 ("4.2", "Bag 4 · Long forearm", "Wrist motor holder", "Slide the wrist motor holder over the forearm end.", BAG1+["bracket", "motor_holder_base", "motor2", "upper_arm", "motor3", "under_arm"], "motor_holder_wrist", None, 0.9, [("motor_holder_wrist", "wrist motor holder (reused: from your old arm, T.2)", 1)]),
 ("5.1", "Bag 5 · Wrist and gripper", "Wrist unit onto motor 4", "Wrist and gripper onto motor 4: 4 + 4 screws M3×6.", FULLARM, UNIT, None, 0.9, [("wrist_roll_follower", "wrist + gripper unit (reused: your old arm, T.1; camera stays on)", 1), ("m3", "M3×6 screw", 8)]),
 ("4.3", "Bag 4 · Long forearm", "Motor 4 into the holder", "Motor 4 (horns on) slides in: 4 screws M2×6.", BAG1+["bracket", "motor_holder_base", "motor2", "upper_arm", "motor3", "under_arm", "motor_holder_wrist"], "motor4", None, 0.9, [("motor", "servo, horns on", 1), ("m2", "M2×6 screw", 4)]),
]
AXOF = {"bracket": "shoulder_pan", "motor_holder_base": "shoulder_lift", "motor2": "shoulder_lift", "upper_arm": "shoulder_lift", "motor3": "elbow_flex", "under_arm": "elbow_flex", "motor_holder_wrist": "elbow_flex", "motor4": "wrist_flex"}
REF = {"motor_holder_base": "bracket", "upper_arm": "motor2", "motor3": "upper_arm", "under_arm": "motor3", "motor_holder_wrist": "under_arm", "motor4": "motor_holder_wrist"}
frames = []; meta = []
for sid, mod, title, cap, vis, new, ex, ortho, box in sorted(STEPS, key=lambda t: t[0]):
    grp = new if isinstance(new, list) else [new]; ex = DIRMAP[sid]*0.09
    off = {g: tuple(ex) for g in grp}
    objs = J.objs(S, POSE, only=set(vis+grp), offsets=off)
    c0 = np.mean([centre(g) for g in grp], 0); cam = J.cam(c0+ex*0.5, -50, 25, ortho)
    p0, p1 = c0+ex, c0+ex*0.25; objs.append(hw.arrow(p0+ex/np.linalg.norm(ex)*0.0, c0+ex*0.12, r=0.0022, col=(0.1, 0.4, 0.95)))
    marks = []
    if sid in ("2.1", "3.1"):
        which = "bracket" if sid == "2.1" else "upper_arm"; o_, yd_ = hw.anchor_frame(S, POSE, which); n_ = -yd_; oo = o_+ex
        objs.append(hw.arrow(oo+n_*0.004, oo+n_*0.05, r=0.0026, col=(0.8, 0.1, 0.7))); marks = [(oo+n_*0.052).tolist()]
    frames.append(dict(out=str(out/f"step_{sid}.png"), cam=cam, objs=objs)); meta.append(dict(id=sid, module=mod, title=title, caption=cap, parts=box, cam=cam, new=grp, marks=marks, focus=sum([corners(g)+corners(g, tuple(ex)) for g in grp], [])))
json.dump(meta, open(out/"steps_meta.json", "w"), indent=1)
# ---- thumbnails: every part (print orientation for the printed ones), servo, screws
def thumb_stl(key, path, col, ortho_k=1.5):
    m = trimesh.load(path, force="mesh"); c = m.bounds.mean(0); e = float(np.linalg.norm(m.extents))*0.001
    M = np.eye(4); M[:3, 3] = -c*0.001
    frames.append(dict(out=str(out/f"th_{key}.png"), res=[360, 360], cam=J.cam((0, 0, 0), -45, 28, e*1.1), objs=[dict(id=key, stl=str(path), scale=0.001, M=M.tolist(), col=col)]))
ST = HW/"stl/stock_oriented"; UP = HW/"upstream/SO-ARM100/STL"
N, R = J.COL["new"], J.COL["reused"]
thumb_stl("bracket", HW/"stl/springs/Rotation_Pitch_SO101_springpost.stl", N); thumb_stl("upper_arm", HW/"stl/long_arm/Upper_arm_SO101_plus140_spring.stl", N); thumb_stl("under_arm", HW/"stl/long_arm/Under_arm_SO101_plus150.stl", N)
thumb_stl("shoe", HW/"stl/cclamp_shoe/Cclamp_shoe.stl", N)
for key, f in (("base", "Base_SO101"), ("base_motor_holder", "Base_motor_holder_SO101"), ("motor_holder_base", "Motor_holder_SO101_Base"), ("motor_holder_wrist", "Motor_holder_SO101_Wrist"), ("wrist_roll_pitch", "Wrist_Roll_Pitch_SO101"), ("wrist_roll_follower", "Wrist_Roll_Follower_SO101"), ("moving_jaw", "Moving_Jaw_SO101"), ("waveshare_plate", "WaveShare_Mounting_Plate_SO101")):
    thumb_stl(key, ST/f"{f}.stl", R)
thumb_stl("camera_mount", HW/"stl/optional/wrist_hexnut_camera_mount.stl", (0.85, 0.85, 0.88)); thumb_stl("gauge0", UP/"Gauges/Gauge_0.STL", (0.85, 0.85, 0.88)); thumb_stl("gauge1", UP/"Gauges/Gauge_tight_1.STL", (0.85, 0.85, 0.88))
motor = next(p for p in S["parts"] if p["id"] == "motor3"); Mm = np.eye(4); mm_ = _cache.get(motor["stl"]) or trimesh.load(motor["stl"], force="mesh"); Mm[:3, 3] = -mm_.bounds.mean(0)
frames.append(dict(out=str(out/"th_motor.png"), res=[360, 360], cam=J.cam((0, 0, 0), -45, 28, 0.085), objs=[dict(id="m", stl=motor["stl"], scale=motor["scale"], M=Mm.tolist(), col=J.COL["servo"])]))
def screw(d, L, hd, hk):   # generic pan-head silhouette, along z, tip down; head type from the servo bag may differ
    prof = [(0, hk), (hd/2-0.3, hk), (hd/2, hk-0.4), (hd/2, 0), (d/2, 0), (d/2, -L), (0, -L-0.2)]
    V, F = hw.revolve([(hw.mm(r), hw.mm(s)) for r, s in prof], np.zeros(3), np.array([0, 0, 1.0]), 32); return hw.prim(V, F, hw.STEEL)
for key, d, L, hd, hk in (("m3", 3.0, 6, 5.6, 2.4), ("m2", 2.0, 6, 4.0, 1.6)):
    frames.append(dict(out=str(out/f"th_{key}.png"), res=[360, 360], cam=J.cam((0, 0, -0.001), -40, 28, 0.016), objs=[screw(d, L, hd, hk)]))
json.dump(dict(res=[1400, 1400], transparent=True, frames=frames), open(out/"steps_job.json", "w")); print(len(frames), "frames")
