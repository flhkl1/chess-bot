"""Explainer video: shot definitions (baked keyframes) -> Blender frame jobs (10 unique fps, shown 2-3 times to make 25 fps) -> ffmpeg.
  python video_build.py jobs <workdir>        write shot job json chunks (<=90 frames each)
  python video_build.py assemble <workdir> <out.mp4>"""
import json, sys, math, pathlib, subprocess, numpy as np, trimesh
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J, hw, reg, scene_build as sb
HW = reg.HW; S = J.scene(); SS = J.scene("scene_stock.json"); X = np.array([1.0, 0, 0]); Z = np.array([0, 0, 1.0]); FPS = 10
BAG1 = ["base", "base_motor_holder", "waveshare_plate", "motor1"]
def sm(x): x = min(max(x, 0.0), 1.0); return x*x*(3-2*x)
_c = {}
def centre(Sx, pid, pose="zero"):
    p = next(q for q in Sx["parts"] if q["id"] == pid)
    if p["stl"] not in _c: _c[p["stl"]] = trimesh.load(p["stl"], force="mesh")
    M = np.array(Sx["poses"][pose][pid]); return M[:3, :3]@(_c[p["stl"]].bounds.mean(0)*p["scale"])+M[:3, 3]
def mean_c(Sx, ids, pose="zero"): return np.mean([centre(Sx, i, pose) for i in ids], 0)
def cam(t, az, el, ortho): return dict(target=list(map(float, t)), az=az, el=el, ortho=ortho, dist=1.5)
def lerp_cam(keys, t):
    if t <= keys[0][0]: return keys[0][1]
    for (t0, a), (t1, b) in zip(keys, keys[1:]):
        if t <= t1:
            u = sm((t-t0)/max(t1-t0, 1e-9)); return dict(target=[x+(y-x)*u for x, y in zip(a["target"], b["target"])], az=a["az"]+(b["az"]-a["az"])*u, el=a["el"]+(b["el"]-a["el"])*u, ortho=a["ortho"]+(b["ortho"]-a["ortho"])*u, dist=1.5)
    return keys[-1][1]
class Shot:
    def __init__(s, name, dur, objs, events, camkeys, caption, hold=1.5): s.name, s.dur, s.objs, s.events, s.camkeys, s.caption, s.hold = name, dur+hold, objs, events, camkeys, caption, hold
    def frames(s, outdir):
        n = int(math.ceil(s.dur*FPS)); fr = []
        for i in range(n):
            t = i/FPS; off = {}; hide = []
            for ev in s.events:
                u = (t-ev["t0"])/ev["dur"] if ev["dur"] > 0 else (1.0 if t >= ev["t0"] else 0.0)
                for oid in ev["ids"]:
                    if ev["mode"] == "in":
                        if t < ev["t0"]: hide.append(oid)
                        else: off[oid] = (np.array(ev["vec"])*(1-sm(u))).tolist()
                    elif ev["mode"] == "out": off[oid] = (np.array(ev["vec"])*sm(u)).tolist()
                    elif ev["mode"] == "show":
                        if t < ev["t0"]: hide.append(oid)
            fr.append(dict(out=str(outdir/f"f{i:04d}.png"), cam=lerp_cam(s.camkeys, t), off=off, hide=hide))
        return fr
SHOTS = []
def objs_from(Sx, pose, ids): return J.objs(Sx, pose, only=set(ids))
# ---- teardown (stock arm)
G = [["wrist_roll_pitch", "motor5", "wrist_roll_follower", "moving_jaw", "motor6"], ["motor4", "motor_holder_wrist"], ["under_old"], ["motor3"], ["upper_old"], ["motor2", "motor_holder_base"], ["bracket_old"]]
allst = [p["id"] for p in SS["parts"]]; ev = []
for k, g in enumerate(G): ev.append(dict(ids=g, mode="out", t0=1.0+1.3*k, dur=1.1, vec=(X*0.16+np.array([0, -0.10*k, 0.0])).tolist() if k != 5 else (Z*0.12+np.array([0, -0.10*k, 0])).tolist()))
c = mean_c(SS, allst); SHOTS.append(Shot("T", 1.0+1.3*7+0.6, J.objs(SS, "zero", only=set(allst)), ev, [(0, cam(c+np.array([0.10, -0.10, 0.0]), -50, 22, 0.78))], "Bag T, converting a built arm: take the old arm apart, last joint first"))
# ---- bag 1
ids1 = ["base", "waveshare_plate", "motor1", "base_motor_holder"]; c = mean_c(S, ["base", "motor1"])
SHOTS.append(Shot("b1", 5.0, objs_from(S, "zero", ids1), [dict(ids=["motor1"], mode="in", t0=0.6, dur=1.8, vec=(X*0.12).tolist()), dict(ids=["base_motor_holder"], mode="in", t0=3.0, dur=1.6, vec=(Z*0.12).tolist())], [(0, cam(c+np.array([0, 0, 0.03]), -50, 25, 0.40))], "Bag 1, fresh build only: motor 1 into the base, then its holder"))
# ---- bag 2
ids2 = BAG1+["bracket", "motor_holder_base", "motor2"]; ob_, yb_ = hw.anchor_frame(S, "zero", "bracket"); oa_, ya_ = hw.anchor_frame(S, "zero", "upper_arm")
objsB = objs_from(S, "zero", ids2)+[hw.arrow(ob_-yb_*0.004, ob_-yb_*0.05, r=0.0026, col=(0.8, 0.1, 0.7))]; objsB[-1]["id"] = "arrow_b"
c = mean_c(S, ["bracket", "motor1"])
SHOTS.append(Shot("b2", 7.4, objsB, [dict(ids=["bracket", "arrow_b"], mode="in", t0=0.6, dur=2.0, vec=(X*0.12).tolist()), dict(ids=["motor_holder_base"], mode="in", t0=3.4, dur=1.6, vec=(Z*0.12).tolist()), dict(ids=["motor2"], mode="in", t0=5.4, dur=1.8, vec=(Z*0.12).tolist())], [(0, cam(c+np.array([0, 0, 0.05]), -50, 25, 0.56))], "Bag 2: new shoulder bracket. The magenta arrow marks the spring pin side"))
# ---- bag 3
ids3 = ids2+["upper_arm", "motor3"]; objs3 = objs_from(S, "zero", ids3)+[hw.arrow(oa_-ya_*0.004, oa_-ya_*0.05, r=0.0026, col=(0.8, 0.1, 0.7))]; objs3[-1]["id"] = "arrow_a"
c = mean_c(S, ["upper_arm", "base"])
SHOTS.append(Shot("b3", 8.8, objs3, [dict(ids=["upper_arm", "arrow_a"], mode="in", t0=0.8, dur=2.4, vec=(X*0.14).tolist()), dict(ids=["motor3"], mode="in", t0=4.0, dur=1.8, vec=(X*0.12).tolist())], [(0, cam(c, -50, 22, 1.0)), (5.0, cam(c, -50, 22, 1.0)), (8.0, cam(c, -95, 14, 1.0))], "Bag 3: new long upper arm. Its spring ear faces the same side as the bracket pin"))
# ---- bag 4
ids4 = ids3+["under_arm", "motor_holder_wrist", "motor4"]; c = mean_c(S, ["under_arm", "base"])
SHOTS.append(Shot("b4", 7.8, objs_from(S, "zero", ids4), [dict(ids=["under_arm"], mode="in", t0=0.8, dur=2.4, vec=(X*0.14).tolist()), dict(ids=["motor_holder_wrist"], mode="in", t0=3.6, dur=1.6, vec=(X*0.12).tolist()), dict(ids=["motor4"], mode="in", t0=5.4, dur=1.8, vec=(X*0.12).tolist())], [(0, cam(c+np.array([0.04, 0, 0.0]), -50, 22, 1.10))], "Bag 4: new long forearm, wrist holder and motor 4"))
# ---- bag 5
UNIT = ["wrist_roll_pitch", "motor5", "wrist_roll_follower", "moving_jaw", "motor6"]; ids5 = ids4+UNIT
SHOTS.append(Shot("b5", 4.0, objs_from(S, "zero", ids5), [dict(ids=UNIT, mode="in", t0=0.8, dur=2.4, vec=(X*0.14).tolist())], [(0, cam(c+np.array([0.04, 0, 0.0]), -50, 22, 1.10))], "Bag 5: wrist and gripper onto motor 4. The camera stays on the gripper"))
# ---- bag 6
POSE = "hookup"; ALLN = [p["id"] for p in S["parts"]]; m6c = json.load(open(pathlib.Path(__file__).parent/"../../../../../work/m6e/m6_cams.json")) if False else None
def azel(v): v = v/np.linalg.norm(v); return math.degrees(math.atan2(v[1], v[0])), math.degrees(math.asin(v[2]))
def stack_shot(name, which, hide, camv, ortho, cap, dur):
    o, yd = hw.anchor_frame(S, POSE, which); n = -yd; st = hw.pin_stack(S, POSE, which, 0.0, True); ids = ["bolt", "w1", "w2", "nut", "hook"]
    for i, ob in zip(ids, st): ob["id"] = f"{name}_{i}"; ob.setdefault("col", hw.STEEL)
    base = J.objs(S, POSE, hide=hide)
    Zs = np.array([0, 0, 1.0]); a_ = np.cross(yd, Zs); a_ /= np.linalg.norm(a_)
    y0 = hw.Y_HOOK; ynb = hw.ANCH[which]["y_boss_in"]; cen = o+yd*hw.mm((ynb-21.8)/2-y0)
    ev = [dict(ids=[f"{name}_hook"], mode="in", t0=0.5, dur=2.6, vec=(n*0.07).tolist()), dict(ids=[f"{name}_w1"], mode="in", t0=1.6, dur=2.6, vec=(n*0.07).tolist()), dict(ids=[f"{name}_bolt"], mode="in", t0=2.8, dur=3.0, vec=(n*0.09).tolist()),
          dict(ids=[f"{name}_w2"], mode="in", t0=6.6, dur=1.8, vec=(yd*0.06).tolist()), dict(ids=[f"{name}_nut"], mode="in", t0=8.6, dur=1.8, vec=(yd*0.06).tolist())]
    az, el = azel(camv(a_, n, yd)); return Shot(name, dur, base+st, ev, [(0, cam(cen, az, el, ortho))], cap)
hide_b = ("upper_arm", "under_arm", "motor3", "motor4", "motor_holder_wrist", "wrist_roll_pitch", "motor5", "motor6", "wrist_roll_follower", "moving_jaw")
hide_a = ("under_arm", "motor4", "motor_holder_wrist", "wrist_roll_pitch", "motor5", "motor6", "wrist_roll_follower", "moving_jaw", "bracket", "motor2", "motor_holder_base", "base", "base_motor_holder", "motor1", "waveshare_plate")
SHOTS.append(stack_shot("s6a", "bracket", hide_b, lambda a_, n, yd: a_*0.9+Z*0.28+n*0.30, 0.20, "Bag 6: steel pin at the shoulder bracket. Bolt head on the spring side", 11.0))
Ma = np.array(S["poses"][POSE]["upper_arm"]); aax = Ma[:3, :3]@np.array([0, 1.0, 0]); aax /= np.linalg.norm(aax)
def camv_a(a_, n, yd): back = np.cross(yd, aax); back /= np.linalg.norm(back); return back+np.array([0, 0, 0.15])+n*0.25
SHOTS.append(stack_shot("s6b", "upper_arm", hide_a, camv_a, 0.15, "The same stack at the upper arm, with the shorter bolt", 11.0))
ob, yb = hw.anchor_frame(S, POSE, "bracket"); oa, ya = hw.anchor_frame(S, POSE, "upper_arm"); spr = hw.spring(ob, oa, bulge_dir=np.cross(yb, (oa-ob)/np.linalg.norm(oa-ob)), bulge_mm=10); spr["id"] = "spring"; spr["col"] = hw.SPRING
fit = hw.pin_stack(S, POSE, "bracket", 0.0, False)+hw.pin_stack(S, POSE, "upper_arm", 0.0, False)
for i, o_ in enumerate(fit): o_["id"] = f"fit{i}"; o_.setdefault("col", hw.STEEL)
pts = np.array([np.array(S["poses"][POSE][p["id"]])[:3, 3] for p in S["parts"]]); mid = (ob+oa)/2
az, el = azel(-yb*0.8+np.cross(yb, Z)/np.linalg.norm(np.cross(yb, Z))*0.45+Z*0.4)
SHOTS.append(Shot("s6c", 4.0, J.objs(S, POSE)+fit+[spr], [dict(ids=["spring"], mode="show", t0=1.0, dur=0)], [(0, cam(mid, az, el, 0.24))], "Hook the spring with the arm leaned back about 39 degrees from straight up"))
# ---- bag 8
Tus, e_, med = reg.register_print_to_sim(HW/"upstream/SO-ARM100/STL/SO101/Individual/Base_SO101.stl", sb.FULL/"base_so101_v2.stl")
Mb = np.array(S["poses"]["zero"]["base"]); Rw = Mb[:3, :3]@Tus[:3, :3]
def cad2w(p): p = np.asarray(p, float); ps = Tus[:3, :3]@p+Tus[:3, 3]; return Mb[:3, :3]@(ps/1000.0)+Mb[:3, 3]
def cadmesh(V, F, col, i): V = np.array([cad2w(v) for v in V]); o = hw.prim(V, F, col); o["id"] = i; return o
def cbox(x0, x1, y0, y1, z0, z1, col, i):
    V = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]; F = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]; return cadmesh(V, F, col, i)
shoe = trimesh.load(HW/"stl/cclamp_shoe/Cclamp_shoe.stl", force="mesh")
def shoe_o(side, i):
    v = shoe.vertices; u, h, zl = v[:, 0], v[:, 1], v[:, 2]; P = np.stack([47.5+u, h, 12+zl], 1) if side > 0 else np.stack([-(47.5+u), h, 36-zl], 1); return cadmesh(P, shoe.faces, J.COL["new"], i)
CORK = (0.70, 0.52, 0.34); FOAM = (0.12, 0.12, 0.13); WOOD = (0.86, 0.74, 0.55); CL = (0.28, 0.45, 0.8)
def clamp(side, tag):
    xs = side*59.5; return [cbox(xs-8, xs+8, 26, 34, -42, 36, CL, f"{tag}a"), cbox(xs-8, xs+8, -61, 34, -42, -32, CL, f"{tag}b"), cbox(xs-8, xs+8, -61, -53, -42, 36, CL, f"{tag}c"), cbox(xs-4, xs+4, 34, 62, 20, 28, hw.STEEL, f"{tag}d"), cbox(xs-22, xs+22, 60, 66, 22, 26, hw.STEEL, f"{tag}e")]
base_vis = ["base", "base_motor_holder", "waveshare_plate", "motor1", "bracket", "motor_holder_base", "motor2"]
yc = Rw@np.array([0, 1.0, 0]); xc = Rw@np.array([1.0, 0, 0]); zc = Rw@np.array([0, 0, 1.0]); az, el = azel(-zc*0.9+yc*0.55+xc*0.45); cen = cad2w((0, 20, 20))
ob8 = J.objs(S, "zero", only=set(base_vis))+[cbox(-95, 95, -3, 0, -22, 85, CORK, "mat"), cbox(47.5, 54.5, 17.5, 17.8, 11.5, 36.5, FOAM, "foamR"), cbox(-54.5, -47.5, 17.5, 17.8, 11.5, 36.5, FOAM, "foamL"), shoe_o(1, "shoeR"), shoe_o(-1, "shoeL"), cbox(-160, 160, -28, -3, -24, 150, WOOD, "table")]+clamp(1, "cR")+clamp(-1, "cL")
SHOTS.append(Shot("b8", 8.0, ob8, [dict(ids=["foamR", "foamL"], mode="in", t0=0.6, dur=1.4, vec=(yc*0.06).tolist()), dict(ids=["shoeR", "shoeL"], mode="in", t0=2.4, dur=1.8, vec=(yc*0.07).tolist()), dict(ids=["table"], mode="show", t0=4.6, dur=0),
      dict(ids=[f"c{s}{k}" for s in "RL" for k in "abcde"], mode="in", t0=5.0, dur=1.8, vec=(yc*0.09).tolist())], [(0, cam(cen, az, el, 0.50))], "Bag 8: foam, shoes and mat, then a clamp on each shoe. Provisional: test T11 first"))
def write_jobs(work):
    work = pathlib.Path(work); (work/"jobs").mkdir(parents=True, exist_ok=True); man = []
    for sh in SHOTS:
        d = work/"frames"/sh.name; fr = sh.frames(d); man.append(dict(name=sh.name, n=len(fr), dur=sh.dur, caption=sh.caption))
        for k in range(0, len(fr), 90):
            json.dump(dict(res=[1920, 1080], line=2.0, freestyle=True, objs=sh.objs, frames=fr[k:k+90]), open(work/"jobs"/f"{sh.name}_{k//90}.json", "w"))
    json.dump(man, open(work/"shots.json", "w"), indent=1); print(man)
if __name__ == "__main__" and sys.argv[1] == "jobs": write_jobs(sys.argv[2])
