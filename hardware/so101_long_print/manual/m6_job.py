"""Module 6 (steel pins + spring): Blender job + the projected label anchors.  python m6_job.py <outdir>"""
import json, sys, pathlib, math, numpy as np
mm = None
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J, hw
S = J.scene(); out = pathlib.Path(sys.argv[1]); out.mkdir(parents=True, exist_ok=True)
POSE = "hookup"; Z = np.array([0, 0, 1.0])
def azel(v): v = v/np.linalg.norm(v); return math.degrees(math.atan2(v[1], v[0])), math.degrees(math.asin(v[2]))
def camdir(which):
    o, yd = hw.anchor_frame(S, POSE, which); nout = -yd; a = np.cross(yd, Z); a /= np.linalg.norm(a)
    return o, yd, nout, nout*0.8+a*0.45+Z*0.4
ob, yb, nb, db = camdir("bracket"); oa, ya, na, da = camdir("upper_arm")
print("pin distance at lift -45 deg (mm):", np.linalg.norm(ob-oa)*1000, " outer dirs", nb.round(2), na.round(2))
frames = {}; labels = {}
def arm(hide=(), col=None): return J.objs(S, POSE, hide=hide, col=col)
# 6.0 which side is OUTER: whole arm from the outer side + arrows at both pin positions
mid = (ob+oa)/2; az, el = azel(na*0.8+np.cross(ya, Z)/np.linalg.norm(np.cross(ya, Z))*0.45+Z*0.4)
objs = arm(); arrs = []
for o, n in ((ob, nb), (oa, na)): arrs.append(hw.arrow(o+n*0.004, o+n*0.05)); labels.setdefault("outer", []).append((o+n*0.055).tolist())
frames["outer"] = dict(cam=J.cam(mid+np.array([0.05, 0, 0.14]), az, el, 0.80), objs=objs+arrs)
# 6.1/6.2 exploded pin stacks: SIDE view so the stack spreads across the picture; occluding links hidden on the bracket page
for key, which, (o, yd, n, d) in (("stack_bracket", "bracket", (ob, yb, nb, db)), ("stack_arm", "upper_arm", (oa, ya, na, da))):
  for sgn in (1, -1):
    a_ = np.cross(yd, Z); a_ /= np.linalg.norm(a_); dv = a_*0.9*sgn+Z*0.28+n*0.30; az, el = azel(dv)
    hide = ("upper_arm", "under_arm", "motor3", "motor4", "motor_holder_wrist", "wrist_roll_pitch", "motor5", "motor6", "wrist_roll_follower", "moving_jaw") if which == "bracket" else ()
    objs = arm(hide=hide) + hw.pin_stack(S, POSE, which, explode=7.0)
    y0 = hw.Y_HOOK; e = 7.0; yb_in = hw.ANCH[which]["y_boss_in"]; L = hw.ANCH[which]["bolt"]
    guide = hw.line(o+yd*hw.mm(-21.8-1.8*e-12-y0), o+yd*hw.mm(yb_in+1.2+2*e+2.7+12-y0))
    kk = f"{key}_{'p' if sgn > 0 else 'm'}"
    cen = o+yd*hw.mm((yb_in-21.8)/2-y0)
    frames[kk] = dict(cam=J.cam(cen, az, el, 0.20), objs=objs+[guide])
    P = lambda y: (o+yd*hw.mm(y-y0)).tolist()
    labels[kk] = dict(head=P(-21.8-1.8*e-1.4), washer1=P(-20.6-1.2-e+0.6), hook=P(y0-0.9*e), boss=P(-16+(yb_in+16)*0.5), washer2=P(yb_in+e+0.6), nut=P(yb_in+1.2+2*e+1.35), tip=P(-21.8-1.8*e+L))

# upper-arm stack seen from behind the arm (the ear is on the back face); bracket and base parts hidden so nothing is in the way
Ma = np.array(S["poses"][POSE]["upper_arm"]); aax = Ma[:3, :3]@np.array([0, 1.0, 0]); aax /= np.linalg.norm(aax)
back = np.cross(ya, aax); back /= np.linalg.norm(back); dv = back+np.array([0, 0, 0.15])+(-ya)*0.25
y0 = hw.Y_HOOK; e = 7.0; yb_in = hw.ANCH["upper_arm"]["y_boss_in"]; cen = oa+ya*hw.mm((yb_in-21.8)/2-y0)
hide = ("under_arm", "motor4", "motor_holder_wrist", "wrist_roll_pitch", "motor5", "motor6", "wrist_roll_follower", "moving_jaw", "bracket", "motor2", "motor_holder_base", "base", "base_motor_holder", "motor1", "waveshare_plate")
frames["stack_arm_back"] = dict(cam=J.cam(cen, *azel(dv), 0.15), objs=arm(hide=hide)+hw.pin_stack(S, POSE, "upper_arm", explode=7.0)+[hw.line(oa+ya*hw.mm(-21.8-1.8*e-12-y0), oa+ya*hw.mm(yb_in+1.2+2*e+2.7+12-y0))])
P = lambda y: (oa+ya*hw.mm(y-y0)).tolist()
labels["stack_arm_back"] = dict(head=P(-21.8-1.8*e-1.4), washer1=P(-20.6-1.2-e+0.6), hook=P(y0-0.9*e), boss=P(-16+(yb_in+16)*0.5), washer2=P(yb_in+e+0.6), nut=P(yb_in+1.2+2*e+1.35), tip=P(-21.8-1.8*e+25))
# 6.3 spring fitted (both hooks seated), arm leaning back
sp = hw.spring(ob, oa, bulge_dir=(np.cross(yb, db/np.linalg.norm(db)) if False else np.cross(yb, (oa-ob)/np.linalg.norm(oa-ob))), bulge_mm=10)
fit = hw.pin_stack(S, POSE, "bracket", 0.0)+hw.pin_stack(S, POSE, "upper_arm", 0.0)
az, el = azel(nb*0.8+np.cross(yb, Z)/np.linalg.norm(np.cross(yb, Z))*0.45+Z*0.4)
frames["spring_fitted"] = dict(cam=J.cam(mid, az, el, 0.24), objs=arm()+fit+[sp])
labels["spring_fitted"] = dict(bracket_pin=ob.tolist(), arm_pin=oa.tolist())
json.dump(labels, open(out/"m6_labels.json", "w")); json.dump({k: dict(cam=v["cam"]) for k, v in frames.items()}, open(out/"m6_cams.json", "w"))
# thumbnails (iso, own framing) of hardware
th = {}
def thumb(name, objs, size=0.05):
    th[name] = dict(cam=J.cam((0, 0, 0), -40, 28, size), objs=objs)
z = np.array([0, 0, 1.0])
thumb("t_m5x40", [hw.m5_button(np.array([0, 0, 0.02]), -z*-1, 40)], 0.07)
thumb("t_m5x25", [hw.m5_button(np.array([0, 0, 0.0125]), z, 25)], 0.07)
thumb("t_washer", [hw.ring_part(np.array([0, 0, 0]), z, 0.0075, 0.00265, 0.0012, hw.WASHER)], 0.03)
thumb("t_nut", [hw.ring_part(np.array([0, 0, 0]), z, 0.004, 0.0025, 0.0027, hw.NUT, hexa=True)], 0.016)
thumb("t_spring", [hw.spring(np.array([0, 0, -0.035]), np.array([0, 0, 0.035]))], 0.10)
for k, v in th.items(): frames[k] = v
job = dict(res=[1400, 1400], transparent=True, frames=[])
for k, v in frames.items():
    res = [320, 320] if k.startswith("t_") else None
    fr = dict(out=str(out/f"{k}.png"), cam=v["cam"], objs=v["objs"]); 
    if res: fr["res"] = res
    job["frames"].append(fr)
json.dump(job, open(out/"m6_job.json", "w")); print(len(job["frames"]), "frames")
