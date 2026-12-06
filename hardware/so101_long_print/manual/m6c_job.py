"""6.3a/6.3b close-ups (which side is OUTER) and 6.7 (hand check at lift -55 deg).  python m6c_job.py <outdir>  (needs clearance.json there)"""
import json, sys, pathlib, math, numpy as np
sys.path.insert(0, str(pathlib.Path(__file__).parent)); import make_job as J, hw
S = J.scene(); out = pathlib.Path(sys.argv[1]); POSE = "hookup"; Z = np.array([0, 0, 1.0])
def azel(v): v = v/np.linalg.norm(v); return math.degrees(math.atan2(v[1], v[0])), math.degrees(math.asin(v[2]))
frames = []; labels = {}; cams = {}
y0 = hw.Y_HOOK
for which, hide in (("bracket", ("upper_arm", "under_arm", "motor3", "motor4", "motor_holder_wrist", "wrist_roll_pitch", "motor5", "motor6", "wrist_roll_follower", "moving_jaw")),
                    ("upper_arm", ("under_arm", "motor4", "motor_holder_wrist", "wrist_roll_pitch", "motor5", "motor6", "wrist_roll_follower", "moving_jaw", "bracket", "motor2", "motor_holder_base", "base", "base_motor_holder", "motor1", "waveshare_plate"))):
    o, yd = hw.anchor_frame(S, POSE, which); n = -yd; a_ = np.cross(yd, Z); a_ /= np.linalg.norm(a_)
    if which == "bracket": dv = a_*0.9+Z*0.28+n*0.30
    else:
        Ma = np.array(S["poses"][POSE]["upper_arm"]); aax = Ma[:3, :3]@np.array([0, 1.0, 0]); aax /= np.linalg.norm(aax); back = np.cross(yd, aax); back /= np.linalg.norm(back); dv = back+np.array([0, 0, 0.15])+n*0.25
    P = lambda y: o+yd*hw.mm(y-y0)
    cen = P(-14.0); objs = J.objs(S, POSE, hide=hide)
    L = hw.ANCH[which]["bolt"]; objs.append(hw.m5_button(P(-21.8-38), yd, L))                       # the bolt, shown pushing in from the outer side
    objs.append(hw.arrow(P(-17.0-62), P(-17.0-14), r=0.0024, col=(0.1, 0.4, 0.95)))
    k = f"outer_{which}"; cam = J.cam(cen, *azel(dv), 0.13); cams[k] = cam
    frames.append(dict(out=str(out/f"{k}.png"), cam=cam, objs=objs)); labels[k] = dict(tip=P(-17.0-62).tolist(), collar=P(-17.0).tolist(), head=P(-21.8-38-1.4).tolist())
# 6.7 clearance
R = json.load(open(out/"clearance.json")); p1, p2 = [np.array(x) for x in R["pts"]["b_outer"]]; g = p2-p1; gh = g/np.linalg.norm(g)
o, yd = hw.anchor_frame(S, "clear55", "bracket"); n = -yd; dv = n-(n@gh)*gh+np.array([0, 0, 0.0]); dv = dv/np.linalg.norm(dv)+0.25*Z
hide = ("under_arm", "motor4", "motor_holder_wrist", "wrist_roll_pitch", "motor5", "motor6", "wrist_roll_follower", "moving_jaw")
objs = J.objs(S, "clear55", hide=hide)+hw.pin_stack(S, "clear55", "bracket", 0.0, with_spring_hook=False)+hw.pin_stack(S, "clear55", "upper_arm", 0.0, with_spring_hook=False)
objs.append(hw.line(p1, p2, 0.0007, (0.85, 0.1, 0.1)))
cam = J.cam((p1+p2)/2, *azel(dv), 0.16); cams["clear55"] = cam
frames.append(dict(out=str(out/"clear55.png"), cam=cam, objs=objs)); labels["clear55"] = dict(gap=((p1+p2)/2).tolist(), p1=p1.tolist(), p2=p2.tolist())
json.dump(dict(res=[1400, 1400], transparent=True, frames=frames), open(out/"m6c_job.json", "w")); json.dump(labels, open(out/"m6c_labels.json", "w")); json.dump(cams, open(out/"m6c_cams.json", "w")); print("ok")
