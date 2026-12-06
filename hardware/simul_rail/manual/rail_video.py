"""Explainer video of the rail build: shot definitions (baked keyframes, 10 unique fps shown 2-3 times = 25 fps) -> Blender frame jobs (bl_video.py) -> ffmpeg.
  python rail_video.py jobs <workdir>          write shot job json chunks (<=90 frames each) and shots.json
  python rail_video.py assemble <workdir> <out.mp4>   (after the frames are rendered; encodes per shot, deletes frames)"""
import json, sys, math, pathlib, subprocess, shutil
import numpy as np
import rail_common as R
from rail_common import objs, cam, pbox, pcyl, parrow, pdisc, PARTS, C
FPS = 10
XC = C["XC"]; BX = C["BRACKET_X"]; CXR = C["CARRIAGE_X"]


def sm(x): x = min(max(x, 0.0), 1.0); return x*x*(3-2*x)


def lerp_cam(keys, t):
    if t <= keys[0][0]: return keys[0][1]
    for (t0, a), (t1, b) in zip(keys, keys[1:]):
        if t <= t1:
            u = sm((t-t0)/max(t1-t0, 1e-9)); return dict(target=[x+(y-x)*u for x, y in zip(a["target"], b["target"])], az=a["az"]+(b["az"]-a["az"])*u, el=a["el"]+(b["el"]-a["el"])*u, ortho=a["ortho"]+(b["ortho"]-a["ortho"])*u, dist=3.0)
    return keys[-1][1]


class Shot:
    def __init__(s, name, dur, ob, events, camkeys, caption, hold=1.5): s.name, s.dur, s.ob, s.events, s.camkeys, s.caption, s.hold = name, dur+hold, ob, events, camkeys, caption, hold

    def frames(s, outdir):
        n = int(math.ceil(s.dur*FPS)); fr = []
        for i in range(n):
            t = i/FPS; off = {}; hide = []
            for ev in s.events:
                u = (t-ev["t0"])/ev["dur"] if ev["dur"] > 0 else (1.0 if t >= ev["t0"] else 0.0)
                for oid in ev["ids"]:
                    if ev["mode"] == "in":
                        if t < ev["t0"]: hide.append(oid)
                        else: off[oid] = (np.array(ev["vec"])*(1-sm(u))/1000.0).tolist()
                    elif ev["mode"] == "show":
                        if t < ev["t0"]: hide.append(oid)
                    elif ev["mode"] == "path":
                        ks = ev["keys"]; v = np.array(ks[0][1], float)
                        for (ta, va), (tb, vb) in zip(ks, ks[1:]):
                            if t >= ta: v = np.array(va)+(np.array(vb)-np.array(va))*sm((t-ta)/max(tb-ta, 1e-9)) if t <= tb else np.array(vb)
                        off[oid] = (v/1000.0).tolist()
            fr.append(dict(out=str(outdir/f"f{i:04d}.png"), cam=lerp_cam(s.camkeys, t), off={k: [x for x in v] for k, v in off.items()}, hide=hide))
        return fr


def g(*names): return [k for k in PARTS if any(k.startswith(n) for n in names)]


planks = g("plank_"); xr = g("xrail_"); inserts = g("insert_"); brackets = g("bracket_"); bolts = g("bolt_"); tnuts = g("tnut_")
SHOTS = []
Z = (0, 0, 1)
# 1 deck
ev = [dict(ids=[p], mode="in", t0=0.5+0.28*i, dur=1.2, vec=(0, 0, 220)) for i, p in enumerate(planks)]
SHOTS.append(Shot("deck", 0.5+0.28*13+1.2+0.5, objs(planks+xr), ev, [(0, cam((1524, 0, -30), -38, 30, 3.9))], "Bag 1: 14 straight 2x4 planks flat on 8 cross rails, screwed down, flattened"))
# 2 marks + holes + inserts
marks = [pbox([XC, 0, 0.3], [2620, 2.5, 0.6], R.BLUE, "m_centre")]+[pbox([XC, s*40, 0.3], [2620, 1.2, 0.5], R.BLUE, f"m_edge{s}") for s in (-1, 1)]
disc_m = [pdisc([x, s*57], 7, R.BLUE) for x in BX for s in (-1, 1)]
for i, o in enumerate(disc_m): o["name"] = f"m_pt{i}"
holes = [pdisc([x, s*57], 5.5, R.DARKC, 0.5, 0.4) for x in BX for s in (-1, 1)]
ids_all = []
for i, o in enumerate(marks+disc_m+holes): o["id"] = f"mk{i}"; ids_all.append(o["id"])
ob = objs(planks+xr+inserts)+marks+disc_m+holes
ev = [dict(ids=["mk0"], mode="show", t0=0.5, dur=0), dict(ids=["mk1", "mk2"], mode="show", t0=1.2, dur=0)]+[dict(ids=[f"mk{3+i}"], mode="show", t0=2.0+0.12*i, dur=0) for i in range(12)]
ev += [dict(ids=[f"mk{15+i}"], mode="show", t0=4.6+0.1*i, dur=0) for i in range(12)]
ev += [dict(ids=[k], mode="in", t0=6.4+0.12*i, dur=1.0, vec=(0, 0, 70)) for i, k in enumerate(sorted(inserts))]
SHOTS.append(Shot("marks", 6.4+0.12*24+1.0+0.5, ob, ev, [(0, cam((XC, 0, 0), -45, 40, 3.2)), (3.0, cam((830, 0, 10), -42, 40, 1.6))], "Bag 1: chalk the centre line, mark 12 spots 57 mm off it, drill, screw in the M8 inserts"))
# 3 beam
base_ids = planks+xr+inserts
ev = [dict(ids=["beam_A"], mode="in", t0=0.5, dur=1.6, vec=(-120, 0, 160)), dict(ids=["beam_B"], mode="in", t0=1.2, dur=1.6, vec=(120, 0, 160)), dict(ids=["joint_plate_L", "joint_plate_R"], mode="in", t0=3.2, dur=1.4, vec=(0, 0, 90))]
ev += [dict(ids=[b], mode="in", t0=5.0+0.12*i, dur=0.9, vec=(0, 0, 70)) for i, b in enumerate(sorted(brackets)+sorted(tnuts))]
ev += [dict(ids=[b], mode="in", t0=8.6+0.1*i, dur=0.8, vec=(0, 0, 60)) for i, b in enumerate(sorted(bolts))]
SHOTS.append(Shot("beam", 8.6+0.1*24+0.8+0.5, objs(base_ids+["beam_A", "beam_B", "joint_plate_L", "joint_plate_R"]+brackets+tnuts+bolts), ev, [(0, cam((XC, 0, 20), -36, 30, 3.2)), (4.0, cam((1100, 0, 20), -36, 30, 1.8))], "Bag 2: 4080 beam in two halves, 12 brackets, bolted to the inserts, shimmed straight"))
# 4 rails and carriage
rails = g("rail"); blocks = g("block_")
ev = [dict(ids=[k], mode="in", t0=0.5+0.5*i, dur=1.2, vec=(0, 0, 100)) for i, k in enumerate(sorted(rails))]
ev += [dict(ids=blocks, mode="in", t0=4.6, dur=1.2, vec=(0, 0, 60)), dict(ids=["plate", "plate_screws"], mode="in", t0=6.2, dur=1.4, vec=(0, 0, 140))]
SHOTS.append(Shot("rails", 6.2+1.4+0.5, objs(base_ids+["beam_A", "beam_B", "joint_plate_L", "joint_plate_R"]+brackets+tnuts+bolts+rails+blocks+["plate", "plate_screws"]), ev, [(0, cam((XC, 0, 30), -36, 30, 3.0)), (4.4, cam((CXR, 0, 40), -36, 30, 1.2))], "Bags 3 and 4: two MGN15 rails, parallel to 0.05 mm, four blocks and the carriage plate"))
# 5 drive
drv = ["motor_mount", "motor", "motor_shaft_pulley", "idler_bracket_A", "idler_bracket_B", "idler_pulley_A", "idler_pulley_B", "belt_post_L", "belt_post_R", "belt_clamp_L", "belt_clamp_R", "belt"]
ev = [dict(ids=["motor_mount"], mode="in", t0=0.5, dur=1.2, vec=(0, 0, 80)), dict(ids=["motor"], mode="in", t0=1.8, dur=1.2, vec=(0, 0, 120)), dict(ids=["motor_shaft_pulley"], mode="in", t0=3.1, dur=1.0, vec=(0, 0, -40)),
      dict(ids=["idler_bracket_A", "idler_pulley_A", "idler_bracket_B", "idler_pulley_B"], mode="in", t0=4.4, dur=1.4, vec=(0, -60, -20)), dict(ids=["belt_post_L", "belt_post_R"], mode="in", t0=6.2, dur=1.2, vec=(0, 0, 60)),
      dict(ids=["belt_clamp_L", "belt_clamp_R"], mode="in", t0=7.6, dur=1.0, vec=(0, 0, 60)), dict(ids=["belt"], mode="show", t0=9.0, dur=0)]
cbs = base_ids+["beam_A", "beam_B", "joint_plate_L", "joint_plate_R"]+brackets+tnuts+bolts+rails+blocks+["plate", "plate_screws"]
SHOTS.append(Shot("drive", 9.0+1.0, objs(cbs+drv), ev, [(0, cam((CXR-128, -47, 80), -40, 28, 0.9)), (6.0, cam((XC, -47, 50), -45, 28, 3.0))], "Bag 5: motor, drive pulley, two idlers, belt posts and clamps, then the belt"))
# 6 limits and chain
lim = ["switch_L", "switch_R", "flag_L", "flag_R", "bump_L", "bump_R"]; chain = ["chain_channel", "chain_lower", "chain_bend", "chain_upper", "chain_bracket"]
ev = [dict(ids=lim, mode="in", t0=0.5, dur=1.4, vec=(0, -40, 30)), dict(ids=["chain_channel"], mode="in", t0=2.6, dur=1.2, vec=(0, 0, 60)), dict(ids=["chain_lower", "chain_bend"], mode="in", t0=4.2, dur=1.4, vec=(0, 0, 80)), dict(ids=["chain_upper", "chain_bracket"], mode="in", t0=6.0, dur=1.4, vec=(0, 0, 80))]
SHOTS.append(Shot("limits", 7.4, objs(cbs+drv+lim+chain), ev, [(0, cam((2700, -30, 35), -42, 28, 1.0)), (2.4, cam((1800, 50, 30), -38, 34, 2.4))], "Bag 6: end switches and bump stops, then the chain tray and the flat chain on top"))
# 7 power-on: carriage slides along the rails
car = blocks+["plate", "plate_screws", "motor_mount", "motor", "motor_shaft_pulley", "idler_bracket_A", "idler_bracket_B", "idler_pulley_A", "idler_pulley_B", "chain_upper", "chain_bracket"]
ev = [dict(ids=car, mode="path", t0=0, dur=0, keys=[(0, (0, 0, 0)), (1.5, (0, 0, 0)), (4.5, (-1200, 0, 0)), (5.5, (-1200, 0, 0)), (8.5, (0, 0, 0)), (10.0, (0, 0, 0))])]
SHOTS.append(Shot("power", 10.0, objs(base_ids+["beam_A", "beam_B", "joint_plate_L", "joint_plate_R"]+brackets+tnuts+bolts+rails+car+["belt", "belt_post_L", "belt_post_R", "belt_clamp_L", "belt_clamp_R", "switch_L", "switch_R", "chain_channel", "chain_lower", "chain_bend"]), ev, [(0, cam((XC, 0, 30), -36, 30, 3.4))], "Bag 7: power on with no arm, home to the switch, then slide out and back and measure"))


def write_jobs(work):
    work = pathlib.Path(work); (work/"jobs").mkdir(parents=True, exist_ok=True); man = []
    for sh in SHOTS:
        d = work/"frames"/sh.name; fr = sh.frames(d); man.append(dict(name=sh.name, n=len(fr), dur=sh.dur, caption=sh.caption))
        for k in range(0, len(fr), 90):
            json.dump(dict(res=[1920, 1080], line=2.0, freestyle=True, objs=sh.ob, frames=fr[k:k+90]), open(work/"jobs"/f"{sh.name}_{k//90}.json", "w"))
    json.dump(man, open(work/"shots.json", "w"), indent=1); print([(m["name"], m["n"]) for m in man])


if __name__ == "__main__" and sys.argv[1] == "jobs": write_jobs(sys.argv[2])
