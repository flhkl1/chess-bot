"""Explainer video of OPTION A (V-wheels): reuses the Shot machinery of rail_video.py. RAIL_WORK=<workA> python wheel_video.py jobs <workdir>
Original docstring: Explainer video of the rail build: shot definitions (baked keyframes, 10 unique fps shown 2-3 times = 25 fps) -> Blender frame jobs (bl_video.py) -> ffmpeg.
  python rail_video.py jobs <workdir>          write shot job json chunks (<=90 frames each) and shots.json
  python rail_video.py assemble <workdir> <out.mp4>   (after the frames are rendered; encodes per shot, deletes frames)"""
import json, sys, math, pathlib, subprocess, shutil
import numpy as np
import rail_common as R
from rail_common import objs, cam, pbox, pcyl, parrow, pdisc, PARTS, C
FPS = 10
XC = C["XC"]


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


LB = C["LBEAM"]; BR = C["BR_X"]; CX = C["CARRIAGE_X"]; WDX = C["WHEEL_DX"]
planks = g("plank_"); xr = g("xrail_"); inserts = g("insert_"); brackets = g("bracket_"); bolts = g("bolt_"); tnuts = g("tnut_")
beams = g("beam_"); joints = g("joint_"); wheels = g("wheel_"); wbolts = g("wbolt_")
drv = ["servo_cradle", "servo", "servo_hub", "pulley60", "idler_pulley_A", "idler_pulley_B", "idler_bracket_A", "idler_bracket_B", "idler_post_A", "idler_post_B"]
carriage = ["plate"]+wheels+wbolts+drv; stops = g("stop_"); chain = ["chain_channel", "chain_lower", "chain_bend", "chain_upper", "chain_bracket"]
anchors = ["anchor_bar_L", "anchor_bar_R", "belt_clamp_L", "belt_clamp_R"]
deckb = planks+xr; beamset = beams+joints+brackets+tnuts+bolts
SHOTS = []
TRAYX = [350.0, 750.0, 1150.0, 1550.0, 1950.0, 2350.0]
# 1 marks, holes, inserts (the deck shot of the B video is reused: the deck did not change)
marks = [pbox([XC, 0, 0.3], [2620, 2.5, 0.6], R.BLUE, "m_c")]+[pbox([XC, s*(LB+10), 0.3], [2620, 1.2, 0.5], R.BLUE, f"m_o{s}") for s in (-1, 1)]+[pbox([XC, s*(LB-10), 0.3], [2620, 1.2, 0.5], R.BLUE, f"m_i{s}") for s in (-1, 1)]
pts = [pdisc([x, s*80], 6, R.BLUE) for x in BR for s in (-1, 1)]+[pdisc([x, 100], 6, R.RED) for x in TRAYX]
hls = [pdisc([x, s*80], 3.5, R.DARKC, 0.5, 0.4) for x in BR for s in (-1, 1)]+[pdisc([x, 100], 3.5, R.DARKC, 0.5, 0.4) for x in TRAYX]
for i, o in enumerate(marks+pts+hls): o["id"] = f"mk{i}"
ob = objs(deckb+inserts)+marks+pts+hls; nm, npt = len(marks), len(pts)
ev = [dict(ids=["mk0"], mode="show", t0=0.5, dur=0), dict(ids=[f"mk{i}" for i in range(1, nm)], mode="show", t0=1.2, dur=0)]+[dict(ids=[f"mk{nm+i}"], mode="show", t0=2.0+0.1*i, dur=0) for i in range(npt)]
ev += [dict(ids=[f"mk{nm+npt+i}"], mode="show", t0=4.8+0.08*i, dur=0) for i in range(len(hls))]+[dict(ids=[k], mode="in", t0=7.0+0.1*i, dur=0.9, vec=(0, 0, 60)) for i, k in enumerate(sorted(inserts))]
SHOTS.append(Shot("marks", 7.0+0.1*24+0.9+0.4, ob, ev, [(0, cam((XC, 0, 0), -45, 40, 3.2)), (3.0, cam((830, 0, 10), -42, 40, 1.6))], "Bag 1: chalk the beam lines, mark 18 + 6 spots, drill 7 mm, screw in the M5 inserts"))
# 2 beams
ev = [dict(ids=[b], mode="in", t0=0.4+0.5*i, dur=1.0, vec=(0, 0, 150)) for i, b in enumerate(sorted(beams))]
ev += [dict(ids=[j], mode="in", t0=3.8+0.3*i, dur=1.0, vec=(0, 60*(1 if "P" in j else -1), 0)) for i, j in enumerate(sorted(joints))]
ev += [dict(ids=[b], mode="in", t0=5.4+0.07*i, dur=0.8, vec=(0, 40*(1 if "P" in b else -1), 40)) for i, b in enumerate(sorted(brackets)+sorted(tnuts)+sorted(bolts))]
SHOTS.append(Shot("beam", 5.4+0.07*54+0.8+0.4, objs(deckb+inserts+beams+joints+brackets+tnuts+bolts), ev, [(0, cam((XC, 0, 20), -36, 30, 3.2)), (3.6, cam((1100, 30, 20), -36, 30, 1.8))], "Bag 2: two V-slot beams 100 mm apart, joined, bolted to the inserts, shimmed straight"))
# 3 plate, 18 wheels, carriage lowered onto the beams
car_eq = ["plate"]+wheels+wbolts
ev = [dict(ids=["plate"], mode="in", t0=0.4, dur=1.2, vec=(0, 0, 120))]
ev += [dict(ids=[w, "wbolt_"+w[6:]], mode="in", t0=2.0+0.14*i, dur=0.7, vec=(0, 0, -50)) for i, w in enumerate(sorted(wheels))]
ev += [dict(ids=car_eq, mode="path", t0=0, dur=0, keys=[(0, (0, 0, 0)), (6.0, (0, 0, 0)), (6.1, (0, 0, 130)), (7.8, (0, 0, 0))])]
SHOTS.append(Shot("wheels", 8.6, objs(deckb+inserts+beams+joints+brackets+tnuts+bolts+car_eq), ev, [(0, cam((CX-40, 0, 40), -40, 28, 0.7)), (6.0, cam((CX, 0, 40), -36, 28, 1.2))], "Bags 3 and 4: plate, 18 V-wheels and eccentrics, then the carriage onto the beams and the preload"))
# 4 drive
ev = [dict(ids=["servo_cradle"], mode="in", t0=0.4, dur=1.0, vec=(0, 0, 70)), dict(ids=["servo"], mode="in", t0=1.6, dur=1.2, vec=(0, 0, 90)), dict(ids=["servo_hub", "pulley60"], mode="in", t0=3.0, dur=1.2, vec=(0, 0, -70)),
      dict(ids=["idler_bracket_A", "idler_pulley_A", "idler_post_A", "idler_bracket_B", "idler_pulley_B", "idler_post_B"], mode="in", t0=4.6, dur=1.3, vec=(0, 0, -40)),
      dict(ids=["anchor_bar_L", "anchor_bar_R"], mode="in", t0=6.4, dur=1.0, vec=(0, 0, 60)), dict(ids=["belt_clamp_L", "belt_clamp_R"], mode="in", t0=7.7, dur=1.0, vec=(0, 0, 60)), dict(ids=["belt"], mode="show", t0=9.0, dur=0)]
SHOTS.append(Shot("drive", 10.0, objs(deckb+beams+joints+brackets+tnuts+bolts+car_eq+drv+anchors+["belt"]), ev, [(0, cam((CX-110, 0, 45), -40, 22, 0.55)), (6.0, cam((XC, 0, 40), -42, 28, 3.0))], "Bag 5: servo, hub and 60T pulley on the plate, two idlers, anchor bars, clamps, the belt"))
# 5 hard stops and chain
ev = [dict(ids=stops, mode="in", t0=0.5, dur=1.2, vec=(0, 0, 60)), dict(ids=["chain_channel"], mode="in", t0=2.4, dur=1.2, vec=(0, 0, 60)), dict(ids=["chain_lower", "chain_bend"], mode="in", t0=4.0, dur=1.4, vec=(0, 0, 80)), dict(ids=["chain_upper", "chain_bracket"], mode="in", t0=5.8, dur=1.4, vec=(0, 0, 80))]
SHOTS.append(Shot("stops", 7.8, objs(deckb+beams+joints+brackets+tnuts+bolts+carriage+anchors+["belt"]+stops+chain), ev, [(0, cam((2780, 0, 40), -42, 26, 0.9)), (2.4, cam((1800, 60, 30), -38, 34, 2.4))], "Bag 6: rubber hard stops on both beams, then the chain tray and the flat chain on top"))
# 6 power-on: home against the stop, then slide out and back
car = carriage+["chain_upper", "chain_bracket"]
HOME, FAR = -(CX-382.0), 864.0
ev = [dict(ids=car, mode="path", t0=0, dur=0, keys=[(0, (0, 0, 0)), (1.0, (0, 0, 0)), (4.5, (HOME+25, 0, 0)), (6.5, (HOME, 0, 0)), (7.5, (HOME, 0, 0)), (8.2, (HOME+10, 0, 0)), (10.5, (HOME+10, 0, 0)), (14.0, (FAR, 0, 0)), (15.0, (FAR, 0, 0)), (19.0, (0, 0, 0)), (20.0, (0, 0, 0))])]
SHOTS.append(Shot("power", 20.0, objs(deckb+beams+joints+brackets+tnuts+bolts+car+anchors+["belt"]+stops+["chain_channel", "chain_lower", "chain_bend"]), ev, [(0, cam((XC, 0, 30), -36, 30, 3.4))], "Bag 7: home against the hard stop, back off 10 mm, then slide out and back and measure"))


def write_jobs(work):
    work = pathlib.Path(work); (work/"jobs").mkdir(parents=True, exist_ok=True); man = []
    for sh in SHOTS:
        d = work/"frames"/sh.name; fr = sh.frames(d); man.append(dict(name=sh.name, n=len(fr), dur=sh.dur, caption=sh.caption))
        for k in range(0, len(fr), 90):
            json.dump(dict(res=[1920, 1080], line=2.0, freestyle=True, objs=sh.ob, frames=fr[k:k+90]), open(work/"jobs"/f"{sh.name}_{k//90}.json", "w"))
    json.dump(man, open(work/"shots.json", "w"), indent=1); print([(m["name"], m["n"]) for m in man])


if __name__ == "__main__" and sys.argv[1] == "jobs": write_jobs(sys.argv[2])
