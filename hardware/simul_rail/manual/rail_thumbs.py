"""Thumbnail renders for the parts boxes (scene parts and simple tool / hardware icons).  python rail_thumbs.py -> work/thumbs_job.json"""
import json, math
import numpy as np
import rail_common as R
from rail_common import PARTS, pbox, pcyl, objs
import hw
S = R.STEEL


def bolt(L=20, head=13, r=4):
    return [pcyl([0, 0, 0], [0, 0, L], r, S, "shank"), pcyl([0, 0, -5], [0, 0, 0], head/2, S, "head")]


def tool_icons():
    t = {}
    t["screw_deck"] = [pcyl([0, 0, 0], [0, 0, 64], 2.2, S), pcyl([0, 0, 64], [0, 0, 67], 5.0, S)]
    t["straightedge"] = [pbox([0, 0, 0], [300, 20, 4], R.LIGHT)]
    t["feeler"] = [pbox([i*3, i*6, 0], [60, 2, 0.4+0.0*i], (0.75, 0.78, 0.85)) for i in range(-3, 4)]+[pcyl([-40, 0, -4], [-40, 0, 4], 3, S)]
    t["plane"] = [pbox([0, 0, 0], [180, 60, 25], R.ORANGE), pbox([-40, 0, 28], [30, 25, 30], R.DARKC)]
    t["tape"] = [pcyl([0, 0, 0], [0, 0, 18], 40, (0.9, 0.8, 0.2)), pbox([45, 0, 8], [40, 14, 3], (0.9, 0.9, 0.9))]
    t["square"] = [pbox([0, 0, 0], [150, 12, 4], R.LIGHT), pbox([-69, 45, 0], [12, 90, 4], R.DARKC)]
    t["chalk"] = [pcyl([0, 0, 0], [0, 0, 60], 18, R.BLUE), pcyl([0, 0, 60], [0, 0, 64], 6, R.DARKC)]
    t["drill"] = [pbox([0, 0, 0], [60, 40, 110], R.ORANGE), pbox([0, 0, -80], [34, 22, 60], R.DARKC), pcyl([0, 0, -110], [0, 0, -140], 5, S)]
    t["depthstop"] = [pcyl([0, 0, 0], [0, 0, 80], 5.5, (0.75, 0.75, 0.8)), pcyl([0, 0, 50], [0, 0, 62], 9, R.RED)]
    t["hexkey"] = [pcyl([0, 0, 0], [0, 0, 70], 3, S), pcyl([0, 0, 0], [30, 0, 0], 3, S)]
    t["shim"] = [pbox([i*12, 0, 0], [28, 16, 0.5+0.4*(i % 2)], (0.9, 0.8, 0.4)) for i in range(-2, 3)]
    t["level"] = [pbox([0, 0, 0], [300, 36, 26], (0.95, 0.75, 0.2)), pcyl([0, -19, 0], [0, -19, 2], 8, (0.3, 0.9, 0.5))]
    t["rail_screw"] = [pcyl([0, 0, 0], [0, 0, 10], 1.5, S), pcyl([0, 0, 10], [0, 0, 13], 2.7, S), pbox([30, 0, 2], [12, 8, 4], S)]
    t["dial"] = [pcyl([0, 0, 0], [0, 0, 12], 24, R.LIGHT), pcyl([0, 0, 0], [0, 0, -30], 3, S), pbox([-28, 0, -22], [60, 24, 10], R.DARKC)]
    t["file"] = [pbox([0, 0, 0], [200, 22, 4], (0.45, 0.47, 0.5)), pcyl([-100, 0, 0], [-150, 0, 0], 10, R.ORANGE)]
    t["bolt5"] = bolt(30, 8.5, 2.5)+[pbox([0, 0, 38], [8, 8, 5], S)]
    t["insert5"] = [pcyl([0, 0, 0], [0, 0, 10], 4.0, hw.STEEL if False else (0.85, 0.7, 0.3)), pcyl([0, 0, 10], [0, 0, 11.6], 5.5, (0.85, 0.7, 0.3))]
    t["zip"] = [pbox([0, 0, 0], [140, 4, 1.5], (0.1, 0.1, 0.12)), pbox([-60, 0, 2.5], [8, 6, 5], (0.1, 0.1, 0.12))]
    t["depthstop2"] = t["depthstop"]
    return t


SCENE_THUMBS = {"th_plank": ["th_plank"], "th_xrail": ["th_xrail"], "th_beam": ["th_beam"], "th_rail": ["th_rail"], "th_chain": ["th_chain"], "th_belt": ["th_belt"], "th_angle": ["th_angle"],
                "insert": ["insert_0_p"], "bracket": ["bracket_0_p"], "tnut": ["tnut_0_p"], "bolt": ["bolt_0_p"], "joint_plate": ["joint_plate_L"], "block": ["block_0"], "plate": ["plate"],
                "motor": ["motor"], "mount": ["motor_mount"], "pulley": ["motor_shaft_pulley"], "idler": ["idler_bracket_A", "idler_pulley_A"], "belt_clamp": ["belt_clamp_L"], "switch": ["switch_L"], "flag": ["flag_L"], "bump": ["bump_L"],
                "controller": ["controller_box"], "psu": ["psu"]}


def bounds_of(ob_list):
    pts = []
    for o in ob_list:
        if "prim" in o and o["prim"] == "box": c = np.array(o["M"])[:3, 3]; s = np.array(o["size"])/2; pts += [c-s, c+s]
        elif "prim" in o: v = np.array(o["v"]); pts += [v.min(0), v.max(0)]
        else:
            b = np.array(PARTS[o["id"]]["bounds"])/1000.0; pts += [b[0], b[1]]
    pts = np.array(pts); return pts.min(0), pts.max(0)


def build():
    frames = []; ic = tool_icons()
    for k, ids in SCENE_THUMBS.items():
        ob = objs(ids); lo, hi = bounds_of(ob); frames.append((k, ob, lo, hi))
    for k, ob in ic.items():
        for o in ob:
            if "prim" in o and o["prim"] == "box": o["M"] = (np.array(o["M"])).tolist()
        lo, hi = bounds_of(ob); frames.append((k, ob, lo, hi))
    out = []
    for k, ob, lo, hi in frames:
        c = (lo+hi)/2; d = float(np.linalg.norm(hi-lo))*1.15
        out.append(dict(out=str(R.WORK/"thumbs"/f"{k}.png"), res=[360, 360], cam=dict(target=c.tolist(), az=-40, el=30, ortho=max(d, 0.02), dist=3.0), objs=ob))
    return out


if __name__ == "__main__":
    fr = build(); json.dump(dict(res=[360, 360], transparent=True, frames=fr), open(R.WORK/"thumbs_job.json", "w")); print(len(fr), "thumbs")
