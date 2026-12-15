"""Step renders + thumbnails + step metadata of the option A (V-wheel) manual.  RAIL_WORK=<workA> python wheel_steps.py -> steps_job.json, thumbs_job.json, steps_meta.json"""
import json, math
import numpy as np
import rail_common as R
from rail_common import objs, cam, pbox, pcyl, parrow, pline, pdisc, PARTS, C
import rail_thumbs as TH0

XC = C["XC"]; BR = C["BR_X"]; CX = C["CARRIAGE_X"]; LB = C["LBEAM"]; J = C["JOINTS"]; WDX = C["WHEEL_DX"]
pk = [k for k in PARTS if k.startswith("plank_")]; xr = [k for k in PARTS if k.startswith("xrail_")]
beams = [k for k in PARTS if k.startswith("beam_")]; joints = [k for k in PARTS if k.startswith("joint_")]
inserts = [k for k in PARTS if k.startswith("insert_")]; brk = [k for k in PARTS if k.startswith("bracket_")]
bolts = [k for k in PARTS if k.startswith("bolt_")]; tnuts = [k for k in PARTS if k.startswith("tnut_")]
wheels = [k for k in PARTS if k.startswith("wheel_")]; wbolts = [k for k in PARTS if k.startswith("wbolt_")]
drive = ["servo_cradle", "servo", "servo_hub", "pulley60", "idler_pulley_A", "idler_pulley_B", "idler_bracket_A", "idler_bracket_B", "idler_post_A", "idler_post_B"]
carriage = ["plate"]+wheels+wbolts+drive
stops = [k for k in PARTS if k.startswith("stop_")]; chain = ["chain_channel", "chain_lower", "chain_bend", "chain_upper", "chain_bracket"]
deck = pk+xr
STEPS = []


def step(sid, bag, title, caption, notes, parts, ids, off=None, extra=None, cm=None, labels=(), col=None):
    STEPS.append(dict(id=sid, bag=bag, title=title, caption=caption, notes=notes, parts=parts, ids=ids, off=off or {}, extra=extra or [], cam=cm, labels=list(labels), col=col or {}))


def lab(p_mm, text, dx=0, dy=-120, color=None): return dict(p=[v/1000.0 for v in p_mm], t=text, dx=dx, dy=dy, **({"color": color} if color else {}))


B1 = "Bag 1 · The 2x4 deck"
step("1.2", B1, "Cross rails and planks", "Planks flat on 8 cross rails on edge, 2 screws at every crossing.",
     ["Planks flat, long side along the 3 m length, tight together; alternate which way the growth rings bow.", "2 pre-drilled screws (#8 x 2-1/2 in) at every crossing, from the middle rail outward.", "Rest the deck on supports under every cross rail."],
     [("th_plank", "plank, 2x4x10 ft", 14), ("th_xrail", "cross rail, 1246 mm", 8), ("screw_deck", "deck screw #8 x 2-1/2 in", 250)], deck, cm=cam((1524, 0, -30), -38, 30, 4.0))
step("1.3", B1, "Flat enough", "Straightedge across the planks: plane the high spots, 0.5 mm at most.",
     ["Check every 400 mm along the two beam lines and across the 200 mm band between and beside them.", "The beams carry the straightness; the deck only has to be flat to about 0.5 mm under the beam feet (shims, page 2.3).", "Wood moves with humidity: look again after a week."],
     [("straightedge", "straightedge 1.5 to 2 m", 1), ("feeler", "feeler gauges", 1), ("plane", "hand plane or sander", 1)], deck,
     extra=[pbox([300, 0, 3], [22, 1240, 6], R.STEEL, "straightedge"), pbox([300, 40, 0.5], [30, 4, 1], R.RED, "gap")], cm=cam((300, 0, 0), -50, 35, 1.3), labels=[lab([300, 40, 3], "high spot: plane it", 160, -90, (215, 35, 35))])
CHAINX = [490.0, 510.0]; YB = 42.0          # bracket inserts 42 mm off the beam line (inner feet); chain-end inserts at y = -25.5
marks = [pbox([XC, 0, 0.3], [2620, 2.5, 0.6], R.BLUE, "centre")]+[pbox([XC, s*(LB+10), 0.3], [2620, 1.2, 0.5], R.BLUE, "e") for s in (-1, 1)]+[pbox([XC, s*(LB-10), 0.3], [2620, 1.2, 0.5], R.BLUE, "e") for s in (-1, 1)]
step("1.4", B1, "Mark the beam lines", "Chalk the seam, the beam edges, then 18 + 2 insert marks.",
     ["Beam line = the SEAM between planks 6 and 7. Beams at 60 mm either side: inner faces 100 mm apart, outer faces 140 mm. Nothing is marked outside the beams: the boards' side stays clear.", "Bracket marks 42 mm off the line (inside the gap, under the bracket feet) at x = 270, 590, 910, 1230, 1550, 1870, 2190, 2510, 2790 mm, both sides (18); chain-end marks at x = 490 and 510, y = -25.5 (2).", "Every mark at least 16 mm from a plank edge (the nearest is 42 mm) and 40 mm from a plank end."],
     [("tape", "tape measure", 1), ("square", "combination square", 1), ("chalk", "chalk line, pencil", 1)], deck,
     extra=marks+[pdisc([x, s*YB], 6, R.BLUE) for x in BR for s in (-1, 1)]+[pdisc([x, -25.5], 6, R.RED) for x in CHAINX], cm=cam((700, 20, 0), -45, 42, 1.5),
     labels=[lab([500, 0, 0.5], "seam = beam line", -260, -110), lab([590, 42, 0.5], "bracket mark, 42 mm off the line", 150, -150), lab([490, -25.5, 0.5], "chain end marks (red)", -240, 100, (215, 35, 35))])
step("1.5", B1, "Drill the pilot holes", "Drill each mark square to the deck: 7 mm, 12 mm deep (test on scrap).",
     ["Pilot hole 7 mm for the M5x10 inserts (typical for this kind of insert: test a scrap of the same 2x4 first), depth 12 mm.", "Tape a flag on the bit as a depth stop; drill square (guide block).", "20 holes: 18 bracket marks, 2 chain-end marks."],
     [("drill", "drill + 7 mm brad-point bit", 1), ("depthstop", "depth flag", 1)], deck,
     extra=[pdisc([x, s*YB], 3.5, R.DARKC, 0.5, 0.4) for x in BR for s in (-1, 1)]+[pdisc([x, -25.5], 3.5, R.DARKC, 0.5, 0.4) for x in CHAINX]+[pcyl([590, YB, 130], [590, YB, 50], 14, R.STEEL, "drill_body"), pcyl([590, YB, 50], [590, YB, 8], 3.5, (0.7, 0.7, 0.75), "bit"), pbox([590, YB, 190], [60, 40, 40], R.ORANGE, "drill_handle")],
     cm=cam((590, YB, 40), -40, 38, 0.5), labels=[lab([590, YB, 8], "7 mm, 12 mm deep", 190, 40)])
step("1.6", B1, "Screw in the inserts", "Hex key turns each insert in until its flange sits flat.",
     ["Hex key 4 mm (check the socket); stop when the flange touches, do not crush it.", "Hole too loose and the insert spins? Epoxy it or take the next size down.", "Proof test one: M5 bolt in, hang 20 kg: it must not move."],
     [("insert5", "M5x10 insert", 20), ("hexkey", "hex key 4 mm", 1)], deck+inserts, off={k: (0, 0, 40) for k in inserts},
     extra=[pcyl([590, YB, 110], [590, YB, 60], 2.5, R.STEEL, "key_long"), pcyl([590, YB, 110], [590, YB+30, 110], 2.5, R.STEEL, "key_short")], cm=cam((830, 0, 25), -40, 36, 1.5), labels=[lab([590, YB, 40], "insert, flange up", -170, -120)])

B2 = "Bag 2 · The two beams"
P0 = [f"bracket_P{k}" for k in range(3)]; T0 = [f"tnut_P{k}" for k in range(3)]; BO0 = [f"bolt_P{k}" for k in range(3)]
step("2.1", B2, "Brackets on the beam pieces", "T-nut in the INNER lower slot, bracket on the inner face, foot into the gap.",
     ["Slide an M5 T-nut into the INNER lower slot (z = 10 mm) from the end; the bracket's 20 mm upright leg lies against the inner face, its 15 mm foot points INTO the gap: nothing sticks out on the boards' side.", "9 brackets per beam line: each of the three pieces takes the brackets that fall on it (marks on page 1.4). The wheels run in the UPPER inner slot (z = 30): the leg stops at z = 20, leave that slot clean.", "Joint plates go on the OUTER upper slot (page 2.2)."],
     [("th_beam", "2040 V-slot, 1000 / 620 mm", 6), ("bracket", "20 x 20 L-bracket", 18), ("tnut", "M5 T-nut", 18), ("bolt5", "M5x10 bolt", 18)],
     ["beam_P0"]+P0+T0+BO0, off={**{k: (0, -55, 0) for k in P0}, **{k: (0, -25, 0) for k in T0}, **{k: (0, -55, 30) for k in BO0}}, cm=cam((600, 30, 20), -35, 32, 1.1))
step("2.2", B2, "Join the pieces", "One plate per joint, OUTER upper slot; inner faces flush to 0.05 mm.",
     ["File both end faces square. Lay a straightedge along the INNER faces and press both pieces against it while you tighten the plate: the wheels cross this joint 18 times per move.", "Check with a feeler on the inner face: step 0.05 mm or less, gap 0.1 mm or less.", "Joints: +y line at x = 1214 and 2214 mm, -y line at x = 834 and 1834 mm (staggered 380 mm: no joint pair across from each other)."],
     [("joint_plate", "straight joining plate", 4), ("tnut", "M5 T-nut", 8), ("bolt5", "M5x10 bolt", 8), ("straightedge", "straightedge", 1)],
     ["beam_P0", "beam_P1", "joint_P0"], off={"beam_P1": (45, 0, 0), "joint_P0": (0, 45, 0)}, extra=[parrow([1170, LB+45, 30], [1170, LB+14, 30], R.BLUE, 3)], cm=cam((1214, 40, 22), -35, 32, 0.5))
spacers = [pbox([x, 0, 20], [14, 100, 40], (0.9, 0.8, 0.4), "gauge") for x in (500, 1150)]
step("2.3", B2, "Bolt down, shim, check the gap", "Beams on the brackets: inner faces exactly 100 mm apart, straight, level.",
     ["Lay both lines on the marks, bracket feet over the inserts, M5x10 bolts finger-tight. Put a 100.0 mm gauge block (wood or aluminium) between the inner faces every 500 mm and tighten with the block in place.", "Straightedge on each inner face: 0.2 mm or less over any 1 m; level across both beam tops within 0.2 mm. Shim a bracket foot with 0.5 / 0.1 mm plastic where the feeler goes.", "Tighten from the middle outward in 3 passes; check the gap again at both ends (the wheel preload takes up 0.2 mm, no more)."],
     [("shim", "shims 0.5 / 0.1 mm", 1), ("straightedge", "straightedge", 1), ("level", "level", 1)],
     deck+beams+joints+brk+bolts+tnuts+inserts, extra=spacers, cm=cam((900, 0, 20), -38, 32, 1.5))

B3 = "Bag 3 · Carriage plate and wheels"
step("3.2", B3, "Wheels on the plate", "Bolt, eccentric, standoff, wheel, nut: 18 times.",
     ["From the top: M5 bolt head, plate, eccentric spacer (6 mm, flat side out), standoff 15 mm, wheel (V groove outward), nylon-lock nut: wheel centre at z = 30 above the deck. The +y beam gets the +y row, the -y beam the -y row.", "Leave the nuts snug, not tight: the eccentric is set on the beams (page 4.2). The wheel must still turn freely by finger.", "Wheel axles are M5: that bolt's sideways stiffness is the first limit of the whole design (0.7 N/um at this height)."],
     [("wheel", "V-wheel 24 mm", 18), ("eccentric", "eccentric spacer", 18), ("wbolt", "M5x60 + standoff + nut", 18), ("plate", "plate 300 x 140", 1)],
     ["plate"]+wheels+wbolts, off={**{f"wheel_P{i}": (0, 0, -35) for i in (0, 1)}, **{f"wbolt_P{i}": (0, 0, 40) for i in (0, 1)}}, cm=cam((CX-70, 40, 40), -40, 28, 0.55))
B4 = "Bag 4 · Carriage on the beams"
beamall = beams+joints
step("4.1", B4, "Lower the carriage onto the beams", "Lower the plate between the beams: 18 wheels into the grooves.",
     ["Back off all 18 eccentrics so that the wheels are 1 mm narrower than the gap. Lower the plate straight down between the beams; the wheel rims enter the side grooves (z = 30).", "Then turn each eccentric until its wheel just touches the groove; the plate must not touch the beam tops (16 mm clearance).", "Do this on the home end, where the stop posts are not yet fitted (page 6.1)."],
     [("plate", "carriage with 18 wheels", 1)], beamall+carriage, off={k: (0, 0, 90) for k in carriage}, extra=[parrow([CX, 0, 140], [CX, 0, 80], R.BLUE, 4)], cm=cam((CX-30, 0, 55), -36, 28, 0.9))
step("4.2", B4, "Preload the wheels", "Turn each eccentric to a firm finger pinch, then lock the nut.",
     ["Target the preload the bench test chose (default 40 N sideways per wheel: unload 34 N.m, swing at 44 percent, stall 85 percent): a wheel you can stop with one fingertip is too loose, one you cannot turn is too tight. Tighten the nut with the eccentric held still.", "Wheels in pairs across the carriage: adjust left and right of the same x together so the plate stays centred between the beams.", "Hold-down check: lift one side of the plate by hand: it must stay down and rock less than 0.2 mm."],
     [("hexkey", "hex key 3 mm, 8 mm spanner", 1), ("dial", "dial indicator", 1)], beamall+["plate"]+wheels+wbolts, off={"plate": (0, 0, 70)},
     extra=[parrow([CX-100, LB-35, 80], [CX-100, LB-28, 40], R.BLUE, 2.5)], cm=cam((CX-100, LB-20, 35), -40, 38, 0.32), labels=[lab([CX-100, LB-12, 56], "eccentric: turn to press the wheel in", 160, -110)])
step("4.3", B4, "Roll it over every joint", "Push it along the whole beam: no click, no stiff spot.",
     ["Move it by hand end to end twice. A click at a joint means a step larger than 0.05 mm: loosen that joint's plate, re-press against the straightedge (page 2.2).", "A stiff spot means a gap that is not 100.0 mm at that x: re-shim the brackets (page 2.3).", "Dial indicator on the plate edge, on the deck: the plate must not rise or sink more than 0.1 mm along the stroke."],
     [("dial", "dial indicator", 1)], deck+beamall+brk+carriage, extra=[pcyl([CX+40, 90, 120], [CX+40, 90, 66], 3, R.STEEL, "dial_stem"), pcyl([CX+40, 90, 120], [CX+40, 90, 150], 22, R.LIGHT, "dial"), parrow([CX+160, 0, 90], [CX+260, 0, 90], R.BLUE, 4)], cm=cam((CX, 40, 40), -38, 30, 1.2))
B5 = "Bag 5 · Belt drive (STS3215)"
step("5.1", B5, "Servo and pulley hub", "Cradle on the plate, servo in it, hub on the horn, 60T pulley on the stub.",
     ["Print servo_cradle and pulley_hub FIRST and fit them to the real servo and horn: the pockets and the 4-hole pattern are PLACEHOLDERS (page 5.0).", "Cradle on the plate top with 4 x M3 x 12; servo in the pocket with its shaft through the plate hole, 2 zip ties; hub on the horn; pulley on the stub, grub screw on the flat.", "The servo gets ID 7 on the arm's bus before it goes on the plate (page 7.1)."],
     [("servo", "STS3215 servo", 1), ("cradle", "servo_cradle (printed)", 1), ("hub", "pulley_hub (printed)", 1), ("pulley60", "GT2 60T pulley", 1)],
     beamall+["plate", "servo_cradle", "servo", "servo_hub", "pulley60"], off={"servo": (0, 0, 70), "servo_cradle": (0, 0, 30), "servo_hub": (0, 0, -30), "pulley60": (0, 0, -60)}, cm=cam((CX-110, 0, 40), -40, 24, 0.42))
step("5.2", B5, "Two idlers", "Idler brackets under the plate, one each side of the pulley.",
     ["Print idler_bracket x2. Bracket on the plate underside with 2 x M4 + nylon-lock nuts (drill through the printed part as the template); M5 shaft, idler pulley 16 mm OD.", "Idler A and B stand 32 mm either side of the 60T pulley, 14 mm off its line: the belt wraps the big pulley about 150 degrees (25 teeth, page 5.4).", "Belt level z = 36 mm (pulley z 32 to 40): below the beam tops (40) and the plate underside (56)."],
     [("idler", "idler bracket + 16 mm idler", 2), ("bolt5", "M5 shaft + nut", 2)],
     beamall+["plate", "servo_cradle", "servo", "servo_hub", "pulley60", "idler_bracket_A", "idler_bracket_B", "idler_pulley_A", "idler_pulley_B", "idler_post_A", "idler_post_B"], off={"idler_bracket_A": (0, 0, -35), "idler_bracket_B": (0, 0, -35), "idler_pulley_A": (0, 0, -40), "idler_pulley_B": (0, 0, -40), "idler_post_A": (0, 0, -40), "idler_post_B": (0, 0, -40)}, cm=cam((CX-110, 0, 40), -40, 14, 0.4))
step("5.3", B5, "Anchor bars and belt clamps", "A flat bar across the two beam tops at each end, a clamp under it at y = +17.",
     ["Anchor bar 20 x 3 x 130 mm across both beam top slots (M5 T-nut each end), at x = 250 (home end) and x = 2768 (far end). Printed belt clamp on the bar, tooth-side pocket up, 2 x M3.", "The belt runs from the left clamp through the idler/pulley S-bend to the right clamp; belt level z = 36 (the clamp hangs under the bar).", "Cut the belt to length LAST, leaving 100 mm of tail at each clamp."],
     [("th_angle", "anchor bar 20 x 3 x 130", 2), ("belt_clamp", "belt clamp (printed)", 2), ("th_belt", "GT2 belt 6 mm, 2.9 m", 1)],
     beamall+["anchor_bar_L", "belt_clamp_L", "belt"], off={"belt_clamp_L": (0, 0, 40)}, cm=cam((420, 0, 40), -38, 30, 0.7))
B6 = "Bag 6 · Hard stops and cables"
FAR = 864.0
step("6.1", B6, "Hard stops (homing stops here)", "Rubber bumper posts in the top slot of both beams, one pair at each end.",
     ["M5x30 bolt in a T-nut in the beam's TOP slot, rubber bumper on the shank at plate-edge height (z 56 to 62). Post at x = 226 (home) and 2822 (far end), both beams.", "The homing runs the plate into the home posts at low torque and low speed (page 7.2): they must take 30 N without moving; use thread-lock.", "No electronic limit switches in this variant."],
     [("stop", "bumper post (M5x30 + rubber)", 4), ("tnut", "M5 T-nut", 4)],
     beamall+carriage+["anchor_bar_R", "belt_clamp_R", "belt"]+stops, off={**{k: (FAR, 0, 0) for k in carriage}, **{k: (0, 0, 50) for k in stops if k.startswith("stop_R")}}, cm=cam((2680, 0, 45), -42, 26, 0.75))
step("6.2", B6, "Chain in the gap, R28", "Ground run under the plate, moving run ahead of it.",
     ["igus energy chain 09.10.028.0 (inner 10 x 15, R28; or E2.15.10.028.0), lying FLAT on the deck BETWEEN the beams at y = -20: fixed end plate + 2 inserts at x = 490 and 510, ground run forward under the plate (chain top z = 22 assumed from hi 15 + walls; the pulley and hub are at z 32 and up: 10 mm margin; the wheel nuts, z 22 and up, are at |y| 33.5 and more, 2.5 mm beside the chain), the bend ahead of the plate, the moving run back to the plate's FRONT edge at z = 56 to 78.", "Heights: under the plate 0 to 32 mm free over the chain (budget: chain 29 mm or less for a 3 mm margin); ahead of the plate the stack is 78 mm tall (centre-line R28; about 94 mm if R28 is the inner radius). The brackets' feet end 35 mm from the line, the chain edge at 31: no ramps needed.", "Chain 2.4 m. Cycle life: about 5 x 10^4 carriage moves in 1000 games: drag-chain-rated cables only (page 6.2a). The boards' near edge stays at 75 mm."],
     [("th_chain", "mini chain 10 x 15, R28, 2.4 m", 1), ("insert5", "M5 inserts", 2), ("bolt5", "M5x10 bolt", 2)],
     deck+beamall+brk+bolts+tnuts+carriage+["chain_channel", "chain_lower", "chain_bend", "chain_upper"], off={"chain_lower": (0, 0, 60), "chain_bend": (0, 0, 60), "chain_upper": (0, 0, 40)}, cm=cam((1900, 0, 25), -38, 34, 1.5))
step("6.3", B6, "Chain on the carriage", "Moving end on the bracket at the plate's front edge, cables in, 20 mm slack.",
     ["Carry in the chain: the servo bus extension, the wrist-camera USB cable and the separate 12 V pair for the carriage servo (page 6.5): ALL DRAG-CHAIN-RATED, outer diameter 3.7 mm or less, dynamic radius 7.5 x OD or less (page 6.2a). The arm's own bus cable stays on the arm.", "Strain relief with zip ties at both ends. The moving run ends at the plate's front edge at plate-underside height (56 mm); ahead of the plate the chain stands 78 mm tall over the gap: check that the arm never sweeps there (not checked in the sim).", "Move the plate by hand to both ends: the bend must not catch the belt clamps, the anchor bars or the stop posts."],
     [("th_chain", "mini chain 10 x 15, R28", 1), ("zip", "zip ties, spiral wrap", 1)],
     beamall+carriage+chain+["belt"], cm=cam((2000, 0, 30), -40, 30, 1.2))


def thumbs():
    ic = TH0.tool_icons(); fr = []
    sc = {"th_plank": ["th_plank"], "th_xrail": ["th_xrail"], "th_beam": ["th_beam"], "th_chain": ["th_chain"], "th_belt": ["th_belt"], "th_angle": ["th_angle"],
          "insert": ["insert_P0"], "bracket": ["bracket_P0"], "tnut": ["tnut_P0"], "bolt": ["bolt_P0"], "joint_plate": ["joint_P0"], "plate": ["plate"], "wheel": ["wheel_P0"], "wbolt": ["wbolt_P0"], "eccentric": ["wbolt_P0"],
          "servo": ["servo"], "cradle": ["servo_cradle"], "hub": ["servo_hub"], "pulley60": ["pulley60"], "idler": ["idler_bracket_A", "idler_pulley_A"], "belt_clamp": ["belt_clamp_L"], "stop": ["stop_LP"]}
    items = []
    for k, ids in sc.items():
        ob = objs(ids); lo, hi = TH0.bounds_of(ob); items.append((k, ob, lo, hi))
    for k, ob in ic.items(): lo, hi = TH0.bounds_of(ob); items.append((k, ob, lo, hi))
    for k, ob, lo, hi in items:
        c = (lo+hi)/2; d = float(np.linalg.norm(hi-lo))*1.15
        fr.append(dict(out=str(R.WORK/"thumbs"/f"{k}.png"), res=[360, 360], cam=dict(target=c.tolist(), az=-40, el=30, ortho=max(d, 0.02), dist=3.0), objs=ob))
    return fr


if __name__ == "__main__":
    STEPS[:] = [s for s in STEPS if s]; frames = []; meta = []
    for s in STEPS:
        ob = objs(s["ids"], s["off"], s["col"])+s["extra"]; out = str(R.WORK/"steps"/f"step_{s['id']}.png")
        frames.append(dict(out=out, cam=s["cam"], objs=ob, res=[1500, 1000]))
        meta.append(dict(id=s["id"], bag=s["bag"], title=s["title"], caption=s["caption"], notes=s["notes"], parts=s["parts"], cam=s["cam"], labels=s["labels"]))
    (R.WORK/"steps").mkdir(exist_ok=True); (R.WORK/"thumbs").mkdir(exist_ok=True)
    json.dump(dict(res=[1500, 1000], transparent=True, frames=frames), open(R.WORK/"steps_job.json", "w")); json.dump(meta, open(R.WORK/"steps_meta.json", "w"), indent=1)
    tf = thumbs(); json.dump(dict(res=[360, 360], transparent=True, frames=tf), open(R.WORK/"thumbs_job.json", "w")); print(len(frames), "step frames,", len(tf), "thumbs")
