"""Step renders (Blender job) + thumbnails + step metadata for the rail build manual.  python rail_steps.py -> work/steps_job.json, thumbs_job.json, steps_meta.json"""
import json, math, sys
import numpy as np
import rail_common as R
from rail_common import objs, cam, pbox, pcyl, parrow, pline, pdisc, group, PARTS, C

XC = C["XC"]; BX = C["BRACKET_X"]; CXR = C["CARRIAGE_X"]; Zp = C["Z_PLATE_TOP"]
planks = [k for k in PARTS if k.startswith("plank_")]; xrails = [k for k in PARTS if k.startswith("xrail_")]
inserts = [k for k in PARTS if k.startswith("insert_")]; brackets = [k for k in PARTS if k.startswith("bracket_")]
bolts = [k for k in PARTS if k.startswith("bolt_")]; tnuts = [k for k in PARTS if k.startswith("tnut_")]
beam = ["beam_A", "beam_B"]; rails = [k for k in PARTS if k.startswith("rail")]; blocks = [k for k in PARTS if k.startswith("block_")]
SIZE = (1500, 1000)
STEPS = []


def step(sid, bag, title, caption, notes, parts, ids, off=None, extra=None, cm=None, labels=(), col=None):
    STEPS.append(dict(id=sid, bag=bag, title=title, caption=caption, notes=notes, parts=parts, ids=ids, off=off or {}, extra=extra or [], cam=cm, labels=list(labels), col=col or {}))


def lab(p_mm, text, dx=0, dy=-120, color=None): return dict(p=[v/1000.0 for v in p_mm], t=text, dx=dx, dy=dy, **({"color": color} if color else {}))


B1 = "Bag 1 · The 2x4 deck"
step("1.2", B1, "Cross rails and planks", "Planks flat on 8 cross rails on edge, 2 screws at every crossing.",
     ["Planks flat, long side along the 3 m length, tight together; alternate which way the growth rings bow.", "2 pre-drilled screws (#8 x 2-1/2 in) at every crossing, from the middle rail outward.", "Rest the deck on supports under every cross rail."],
     [("th_plank", "plank, 2x4x10 ft", 14), ("th_xrail", "cross rail, 1246 mm", 8), ("screw_deck", "deck screw #8 x 2-1/2 in", 250)],
     planks+xrails, cm=cam((1524, 0, -30), -38, 30, 4.0))
step("1.3", B1, "Flat enough", "Straightedge across the planks: plane the high spots, 0.5 mm at most.",
     ["Check every 400 mm along the beam line and across the 80 mm band under the beam.", "The beam carries the straightness; the deck only has to be flat to about 0.5 mm under the brackets (shims, page 2.3).", "Wood moves with humidity: look again after a week."],
     [("straightedge", "straightedge 1.5 to 2 m", 1), ("feeler", "feeler gauges", 1), ("plane", "hand plane or sander", 1)],
     planks+xrails, extra=[pbox([300, 0, 3], [22, 1240, 6], R.STEEL, "straightedge"), pbox([300, 40, 0.5], [30, 4, 1], R.RED, "gap")], cm=cam((300, 0, 0), -50, 35, 1.3),
     labels=[lab([300, 40, 3], "high spot: plane it", 160, -90, (215, 35, 35))])
step("1.4", B1, "Mark the beam line", "Chalk the centre line, then mark 12 bracket spots.",
     ["Centre line = the seam between planks 7 and 8. Bracket marks at x = 350, 830, 1300, 1750, 2230, 2710 mm from the left end, 57 mm either side of the line.", "Every mark at least 32 mm from a plank edge and 40 mm from a plank end.", "Keep x = 1464 to 1584 mm free for the joint plates."],
     [("tape", "tape measure", 1), ("square", "combination square", 1), ("chalk", "chalk line, pencil", 1)],
     planks+xrails,
     extra=[pbox([XC, 0, 0.3], [2620, 2.5, 0.6], R.BLUE, "centre")]+[pbox([XC, s*40, 0.3], [2620, 1.2, 0.5], R.BLUE, "edge") for s in (-1, 1)]+[pdisc([x, s*57], 7, R.BLUE) for x in BX for s in (-1, 1)],
     cm=cam((800, 0, 0), -45, 42, 1.7), labels=[lab([700, 0, 0.5], "centre line (plank seam)", -260, -100), lab([830, 57, 0.5], "bracket mark, 57 mm off the line", 120, -150)])
step("1.5", B1, "Drill the pilot holes", "Drill each mark square to the deck: 11 mm, 22 mm deep (test on scrap).",
     ["Pilot hole 11 mm for the M8 inserts (typical for this kind of insert: test a scrap of the same 2x4 first), depth = insert length + 2 mm.", "Tape a flag on the bit as a depth stop; drill square (guide block).", "10 holes for M8x20 and 2 holes (x = 350 mm) for M8x15: shorter depth 17 mm."],
     [("drill", "drill + 11 mm brad-point bit", 1), ("depthstop", "depth flag", 1)],
     planks+xrails, extra=[pdisc([x, s*57], 5.5, R.DARKC, 0.5, 0.4) for x in BX for s in (-1, 1)]+[pcyl([350, 57, 150], [350, 57, 60], 15, R.STEEL, "drill_body"), pcyl([350, 57, 60], [350, 57, 8], 5.5, (0.7, 0.7, 0.75), "bit"), pbox([350, 57, 200], [60, 40, 40], R.ORANGE, "drill_handle")],
     cm=cam((350, 57, 40), -40, 38, 0.5), labels=[lab([350, 57, 8], "11 mm, 22 mm deep", 190, 40)])
step("1.6", B1, "Screw in the inserts", "Hex key turns each insert in until its flange sits flat.",
     ["Hex key (M8 insert: about 6 mm, check the socket); stop when the flange touches, do not crush it.", "Hole too loose and the insert spins? Epoxy it or take the next size down.", "Proof test one: M8 bolt in, hang 20 kg: it must not move."],
     [("insert", "M8 insert x20 / x15", 12), ("hexkey", "hex key", 1)],
     planks+xrails+inserts, off={k: (0, 0, 55) for k in inserts if "_p" in k or "_n" in k},
     extra=[pcyl([350, 57, 140], [350, 57, 70], 3, R.STEEL, "key_long"), pcyl([350, 57, 140], [350, 90, 140], 3, R.STEEL, "key_short")], cm=cam((830, 0, 25), -40, 36, 1.5),
     labels=[lab([350, 57, 55], "insert, flange up", -180, -120)])

B2 = "Bag 2 · Beam"
step("2.1", B2, "Brackets on the beam", "T-nut, bracket, M8x16: finger-tight, 12 brackets.",
     ["Slide an M8 T-nut into the side slot from the end; the bracket's upright leg lies against the beam face.", "6 brackets per side at x = 350, 830, 1300, 1750, 2230, 2710 mm: beam half A takes the first three, half B the rest.", "Leave all bolts finger-tight."],
     [("th_beam", "4080 beam half, 1310 mm", 2), ("bracket", "40 x 40 L-bracket", 12), ("tnut", "M8 T-nut", 12), ("bolt", "M8x16 bolt", 12)],
     ["beam_A"]+[f"bracket_{k}_{s}" for k in range(3) for s in "pn"]+[f"tnut_{k}_{s}" for k in range(3) for s in "pn"]+[f"bolt_{k}_{s}" for k in range(3) for s in "pn"],
     off={**{f"bracket_{k}_p": (0, 55, 0) for k in range(3)}, **{f"bracket_{k}_n": (0, -55, 0) for k in range(3)}, **{f"tnut_{k}_p": (0, 28, 0) for k in range(3)}, **{f"tnut_{k}_n": (0, -28, 0) for k in range(3)}, **{f"bolt_{k}_p": (0, 55, 30) for k in range(3)}, **{f"bolt_{k}_n": (0, -55, 30) for k in range(3)}},
     cm=cam((800, 0, 20), -35, 32, 1.4))
step("2.2", B2, "Join the two halves", "Two plates in the side slots; top faces flush to 0.05 mm.",
     ["File both end faces square. Press both top faces against a straightedge while you tighten the plates.", "Check with a feeler: step 0.05 mm or less, gap 0.1 mm or less.", "Joint plates: 4 x M8x16 + T-nut each, one on each side face."],
     [("joint_plate", "straight joining plate", 2), ("tnut", "M8 T-nut", 8), ("bolt", "M8x16 bolt", 8), ("straightedge", "straightedge", 1)],
     beam+["joint_plate_L", "joint_plate_R"], off={"beam_A": (-60, 0, 0), "beam_B": (60, 0, 0), "joint_plate_L": (0, -70, 0), "joint_plate_R": (0, 70, 0)},
     extra=[pbox([XC, 0, 43], [500, 14, 3], R.STEEL, "straightedge")], cm=cam((XC, 0, 22), -35, 28, 0.9))
step("2.3", B2, "Bolt down, shim, straighten", "Beam on the brackets, M8x20 into every insert, shims where the feeler goes.",
     ["Beam on the brackets, M8x20 + washer into each insert, finger-tight. Shim a bracket foot with 0.5 mm plastic where a 0.1 mm feeler goes under.", "Straightedge on the beam top: 0.2 mm or less over any 1 m. Level across the top within 0.1 mm.", "Tighten from the middle outward in 3 passes and re-check after each."],
     [("bolt", "M8x20 bolt + washer", 12), ("shim", "shims 0.5 and 0.1 mm", 1), ("straightedge", "straightedge", 1), ("level", "level", 1)],
     planks+xrails+inserts+beam+brackets+tnuts+["joint_plate_L", "joint_plate_R"]+bolts, off={k: (0, 0, 28) for k in bolts},
     extra=[pbox([1000, 0, 43.5], [900, 14, 3], R.STEEL, "straightedge")], cm=cam((900, 0, 15), -38, 32, 1.6))

B3 = "Bag 3 · Rails"
step("3.1", "Bag 3 · MGN15H rails", "Rail A, the datum", "Rail A first: finger-tight, against a straightedge, then middle outward.",
     ["Slide M3 T-nuts into the top slot (one per rail hole, 60 mm pitch) from the beam end before the rail goes on.", "Press the rail's reference edge against a clamped straightedge, finger-tight, then tighten from the middle outward in 2 passes.", "Rail A (y = -20 mm) is the datum; rail B follows."],
     [("th_rail", "MGN15 rail, 1500 / 960 mm", 4), ("rail_screw", "M3x10 + M3 T-nut", 82), ("straightedge", "straightedge", 1)],
     beam+["joint_plate_L", "joint_plate_R", "railA_1", "railA_1_screws"]+brackets+tnuts+bolts, off={"railA_1": (0, 0, 80), "railA_1_screws": (0, 0, 80)},
     extra=[parrow([700, -20, 120], [700, -20, 58], R.BLUE, 4)], cm=cam((900, -20, 60), -35, 30, 1.4))
step("3.2", "Bag 3 · MGN15H rails", "Rail B parallel to rail A", "Indicator on a block on rail A, tip on rail B: 0.05 mm over the length.",
     ["Slide the block the whole length: the reading varies 0.05 mm or less (accept 0.1 mm). If not, loosen rail B, tap it across, tighten from the middle.", "Then roll the block along rail B: no tight spot anywhere.", "Rails: line A = 1500 + 960 mm, line B = 960 + 1500 mm."],
     [("dial", "dial indicator + magnetic base", 1), ("block", "MGN15H block", 1)],
     beam+rails, extra=[pcyl([900, -20, 70], [900, -20, 56], 4, R.STEEL, "stem"), pcyl([900, -20, 70], [900, -20, 78], 17, R.LIGHT, "dial"), pbox([900, -20, 50], [58, 30, 12], (0.45, 0.5, 0.58), "block"), pbox([900, -3, 56], [6, 28, 4], R.STEEL, "tip")],
     cm=cam((900, 0, 55), -38, 34, 0.55), labels=[lab([900, -20, 78], "dial indicator", -230, -80), lab([900, 15, 50], "rail B inner edge", 200, -120)])
step("3.3", "Bag 3 · MGN15H rails", "Rail joints", "Straightedge and feeler across each joint: step 0.05 mm or less.",
     ["Cut ends square and deburr. Butt the pieces with a gap of 0.1 mm or less.", "Joints at x = 1254 mm (line B) and x = 1794 mm (line A); the beam joint is at x = 1524 mm: each rail joint sits over one continuous beam piece.", "A block must cross every joint without a click."],
     [("feeler", "feeler gauges", 1), ("file", "file + deburring tool", 1)],
     beam+rails, extra=[pbox([1794, -20, 52], [120, 12, 3], R.STEEL, "straightedge")], cm=cam((1794, -20, 48), -38, 33, 0.35), labels=[lab([1794, -20, 52], "joint, x = 1794 mm", -200, -110)])

B4 = "Bag 4 · Carriage"
step("4.2", B4, "Blocks and plate on the rails", "Plate on four blocks, screws finger-tight, slide, then tighten.",
     ["Blocks go on from the end of the rail; never slide a block off a rail without a dummy rail (the balls fall out).", "Plate on the blocks, M3x10 finger-tight; run the carriage the whole length and tighten while it rolls free: no stiff spot.", "Drill the arm-base holes in the plate LAST (page 4.3)."],
     [("block", "MGN15H block", 4), ("plate", "plate 300 x 110 x 6", 1), ("rail_screw", "M3x10 screw", 16)],
     beam+rails+blocks+["plate", "plate_screws"], off={**{k: (0, 0, 45) for k in blocks}, "plate": (0, 0, 120), "plate_screws": (0, 0, 120)}, cm=cam((CXR, 0, 60), -35, 30, 0.95))

B5 = "Bag 5 · Drive"
cb = beam+rails+blocks+["plate", "plate_screws"]
step("5.1", B5, "Motor and drive pulley", "Printed mount on the plate edge, motor on top, pulley on the shaft.",
     ["Print motor_mount; use it as the template for 2 x M4 holes in the plate edge (slots left loose for tension).", "Motor on the mount with 4 x M3x10; its shaft goes down through the plate edge.", "Drive pulley (20T): grub screw on the shaft flat, belt level 49 to 55 mm above the table."],
     [("motor", "NEMA17 17HS19-2004S1", 1), ("mount", "motor mount (printed)", 1), ("pulley", "GT2 20T pulley", 1)],
     cb+["motor_mount", "motor", "motor_shaft_pulley"], off={"motor_mount": (0, 0, 60), "motor": (0, 0, 110), "motor_shaft_pulley": (0, 0, -25)}, cm=cam((CXR-128, -47, 80), -40, 28, 0.6))
step("5.2", B5, "Two idlers", "Idler brackets under the plate edge, one on each side of the drive pulley.",
     ["Printed idler bracket under the plate edge: 2 x M4 with nylon-lock nuts (drill through the part); idler pulley on an M5x30 bolt.", "Idler A and B on either side of the drive pulley give the belt an S-bend: 6 belt teeth should wrap the drive pulley (the CAD spacing gives 5.3, see page 5.4).", "Print 2 brackets; there is a spare in the BOM."],
     [("idler", "idler bracket + pulley", 2), ("bolt5", "M5x30 + nut", 2)],
     cb+["motor_mount", "motor", "motor_shaft_pulley", "idler_bracket_A", "idler_bracket_B", "idler_pulley_A", "idler_pulley_B"], off={"idler_bracket_A": (0, -55, -25), "idler_bracket_B": (0, -55, -25), "idler_pulley_A": (0, -55, -25), "idler_pulley_B": (0, -55, -25)}, cm=cam((CXR-125, -47, 45), -42, 22, 0.55))
step("5.3", B5, "Belt posts and clamps", "A post in the side slot at each beam end, a clamp on the post.",
     ["Post (angle 25 x 25, 60 mm) in the beam's side slot: 2 x M5 + T-nut, 8 mm in from the end.", "Printed belt clamp on the post: belt teeth in the pocket, 2 x M3.", "Same at the right end (x = 2834 mm)."],
     [("th_angle", "angle post 60 mm", 2), ("belt_clamp", "belt clamp (printed)", 2)],
     ["beam_A", "beam_B", "belt_post_L", "belt_post_R", "belt_clamp_L", "belt_clamp_R"], off={"belt_post_L": (0, 0, 40), "belt_clamp_L": (0, 0, 90), "belt_post_R": (0, 0, 40), "belt_clamp_R": (0, 0, 90)}, cm=cam((320, -47, 40), -42, 28, 0.55))
step("5.4", B5, "Belt route", "Left clamp, idler A, drive pulley, idler B, right clamp.",
     ["Schematic: the belt is drawn straight; it bends round the idlers and the drive pulley.", "Wrap on the drive pulley: the CAD spacing gives 95 deg = 5.3 teeth, below the 6-tooth rule (108 deg). OPEN: idlers 15 mm off the pulley line gives 110 deg; check before printing the idler brackets.", "Leave 100 mm of belt spare at the clamps: tension and cut last (page 5.5)."],
     [("th_belt", "GT2 belt 6 mm, 2.8 m", 1)],
     cb+["motor_mount", "motor", "motor_shaft_pulley", "idler_bracket_A", "idler_bracket_B", "idler_pulley_A", "idler_pulley_B", "belt", "belt_post_L", "belt_post_R", "belt_clamp_L", "belt_clamp_R"], cm=cam((CXR-60, -30, 50), -90, 62, 1.1))

B6 = "Bag 6 · Limits and cables"
step("6.1", B6, "End switches and flags", "A switch at each end in the side slot, a flag tab on the plate.",
     ["KW12-3 in its printed seat, seat in the side slot (M5 T-nut), roller toward the carriage, wired normally-closed.", "Aluminium tab as the flag on the plate edge: the roller trips about 5 mm before the bump stop; soft limits in Marlin 20 mm inside.", "Rubber bump stop 10 mm beyond the switch."],
     [("switch", "KW12-3 switch", 2), ("flag", "endstop seat (printed) + flag tab", 2), ("bump", "rubber bump stop", 2)],
     cb+["switch_R", "flag_R", "bump_R", "belt_post_R"], off=dict({k: (480, 0, 0) for k in blocks+["plate", "plate_screws", "flag_R"]}, switch_R=(0, -45, 0), bump_R=(30, 0, 0)), cm=cam((2640, -30, 40), -42, 28, 0.62))
step("6.2", B6, "Chain tray on top", "A flat bar on 6 inserts beside the beam, the chain lies flat on it.",
     ["Tray: flat bar 40 x 3 mm on 6 M5 inserts at y = 44 to 74 mm (+y side). The chain lies flat on it, bend radius R28.", "Fixed end at the deck centre (x = 1524 mm); moving end bracket on the plate side with M4.", "The lane needs the boards' near edge at least 75 mm from the beam line (100 mm pan-axis distance: OK; 80 mm: no)."],
     [("th_angle", "flat bar tray 1250 mm", 1), ("th_chain", "drag chain 15 x 30 mm", 2), ("insert5", "M5 inserts", 6)],
     planks+xrails+beam+brackets+bolts+tnuts+rails+cb+["chain_channel", "chain_lower", "chain_bend"], off={"chain_lower": (0, 0, 40), "chain_bend": (0, 0, 40)}, cm=cam((1800, 50, 25), -38, 34, 1.7))
step("6.3", B6, "Chain on the carriage", "Moving end on the plate side, cables in the chain, 20 mm slack at both ends.",
     ["Carry in the chain: motor cable, switch cables, the arm's 12 V and USB cable, the wrist-camera cable (an optical USB cable's bend radius in a chain is untested).", "Strain relief with zip ties at both ends.", "Move the plate by hand to both ends: nothing may snag; keep the chain out of the arm's sweep."],
     [("th_chain", "drag chain 15 x 30 mm", 2), ("zip", "zip ties, spiral wrap", 1)],
     beam+rails+cb+["chain_channel", "chain_lower", "chain_bend", "chain_upper", "chain_bracket", "motor_mount", "motor", "motor_shaft_pulley", "belt"], off={"chain_upper": (0, 0, 0)}, cm=cam((1850, 55, 40), -40, 30, 1.3))


def thumb_objs(key):
    """thumbnails of parts-box items: key -> list of Blender objects (metres, centred later)"""
    S = R
    t = {"th_plank": ["th_plank"], "th_xrail": ["th_xrail"], "th_beam": ["th_beam"], "th_rail": ["th_rail"], "th_chain": ["th_chain"], "th_belt": ["th_belt"], "th_angle": ["th_angle"],
         "insert": ["insert_0_p"], "bracket": ["bracket_0_p"], "tnut": ["tnut_0_p"], "bolt": ["bolt_0_p"], "joint_plate": ["joint_plate_L"], "block": ["block_0"], "plate": ["plate"],
         "motor": ["motor"], "mount": ["motor_mount"], "pulley": ["motor_shaft_pulley"], "idler": ["idler_bracket_A", "idler_pulley_A"], "belt_clamp": ["belt_clamp_L"], "switch": ["switch_L"], "flag": ["flag_L"], "bump": ["bump_L"],
         "controller": ["controller_box"], "psu": ["psu"]}
    return t.get(key)


if __name__ == "__main__":
    frames = []; meta = []
    for s in STEPS:
        ob = objs(s["ids"], s["off"], s["col"])+s["extra"]
        out = str(R.WORK/"steps"/f"step_{s['id']}.png")
        frames.append(dict(out=out, cam=s["cam"], objs=ob, res=[1500, 1000]))
        meta.append(dict(id=s["id"], bag=s["bag"], title=s["title"], caption=s["caption"], notes=s["notes"], parts=s["parts"], cam=s["cam"], labels=s["labels"]))
    json.dump(dict(res=[1500, 1000], transparent=True, frames=frames), open(R.WORK/"steps_job.json", "w")); json.dump(meta, open(R.WORK/"steps_meta.json", "w"), indent=1)
    print(len(frames), "frames")
