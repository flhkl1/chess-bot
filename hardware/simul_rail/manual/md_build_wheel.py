"""docs/SIMUL_RAIL_BUILD.md (option A, V-wheels) from the same text as the PNG pages.  RAIL_WORK=<workA> python md_build_wheel.py <repo root>"""
import json, sys, pathlib
import wheel_content as T
import rail_content as TB
M = T.M
ROOT = pathlib.Path(sys.argv[1]); import rail_common as R; WORK = R.WORK
IMG = "../hardware/simul_rail/manual/pages"
meta = {m["id"]: m for m in json.load(open(WORK/"steps_meta.json"))}
pages_json = json.load(open(ROOT/"hardware/simul_rail/manual/manifest.json"))["pages"]; pimg = {p["id"]: p["image"] for p in pages_json}; ptitle = {p["id"]: p["title"] for p in pages_json}
L = []
def w(*a): L.extend(a)
tot = T.cost_rows()
w("# Simul rail on a 2x4 deck: build manual, option A (V-wheels) (DRAFT)", "",
  "> **DRAFT, not final, not verified on hardware.** " + T.DRAFT, "",
  "**Decision 2026-12-04 (user): option A, wheels and aluminium V-slot, it is cheaper.** (It is also the lean B-wood choice of 2026-11-23, conditional on the wheel bench test #229 that has never been run.) "
  "This manual builds A: two 2040 V-slot beams on top of the deck, a 300 x 140 plate on 18 V-wheels, an STS3215 servo and a GT2 belt, hard-stop homing. Option B (MGN15H rails) is kept as a short appendix and as the fallback. "
  "Every page is a picture first; the PNG pages are in `hardware/simul_rail/manual/pages/` (index: `manifest.json`, one PDF). The stiffness model is `hardware/simul_rail/tools/wheel_roll_model.py`; the design reasons are in [`SIMUL_RAIL.md`](SIMUL_RAIL.md) (3f, 3g, 3h).", "",
  f"![cover]({IMG}/cover.png)", "",
  "## Result first: stiffness and cost", "",
  "- **Stiffness, conditional on the per-wheel stiffness k (unknown, measured by the bench test): K = N x k x Lc^2 with N = 18 wheels and Lc = 50 mm. The layout passes the 7,500 N.m/rad target if k is at least 0.17 N/um (0.22 with a 30 percent margin).** At the doc's assumed 0.03 / 0.1 / 0.2 N/um it gives 1,350 / 4,500 / 9,000 N.m/rad (tip shift for a 15 N.m swing 5.6 / 1.7 / 0.8 mm): it passes only in the upper part of the doc's range. Rough estimates of the real k are 0.2 to 0.6 N/um (Hertz contact about 3 N/um; the M5 axle 0.69 N/um sideways; V-slot wall unknown). **Nothing here proves it: the bench test (page 0.7, about $35, BEFORE the full order) is the go/no-go.**",
  "- **Why this layout** (cheapest first): beams 120 mm apart instead of 90 (lever x1.8), 9 wheels per beam instead of 4 (x2.25), every wheel pressed sideways into the V-groove of the beam's inner face by an eccentric spacer so that all wheels stay engaged on both beams (pinch layout), 8.8 steel M5 axles with a 15 mm standoff. Not possible: a wider plate (the boards), 12 wheels per beam (the arm base lugs). Rows below.",
  f"- **Cost (estimates): option A about ${tot} for the parts + $ {T.DECK_COST} deck = about ${tot+T.DECK_COST}** (before this design the doc and the first draft said about $260 + $110; more wheels, 120 mm beams, the chain and the long bus cable add about $45). Option B about $600 + $110. Fallback if the bench test fails: MGN15H rails in A's beams, about +$240.",
  "- **Lift-off:** weight alone holds up to 2.2 N.m of roll; 9 wheels per beam at 30 N sideways preload hold 15.7 N.m (the 15 N.m swing); the 29 N.m stall needs 60 N per wheel (rolling friction about 11 N of the servo's 51 N continuous).", "",
  "### Roll stiffness table (`wheel_roll_model.py`; the doc's rows are reproduced first)", "", "| layout | wheels N | K at k = 0.03 | 0.1 | 0.2 | 0.5 N/um | k needed for 7,500 |", "|---|---|---|---|---|---|---|")
for r in M.table((0.03, 0.1, 0.2, 0.5)): w(f"| {r['name']} | {r['N']} | " + " | ".join(f"{k:,}" for k in r["K"]) + f" | {r['kmin']} N/um |")
w("", "The doc's convention counts only the wheels on the compressed side; the pinch layout counts all of them (preload keeps both beams engaged). In the doc's convention the chosen layout needs k of at least 0.33 N/um. The wheel-stiffness assumption is therefore the whole story: **the bench test measures it**.", "",
  "### Bench test (page 0.7): a short piece plus 4 wheels first", "",
  "Two 380 mm offcuts of the beam order 100 mm apart, a 160 x 140 plywood plate with 4 wheels (52 mm apart, y = +-38), same stack and preload as the real carriage. 0.5 m stick across the plate, 0.30 kg at the tip = 1.47 N.m about the beam axis; dial indicator at the stick tip. k = M / (theta x 4 x Lc^2); the full layout has 4.5 times the rig's K. **Pass: tip shift 0.33 mm or less (k at least 0.22). Marginal 0.33 to 0.43 mm. Fail above 0.43 mm (k under 0.17): use MGN15H rails in the same beams.**", "",
  f"![bench]({IMG}/0_7.png)", "")
w("## What is fixed and what is not", "", "**Does not depend on the station positions:** " + "; ".join(T.DEPENDS["independent"]) + ".", "", "**Depends on them (open: #345, #315, #61):** " + "; ".join(T.DEPENDS["depends"]) + ".", "",
  "### A conflict you must know about: the chain lane", "",
  "The wheels clamp the carriage BETWEEN the beams, so the plate is 140 mm wide and every board's near edge must be at least **75 mm** from the beam line. The flat cable chain lies beside the +y beam (nothing may go under the table), lane y = 74 to 109 mm, so the +y boards' near edge must be at least **112 mm** from the beam line. Option B's chain beside its 80 mm beam needs only 75 mm. This is a station change (#345) or a different cable route; the pages draw the lane. Options: (1) boards 112 mm out on the chain side; (2) a loose cable loop on the deck behind the carriage (can snag; the carriage travels both ways from the fixed end); (3) cables on a long boom.", "",
  f"![lane]({IMG}/6_2a.png)", "",
  "## Bag 0: parts, tools, inserts", "", "### Buy (estimates in USD, nothing ordered)", "", "| item | qty | spec | source / note | est. $ |", "|---|---|---|---|---|")
for r in T.BUY: w("| " + " | ".join(r) + " |")
w(f"| **Total parts (no deck)** | | | | **{tot}** |", f"| Deck: 18 x 2x4x10 ft, screws, shims | | | | {T.DECK_COST} |", "", "### Make", "", "| item | qty | spec | how |", "|---|---|---|---|")
for r in T.MAKE: w("| " + " | ".join(r) + " |")
w("", "### Lumber cut list", "", "| id | part | qty | length | from |", "|---|---|---|---|---|")
for r in T.LUMBER_CUT: w("| " + " | ".join(r) + " |")
w("", "### Tools", "", "| tool | used for |", "|---|---|")
for r in T.TOOLS: w("| " + " | ".join(r) + " |")
w("", "### Inserts (ATHYUTH 121-piece kit)", "", T.INSERT_ASSUMPTION, "", "| insert | in kit | outer thread dia (typical, mm) | pilot hole (typical, softwood, mm) | hex key (mm, measure) | used for |", "|---|---|---|---|---|---|")
for r in T.INSERTS: w("| " + " | ".join(str(x) for x in r) + " |")
w("")
for n in T.INSERT_NOTES: w("- " + n)
w("", T.LOADS_NOTE, "")
SECT = {"1": "Bag 1: the 2x4 deck", "2": "Bag 2: the two beams", "3": "Bag 3: carriage plate and wheels", "4": "Bag 4: carriage on the beams", "5": "Bag 5: belt drive (STS3215)", "6": "Bag 6: hard stops and cables"}
extra_after = {"3": ["3_1"], "5": ["5_0"], "6": ["6_4"]}
w("## Steps", "")
for pid in ("1_1", "1_1b"): w(f"### {pid.replace('_', '.')}: {ptitle[pid]}", "", f"![{pid}]({IMG}/{pimg[pid]})", "")
last = None
for sid, m in meta.items():
    sect = SECT.get(sid.split(".")[0])
    if sect != last: w(f"## {sect}", ""); last = sect
    if sid == "3.2": w("### 3.1: Make the carriage plate", "", f"![3.1]({IMG}/3_1.png)", "")
    if sid == "5.1": w("### 5.0: Printed servo mount and pulley hub", "", f"![5.0]({IMG}/5_0.png)", "")
    w(f"### {sid}: {m['title']}", "", f"![{sid}]({IMG}/step_{sid.replace('.', '_')}.png)", "", "**" + m["caption"] + "**", "", "Parts: " + "; ".join(f"{q} x {lab}" for _, lab, q in m["parts"]) + ".", "")
    for n in m["notes"]: w("- " + n)
    w("")
    if sid == "5.3": w("### 5.4: Belt route and wrap", "", f"![5.4]({IMG}/5_4.png)", "", "### 5.5: Tension the belt", "", f"![5.5]({IMG}/5_5.png)", "")
    if sid == "6.3": w("### 6.4: Wiring on the arm's servo bus", "", f"![6.4]({IMG}/6_4.png)", "")
w("## Bag 7: power-on, homing, tests", "")
for pid in ("7_1", "7_2", "7_3", "stop"): w(f"### {pid.replace('_', '.')}: {ptitle[pid]}", "", f"![{pid}]({IMG}/{pimg[pid]})", "")
w("## Appendix B: option B (MGN15H rails), kept as the fallback", "", f"![B]({IMG}/B_1.png)", "", f"![B parts]({IMG}/B_2.png)", "",
  "## Open items", "", "- **Wheel stiffness k** (#229): the bench test (page 0.7) decides A or the MGN15H fallback.", "- **Chain lane**: +y boards 112 mm from the beam line, or another cable route (station change #345).",
  "- **Station positions** (#345, #315): beam lines and the 75 mm plate clearance are fixed; where the boards sit is not.", "- **Arm base on the carriage plate** (#61, T11): the 4 M5 holes come from the repo's plate file; the hold-down is PROVISIONAL.",
  "- **Servo mount and pulley hub**: hole patterns are PLACEHOLDERS (measure the servo and horn); the printed stub is the weakest part; no structural check has been run (ask the structural agent).",
  "- **12 V supply headroom** for a 7th servo, the voltage drop of the bus cable (separate 18 AWG pair), CarriageConfig.stroke_mm = 2290 for this beam.", "- **Reach with A's plate and chain:** the plate top is 62 mm as in B; a sim reach/clearance check for A (chain top 71 mm under the shoulder sweep) has not been run.",
  "- **Insert sizes**: the kit listing was not opened; test pilot holes on scrap.", "- **Belt route, anchors, servo position** are my proposal and untested.", "- **Beam joints** (4 butt joints with outer plates, inner faces flush to 0.05 mm): the wheels cross them 18 times per move; untested.", "")
open(ROOT/"docs/SIMUL_RAIL_BUILD.md", "w").write("\n".join(L)); print(len(L), "lines")
