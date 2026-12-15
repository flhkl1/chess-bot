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
  "- **Stiffness, conditional on the per-wheel stiffness k (unknown, measured by the bench test): K = N x k x Lc^2 with N = 18 wheels, Lc = 50 mm, sideways preload per wheel set by the bench test (default 40 N). At rest the layout passes 7,500 N.m/rad if k is at least 0.17 N/um; the PASS LINE is 0.22 (30 percent margin).** At the doc's assumed 0.03 / 0.1 / 0.2 N/um it gives 1,350 / 4,500 / 9,000 N.m/rad (tip shift for a 15 N.m swing 5.6 / 1.7 / 0.8 mm): it passes only in the upper part of the doc's range. Rough estimates of the real k are 0.2 to 0.6 N/um (Hertz contact about 3 N/um; M5 axle 0.69 N/um sideways; V-slot wall unknown). **Nothing here proves it: the bench test (pages 0.7, 0.7b, about $40, BEFORE the full order) is the go/no-go.**",
  "- **Why this layout** (cheapest first): beams 120 mm apart instead of 90 (lever x1.8), 9 wheels per beam instead of 4 (x2.25), every wheel pressed sideways into the V-groove of the beam's inner face by an eccentric spacer so that all wheels stay engaged on both beams (pinch layout), 8.8 steel M5 axles with a 15 mm standoff. Not possible: a wider plate (the boards), 12 wheels per beam (the arm base lugs). Rows below.",
  f"- **Cost (estimates): option A about ${tot} for the parts + $ {T.DECK_COST} deck = about ${tot+T.DECK_COST}** (before this design the doc and the first draft said about $260 + $110; more wheels, 120 mm beams, the chain and the long bus cable add about $45). Option B about $600 + $110. Fallback if the bench test fails: MGN15H rails in A's beams, about +$240.",
  "- **Preload (free body, corrected 2026-12-04):** a wheel pressed sideways with P into the 90 degree groove holds a vertical force of either sign up to P; all 18 wheels share the roll couple (F = M / (18 x 0.05) each). The near-side flank unloads first: **M_u = 0.9 P - 1.85 N.m = 25.1 (30 N), 29.6 (35 N), 34.1 (40 N), 52.1 N.m (60 N)** (the first draft counted 9 wheels and was wrong). **Chosen default 40 N: the 15 N.m swing at 44 percent of M_u, the 29 N.m stall at 85 percent, K retains about 98 percent at the swing (Hertz load^(1/3) scaling, an assumption), rolling friction about 7 N of the servo's 51 N continuous.** 35 N is the floor (stall 98 percent); 30 N puts the swing at 60 percent and the stall past unload (115 percent, K 64 percent). Below 35 N use k of 0.33 as the pass line.",
  "### Roll stiffness table (`wheel_roll_model.py`; the doc's rows are reproduced first)", "", "| layout | wheels N | K at k = 0.03 | 0.1 | 0.2 | 0.5 N/um | k needed for 7,500 |", "|---|---|---|---|---|---|---|")
for r in M.table((0.03, 0.1, 0.2, 0.5)): w(f"| {r['name']} | {r['N']} | " + " | ".join(f"{k:,}" for k in r["K"]) + f" | {r['kmin']} N/um |")
w("", "The doc's convention counts only the wheels on the compressed side; the pinch layout counts all of them (preload keeps both beams engaged). In the doc's convention the chosen layout needs k of at least 0.33 N/um. The wheel-stiffness assumption is therefore the whole story: **the bench test measures it**.", "",
  "### Bench test (page 0.7): a short piece plus 4 wheels first", "",
  "Two 380 mm offcuts of the beam order 100 mm apart, a 160 x 140 plywood plate (0.5 kg) with 4 solid-polycarbonate wheels (52 mm apart, y = +-38). **Test two preloads, 30 and 60 N, three loads each** (a 40 N check at the 44 percent load if 30 fails and 60 passes). The rig's unload moment is 0.2 P - 0.25 N.m (5.75 / 7.75 / 11.76 N.m at 30 / 40 / 60 N; set the preload by it: weight on the 0.5 m stick until a far-side wheel lets paper under or the dial jumps, +-15 percent). Load at **25 / 44 / 75 percent of it** (44 percent is the real swing fraction at 40 N): 30 N: 0.29 / 0.52 / 0.88 kg; 40 N: 0.40 / 0.70 / 1.19 kg; 60 N: 0.60 / 1.05 / 1.80 kg at the 0.5 m tip. Secant K4 = M / theta, k = K4 / (4 Lc^2). **PASS at a preload: tip shift at the 44 percent load at or under 0.58 / 0.78 / 1.18 mm (30 / 40 / 60 N; k at least 0.22) AND the 75 percent secant within 25 percent of the 25 percent one (no softening). Marginal up to 0.74 / 1.00 / 1.52 mm (k 0.17). Fail beyond, or softening.** Choose the lightest preload that passes, not under 35 N; if 60 N fails, MGN15H rails in the same beams. Full layout K = 4.5 x K4.",
  "",
  "**Creep (page 0.7b):** solid polycarbonate wheels (assumption: creeps less than Delrin/POM; no datasheet compared; PC wheels are less common, +$10 estimated); lighter preload also means less creep. 24 h HOLD at the CHOSEN preload, then re-measure the unload weight (more than 10 percent lower = preload loss) and the 44 percent point (k still 0.22 or more), and check for flat spots. Real carriage: eccentric re-tension check every 100 games (about 4 days at 25 games per day) and after more than 3 days parked; nudge the carriage 25 mm (a third of a wheel turn) after each day; unload-weight test once a month.", "",
  f"![bench]({IMG}/0_7.png)", "", f"![bench hold]({IMG}/0_7b.png)", "")
w("## What is fixed and what is not", "", "**Does not depend on the station positions:** " + "; ".join(T.DEPENDS["independent"]) + ".", "", "**Depends on them (open: #345, #315, #61):** " + "; ".join(T.DEPENDS["depends"]) + ".", "",
  "### Station impact: none beyond the plate (corrected 2026-12-04)", "",
  "The plate is 140 mm wide and the beams' outer faces (with the 3 mm joint plates) are at 73 mm, so every board's near edge must be at least **75 mm** from the beam line. **Nothing else sticks out on the boards' side:** the L-brackets sit on the INNER lower slot with their feet pointing into the gap (the first draft had them outside, which would have needed 92 mm), and the cable chain is no longer beside the beams (the first draft's lane needed 112 mm; the boards do NOT move 37 mm). "
  "**Cable route:** igus energy chain **09.10.028.0** (inner 10 wide x 15 high, R28, openable along the outer radius, max cable OD 13 mm, EUR 38 per 50 links = EUR 0.76 per link; https://www.igus.eu/product/series-09) or **E2.15.10.028.0** (inner 10 x 14.4, R28, EUR 0.50 per link; https://www.igus.eu/product/series-E2-15) lying FLAT on the deck BETWEEN the beams at y = -20: ground run from a fixed end at x = 500 forward under the plate (top z = 22 assumed; the pulley and hub are at z 32 and up: 10 mm margin; the wheel nuts, z 22 and up, are at |y| 33.5 and more, 6 mm beside the chain in plan), the bend ahead of the plate, the moving run back to the plate's front edge at z 56 to 78 (centre-line R28). **Not confirmed (drawing/CAD only, not on the product pages):** outer height (assumed 22 = hi + walls) and width (15), the link pitch (2.4 m is about 120 to 160 links, EUR 60 to 120), and whether R28 is the centre line or the inner radius (then the stack is about 94 mm and the plate-front bracket stands 16 mm above the plate edge). Budget: 29 mm tall or less, 60 mm wide or less. Not SparkFun ROB-13207 (R20, 22 mm outer width). The 15 x 30 chain does not fit (71 mm bend). No ramps. Rejected: -y side only, a carrier over the beams, a festoon from above. "
  "**Flex life (page 6.2a):** about 4.5 x 10^4 carriage moves in 1000 games, design 10^5 cycles; ordinary USB and 18 AWG cables fail in that duty; use DRAG-CHAIN-RATED cables (1 million cycles, dynamic radius at most 7.5 x OD): at R28 the OD must be 3.7 mm or less. The servo bus (2.5 to 3 mm) and the 12 V pair (3.4 to 3.8 mm) qualify; a USB 2.0 camera cable does not (typical 4.5 to 6 mm): find a 3.7 mm one or flex-test the real cable (2,000 cycles with the camera streaming, then 10^5 on a bench). Candidate cable families (igus chainflex, Lapp OLFLEX FD, Alpha Wire) are NOT verified. "
  "**Open:** the chain's outer size, pitch and R definition (from the igus drawing), a USB cable of 3.7 mm OD or less, the arm's sweep over the 78 to 94 mm loop ahead of the plate (reach agent).", "",
  f"![cable route]({IMG}/6_2a.png)", "",
  "### 12 V supply headroom (on paper, page 6.5, `tools/supply_budget.py`)", "",
  "The arm's 12 V 5 A supply carries the arm (typical 3.1 A, far pose 3.4 A) plus the moving rail servo (0.23 A) at 67 to 73 percent: enough for typical use. It does not carry peaks: shoulder and elbow at the 80 percent overload latch draw about 5.5 A on their own, and a rail servo at its 600/1000 torque limit adds up to 1.7 A. **Decision: the rail servo gets its own 12 V 3 A supply (about $10)**, common ground via the bus, signal + GND only on the bus branch to servo 7; this also removes the cable drop (1.0 V on a 3.5 m 22 AWG pair at 2.7 A). Assumed, not measured: idle current, wrist/pan/roll/gripper loads, Kt = 2.94 N.m / 2.7 A; measure with the arm in the far pose (add to #400).", "",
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
    if sid == "6.3": w("### 6.4: Wiring on the arm's servo bus", "", f"![6.4]({IMG}/6_4.png)", "", "### 6.5: 12 V supply headroom", "", f"![6.5]({IMG}/6_5.png)", "", "### 6.5b: SAFETY, isolate servo 7's V+", "", "A stock 3-way bus splitter passes V+ straight through and would tie the arm's 12 V to the rail servo's own 12 V. Servo 7's branch must carry signal + GND only: build it without the V+ pin, or pull that pin, or use a power-injection board with the V+ jumper cut. **Meter check BEFORE either supply is plugged in:** servo 7's bus V+ must have NO continuity to the arm's V+ (and GND must be common). Wire colours are not trusted: identify the pins with the meter.", "", f"![6.5b]({IMG}/6_5b.png)", "")
w("## Bag 7: power-on, homing, tests", "")
for pid in ("7_1", "7_2", "7_3", "stop"): w(f"### {pid.replace('_', '.')}: {ptitle[pid]}", "", f"![{pid}]({IMG}/{pimg[pid]})", "")
w("## Appendix B: option B (MGN15H rails), kept as the fallback", "", f"![B]({IMG}/B_1.png)", "", f"![B parts]({IMG}/B_2.png)", "",
  "## Open items", "", "- **Wheel stiffness k and creep** (#229): the bench test (pages 0.7, 0.7b: three loads, 24 h hold) decides A or the MGN15H fallback.", "- **Cable route** (R28 chain flat in the gap, no station change): a real listing and outer height (29 mm or less) of a 10 x 15 R28 chain, centre-line or inner radius, drag-rated cables of 3.7 mm OD or less (the USB camera cable is the open one), flex test 10^5 cycles, the arm's sweep over the chain ahead of the plate.",
  "- **Station positions** (#345, #315): beam lines and the 75 mm plate clearance are fixed; where the boards sit is not.", "- **Arm base on the carriage plate** (#61, T11): the 4 M5 holes come from the repo's plate file; the hold-down is PROVISIONAL.",
  "- **Servo mount and pulley hub**: hole patterns are PLACEHOLDERS (measure the servo and horn); the printed stub is the weakest part; no structural check has been run (ask the structural agent).",
  "- **12 V:** decided on paper (own 12 V 3 A supply for the rail servo); the assumed currents need a bench measurement (#400). CarriageConfig.stroke_mm = 2290 for this beam.", "- **Reach with A's plate:** the plate top is 62 mm as in B and the chain is under the plate (nothing above it); a sim reach/clearance check for A has not been run.",
  "- **Insert sizes**: the kit listing was not opened; test pilot holes on scrap.", "- **Belt route, anchors, servo position** are my proposal and untested.", "- **Beam joints** (4 butt joints with outer plates, inner faces flush to 0.05 mm): the wheels cross them 18 times per move; untested.", "")
open(ROOT/"docs/SIMUL_RAIL_BUILD.md", "w").write("\n".join(L)); print(len(L), "lines")
