"""docs/SIMUL_RAIL_BUILD.md from the same text as the PNG pages.  python md_build.py <repo root>"""
import json, sys, pathlib
import rail_content as T
ROOT = pathlib.Path(sys.argv[1]); WORK = pathlib.Path.home()/".cache/claude-scratch/railman/work"
IMG = "../hardware/simul_rail/manual/pages"
meta = {m["id"]: m for m in json.load(open(WORK/"steps_meta.json"))}
L = []
def w(*a): L.extend(a)
w("# Simul rail on a 2x4 deck: build manual (DRAFT)", "",
  "> **DRAFT, not final, not verified on hardware.** " + T.DRAFT, "",
  "A LEGO-style manual: every page is a picture first, with the parts of the step and a short caption. The PNG pages are in `hardware/simul_rail/manual/pages/` (index: `manifest.json`, one PDF). This file repeats the same text so it can be searched and printed. "
  "Options and prices are in [`SIMUL_RAIL_BUILD_OPTIONS.md`](SIMUL_RAIL_BUILD_OPTIONS.md); the design reasons are in [`SIMUL_RAIL.md`](SIMUL_RAIL.md) (3f, 3g, 3h, 4, 5).", "",
  "![overview](" + IMG + "/cover.png)", "",
  "## Which carriage is this manual for", "",
  "- **Decided 2026-11-23 (user): lean B-wood**, V-wheels on 2040 V-slot beams and an STS3215 servo as the drive, **conditional on the wheel bench test (#229), which has never been run** (it needs the user). `SIMUL_RAIL.md` sections 3f and 4.1 recommend MGN15H rails, and every printed part in `hardware/simul_rail/stl` is for the MGN15H + NEMA17 build.",
  "- **This draft builds option B (MGN15H rails + NEMA17 + GT2 + SKR Mini E3)** for bags 2 to 7, because the repo's parts and the layout file `layout_Bwood.json` are for it, and option A's wheels have no test result. Bags 0 and 1, the inserts, the cable lane and the safety page are common to both. Option A is described in `SIMUL_RAIL_BUILD_OPTIONS.md` and will get its own bags 2 to 5 if the user chooses it.", "",
  "## What is fixed and what is not", "", "**Does not depend on the station positions:** " + "; ".join(T.DEPENDS["independent"]) + ".", "",
  "**Depends on them (open: #345, #315, #61):** " + "; ".join(T.DEPENDS["depends"]) + ".", "",
  "## Constraint: everything on top", "",
  "Nothing is routed through the deck and nothing is done under it. The B-wood layout's underslung cable chain through a 12 mm slot is replaced by a flat chain on a tray beside the beam (bag 6, `6_2a`): it needs a 35 mm strip, so the boards' near edge must be at least 75 mm from the beam line, which is true for a pan axis 100 mm from the playing area and a 25 mm border (not for 80 mm). The chain top is 71 mm high: 9 mm under the arm's shoulder-bracket sweep; **not checked against the arm in the sim**.", "",
  "## Bag 0: parts, tools, inserts", "", "### Buy (estimates, nothing ordered)", "", "| item | qty | spec | source / note |", "|---|---|---|---|")
for r in T.BUY: w("| " + " | ".join(r) + " |")
w("", "### Make", "", "| item | qty | spec | how |", "|---|---|---|---|")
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
SECT = {"1": "Bag 1: the 2x4 deck", "2": "Bag 2: beam", "3": "Bag 3: MGN15H rails", "4": "Bag 4: carriage", "5": "Bag 5: drive", "6": "Bag 6: limits and cables"}
last = None
pages_json = json.load(open(ROOT/"hardware/simul_rail/manual/manifest.json"))["pages"]
pimg = {p["id"]: p["image"] for p in pages_json}
order = ["1_1", "1_1b"] + [m for m in meta] + []
w("## Steps", "")
for pid in ["1_1", "1_1b"]:
    if pid in pimg: w(f"### {pid.replace('_', '.')}: {[p for p in pages_json if p['id'] == pid][0]['title']}", "", f"![{pid}]({IMG}/{pimg[pid]})", "")
for sid, m in meta.items():
    sect = SECT.get(sid.split(".")[0])
    if sect != last: w(f"## {sect}", ""); last = sect
    w(f"### {sid}: {m['title']}", "", f"![{sid}]({IMG}/step_{sid.replace('.', '_')}.png)" if f"step_{sid.replace('.', '_')}" in pimg else f"![{sid}]({IMG}/{pimg.get('s'+sid.replace('.', '_'), 'missing.png')})", "",
      "**" + m["caption"] + "**", "", "Parts: " + "; ".join(f"{q} x {lab}" for _, lab, q in m["parts"]) + ".", "")
    for n in m["notes"]: w("- " + n)
    w("")
for pid in ("4_1", "5_5", "6_2a", "6_4", "7_1", "7_2", "7_3", "stop"):
    if pid in pimg: w(f"### {pid.replace('_', '.')}: {[p for p in pages_json if p['id'] == pid][0]['title']}", "", f"![{pid}]({IMG}/{pimg[pid]})", "")
w("## Open items", "", "- **Wheels or rails (A or B)**: user decision pending; the wheel bench test is #229.", "- **Station positions** (#345, #315): where the boards sit; the beam line and the 80 to 100 mm distance are fixed, nothing else.",
  "- **Arm base on the carriage plate** (#61, T11): the 4 M5 holes come from the repo's plate file; the hold-down is PROVISIONAL.", "- **Controller**: the SKR Mini E3 + Marlin proposal has no driver in the repo.", "- **Cable chain lane** versus the arm's sweep: not checked in the sim.",
  "- **Insert sizes**: the kit listing was not opened; test pilot holes on scrap.", "- **Belt path and anchors** (side belt, posts, S-bend round two idlers) are my proposal and untested; the repo's plate STL assumes a belt through slots at y = 0.", "")
open(ROOT/"docs/SIMUL_RAIL_BUILD.md", "w").write("\n".join(L))
print(len(L), "lines")
