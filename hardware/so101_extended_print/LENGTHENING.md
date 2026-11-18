# Making and changing the link length

**Status: final lengths chosen.** The 57 mm study with board borders (#31, PR #52) decided stock **+150 mm per link** (upper arm 292.2 mm, forearm 280.7 mm; follower and leader identical). It replaced the earlier +125 mm (kept in `stl/candidates/long125/`, enough for a border of 30 mm or less).
- **Upper arm:** `tools/build_spring_anchors.py` stretches the **stock** link by 150 mm in its stock-section span (FEA: 1.4 mm plate-tip deflection at 3 g vs 2.0 mm for thin rails), in the arm agent's world frame, then adds the spring ear and pin: `stl/long_arm/Upper_arm_SO101_plus150_spring.stl`.
- **Forearm:** `tools/make_links.py --upper-total 150 --under-total 150` stretches rabhishek100's Extended forearm in its two-rail span (FEA: either section works, thin rails lighter): `stl/long_arm/Under_arm_SO101_plus150.stl`.
The upstream links are STL only (no CAD), so the new links are made by editing the mesh. `tools/lengthen_link.py` does that; this page says how it works, how it was checked, and what it cannot do. The arm agent has its own helper (`lengthen_stl.py`) and says to print from this tool's output.

## The method

`tools/lengthen_link.py in.stl out.stl --delta MM [--x0 X]`: cut the link at a plane across its long axis, split the triangles that cross it, move one side by `delta`, and join the two cut outlines with a ruled strip, which is exactly a straight extrusion of the cross-section at the cut.
Each side of the cut stays a rigid copy of the original, so the **servo pockets, screw holes and horn interfaces at both ends are preserved exactly**; only the span between the joints grows.
`--list` prints the cut positions where the cross-section is stable (same polygon count, area within 3%, same outline for +-3 mm). By default the tool uses the lightest stable *open* (two-rail) section, not a solid block.
It refuses to write a file unless the result is watertight, consistently wound, exactly `delta` longer, and its volume equals `original + area(cut) x delta`.

`tools/make_links.py --upper-total 110 --under-total 110 --out stl/candidates/plus110` makes both links, laid flat for printing. Totals are the extra length beyond the **stock** link, per link.
Up to +50 mm it stretches the stock link; beyond that it stretches rabhishek100's Extended link further, in the middle of his straight two-rail span, so his lighter design is kept.
The same two files serve the follower and the leader.

## Validation: regenerate the Extended links from stock and compare (`tools/validate_lengthen.py`)

Stock links stretched by the exact upstream difference (upper +50.02 mm, forearm +50.24 mm), aligned to rabhishek100's Extended meshes, surface distance in mm (60k points each way):

| Link | End zones (35 mm at each end: servo pockets and holes) | Whole part, mean / p95 | Volume: regenerated vs upstream |
| --- | --- | --- | --- |
| Upper arm | **mean 0.38 mm, p95 0.73 mm** | 1.5-1.8 / 8.3 mm | 156 cm3 (cut in the two-rail section) vs 121 cm3 |
| Forearm | **mean 0.47 mm, p95 0.87 mm** | 1.2 / 7.0 mm | 134 cm3 vs 114.5 cm3 |

Reading it honestly:
- **The ends match upstream to under 1 mm** (the residual is the bounding-box alignment): the interfaces really are the stock ones, and the tool preserves them. All the tool's results pass the watertight and volume checks.
- **The middle does not match, by design.** rabhishek100's extension is not a plain stretch. He **redesigned the span** into two thin straight rails (about 10 mm wide, 384 mm2 upper / 436 mm2 forearm), whereas stock sections there are 700-1400 mm2. The tool, cutting stock, copies the stock section, so its +50 mm links are **about 35 cm3 (30%) more volume (roughly +15-20 g printed)** than upstream's. That is why `make_links.py` stretches the Extended links beyond +50 mm: it keeps his lighter rails.
- Weight matters for the leader (droop and stiffness, `LEADER.md`) and for follower torque; strength of thin rails over a long span is **not** verified by the tool. The arm agent's FEA (#31) must clear the chosen lengths.
- Tested in `tests/test_lengthen_link.py` (box stretch exact; ends are rigid copies; stock +50 matches upstream ends within 1 mm).

## Limits

- Only the length between joints changes. It cannot change the cross-section, move holes, or add a bracket or a spring mount.
- It extrudes whatever section is at the cut; pick a cut with no holes through it (the candidates are chosen so the section is stable around the cut, which also avoids holes).
- Output is mesh, not CAD, and has not been test-fit: print the fit gauge first, then **one** long link before printing four.
- Printing: links over about 250 mm no longer share an X1C plate (see below).

## Candidates generated before the decision (history; the final choice is `stl/long_arm`)

`stl/candidates/plus110/` (about +60 mm beyond Extended, 252 and 241 mm links) and `stl/candidates/plus125/` (267 and 256 mm). Orca estimates, X1C and MK3S+, PLA, same settings as `PRINT_SETTINGS.md`:

| Candidate | X1C per arm (2 plates, one link each) | MK3S+ per arm | Both arms (4 links) on the X1C |
| --- | --- | --- | --- |
| Extended (+50, current files) | 5 h 31 m, 155 g (1 plate) | 13 h 52 m | 11 h 02 m, 310 g |
| **+110** | 3 h 28 m + 3 h 07 m = **6 h 36 m**, 191 g | 8 h 57 m + 7 h 50 m = 16 h 47 m, 182 g | ~13 h 12 m, ~382 g |
| **+125** | 3 h 35 m + 3 h 10 m = **6 h 45 m**, 199 g | 9 h 19 m + 8 h 26 m = 17 h 45 m, 191 g | ~13 h 30 m, ~398 g |

### Stock-section variants (stiffer, heavier), built because the 57 mm study leans +115 to +125 and the thin rails are compliant

`make_links.py --base stock` stretches the **stock** link, cutting in its strongest stable open section (upper arm x0 about -21, forearm about +21 in stock coordinates, section about 700-800 mm2), instead of the Extended two-rail span. Folders `stl/candidates/plus115_stocksection` (257 and 246 mm) and `plus125_stocksection` (267 and 256 mm); the files end in `_stock`.

| Candidate | Volume upper / forearm | X1C per arm (2 plates) | Both arms on the X1C | MK3S+ per arm |
| --- | --- | --- | --- | --- |
| +115, thin rails (not built; between the two) | - | - | - | - |
| **+115 stock section** | 208 / 204 cm3 | 3 h 50 m + 4 h 08 m = **7 h 58 m**, 224 g | ~15 h 56 m, ~448 g | 9 h 34 m + 10 h 27 m, 215 g |
| **+125 stock section** | 216 / 214 cm3 | 4 h 15 m + 3 h 59 m = **8 h 15 m**, 232 g | ~16 h 30 m, ~464 g | slicing failed in Orca (arrangement); not confirmed |
| +125 thin rails (above) | 149 / 147 cm3 | 6 h 45 m, 199 g | ~13 h 30 m, ~398 g | 17 h 45 m, 191 g |

So the stock section costs about **+33 g per link at +125** (232 vs 199 g per arm, two links) and, for the leader, more weight at the far end (droop and the shoulder spring in `LEADER.md`). The arm agent's hand estimate says the thin-rail span is about 3x less stiff than the stock section; its FEA decides which one to use. Orca estimates only.

Orca put the two longer links on separate X1C plates (the 252-267 mm parts do not leave room for a second one), so each arm is two prints of about 3.5 h. Only the plate/time numbers are estimates.

## To change the length again

1. `python -I tools/make_links.py --upper-total U --under-total D --out stl/<dir> [--base stock]` (totals are mm beyond the stock link; `--base stock` cuts in the stock section).
2. `python3 tools/slice_kit.py <orca AppRun> <orca profiles> <workdir> 1_` with `LINKS_DIR=stl/<dir>` and `tools/estimate_parts.py ...` (see `slicer/README.md`); regenerate tables and deck (`tools/make_tables.py`, `tools/render_parts.py`).
3. Update `PARTS.md`, `PRINT_DAY.md`, `LEADER.md`.
