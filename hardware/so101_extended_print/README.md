# Print kit: the long SO-101 for the chess robot (issue #32)

> **FINAL size (57 mm study, #31 / PR #44, 2026-11-18): stock +125 mm per link, one arm, the same 6 joints**, for every square at 15 degrees tilt or less on boards up to 57 mm squares (59 mm limit).
> Follower and leader get identical links (267.2 mm upper arm, 255.7 mm forearm). **Print ONE link first** (the upper arm), check fit and sag, then the rest.
> The earlier "Extended" +50 mm links are superseded (`stl/superseded_extended_50mm/`, all-green only to about 40 mm squares). Rail and two-station options were not chosen.

Everything to print the long SO-101 at Supernode, Cory Hall. The 6-DoF parts stay in `upstream/` only.

**The short version.** The long arm differs from the stock SO-101 in exactly **two printed parts per arm** (upper arm and forearm); the leader needs the same two. Print the fit gauges and one link first, then the rest, and reuse everything else from the current arm.
On the Bambu X1C at Supernode that is about 7 h 25 m and 213 g of PLA per arm (four prints of 3-4 h, because the links are too long to share a bed).

| Start here | |
| --- | --- |
| `PRINT_DAY.md` | one-page checklist: what to bring, print order, time, what to do if a print fails |
| `PARTS.md` | parts table: file, name, qty, new/replaced/reused, material, time, grams, needed or optional |
| `PRINT_SETTINGS.md` | exact settings, orientation, supports, servo-pocket fit test, warping |
| `SUPERNODE.md` | the printers (Bambu X1C, Prusa MK3S+), access, training, what is not stated |
| `BOM.md` | screws, servos (all 12 V, already owned), supplies, cables, torque margin, the "belts" claim (false), 6-DoF extras |
| `LENGTHENING.md` | how the +125 mm links were made (mesh tool, validated against upstream) and how to change the length again |
| `LEADER.md` | **the long leader (required)**: verified identical links, leader-only differences, droop and spring, stiffness, cables, calibration |
| `ASSEMBLY.md` | order of operations, differences from stock, calibration, software, checklist |
| `SOURCES.md` | upstream licences, commits, what we derived, **why there is no CAD** |
| `stl/` | the files to print (oriented, on the bed): `long_arm/` (the final links), `optional/`, `stock_oriented/`, `candidates/` and `superseded_extended_50mm/` (not for printing) |
| `slicer/` | OrcaSlicer 3MF projects for X1C and MK3S+, estimates (JSON) |
| `upstream/` | untouched upstream files (both Apache-2.0): rabhishek100 STLs, SO-ARM100 STL + STEP |
| `tools/` | scripts that regenerate `stl/`, `slicer/`, the tables and the renders |

Slide deck of every part as oriented for printing, with parts list and totals first:

```bash
cd results/print_kit/feh && feh -F -Z --sort name --caption-path captions   # c toggles the caption
```

## Facts worth knowing up front

- **No CAD exists upstream for the links** (STL only); the +125 mm links are made from the upstream meshes by `tools/lengthen_link.py` (`LENGTHENING.md`). Closest real CAD: SO-ARM100's stock `Upper_arm_SO101.step` / `Under_arm_SO101.step`. See `SOURCES.md`. We did not fake a STEP file.
- **Belts and idlers in rabhishek100's README are not real** for the SO-101 (direct-drive servos). Nothing to tension.
- **The leader gets the same long links** and it is not a drop-in: its shoulder gravity torque is about 1.86 N*m at full stretch (stock 0.85), so **both arms need a shoulder gravity spring** (`LEADER.md`, `BOM.md`).
- **The links are 125 mm longer each**: much more torque on the shoulder and elbow (12 V servos on shoulder_lift and elbow_flex, a spring), cables about +250 mm, a new URDF (`src/robot/arms/make_arm.py --preset long`), a base plate, and **the shared pi0.5 checkpoint was trained on a stock arm** (see `ASSEMBLY.md`).
- **Nothing here has been test-printed.** Estimates and 3MFs come from OrcaSlicer 2.5.1; gauge-test before the real parts.
- **Supernode does not state** its filament, booking or unattended-print rules. Bring PLA and ask (`SUPERNODE.md`).

## 6-DoF variant (not chosen)

`upstream/rabhishek100/stl_files/so101_6dof/SO101_dof6_modified_links_mod.stl` is a single mesh of 4 bodies (not watertight). It has not been split, oriented or sliced
for this kit because #31 chose long links (the 6-DoF upper arm is stock length, so it does not reach further). It adds one STS3215 (bus ID 7) and needs rabhishek100's LeRobot plugin.
Open question upstream: that servo's gear ratio (issue #2 on his repo, unanswered).

## Regenerate

```bash
python -I hardware/so101_extended_print/tools/build_oriented.py     # needs trimesh numpy scipy
```
(see `slicer/README.md` for the slicer steps).

## Results & presentation

- Deck (committed, 25 slides, overview `00_overview.png`): [results/print_kit/feh/](../../results/print_kit/feh/); open it with the command near the top of this page.
- Why this arm: [arm choice](../../src/robot/arms/README.md) and [RESULTS.md](../../RESULTS.md) entry "Arm choice".
- Issue [#32](https://github.com/flhkl1/chess-bot/issues/32), PRs #36, #41, #43, #46 (merged).
- Related: the 57 mm reach and statics/FEA study (branch `arm-57mm`, PR #44, in progress), the pi0.5 retrain for this arm (branch `pi05-extended`, PR #40, in progress), [board geometry](../../docs/board_geometry.md).
- All decks: [docs/PRESENTATIONS.md](../../docs/PRESENTATIONS.md). Project index: [README](../../README.md#subprojects).
