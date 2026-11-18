# Print kit: modified SO-101 for the chess robot (issue #32)

Everything to print the **Extended SO-101** (upper arm and forearm +50 mm) at Supernode, Cory Hall. #31 decided on the **Extended** arm (2026-11-17); the 6-DoF parts stay in `upstream/` only.

**The short version.** The extended arm differs from the stock SO-101 in exactly **two printed parts**. Print those two (plus a fit gauge and the wrist-camera mount our code assumes) and reuse everything else from the current arm.
On the Bambu X1C at Supernode that is about 6 hours and under 200 g of PLA per arm; the **extended leader is required** (user decision): the same two links again, +5 h 31 m, +155 g, as a second session.

| Start here | |
| --- | --- |
| `PRINT_DAY.md` | one-page checklist: what to bring, print order, time, what to do if a print fails |
| `PARTS.md` | parts table: file, name, qty, new/replaced/reused, material, time, grams, needed or optional |
| `PRINT_SETTINGS.md` | exact settings, orientation, supports, servo-pocket fit test, warping |
| `SUPERNODE.md` | the printers (Bambu X1C, Prusa MK3S+), access, training, what is not stated |
| `BOM.md` | screws, servos (all 12 V, already owned), supplies, cables, torque margin, the "belts" claim (false), 6-DoF extras |
| `LEADER.md` | **the extended leader (required)**: verified identical links, leader-only differences, droop risk and mitigations, cables, calibration, two-session print plan |
| `ASSEMBLY.md` | order of operations, differences from stock, calibration, software, checklist |
| `SOURCES.md` | upstream licences, commits, what we derived, **why there is no CAD** |
| `stl/` | the files to print (oriented, on the bed): `new_extended/`, `optional/`, `stock_oriented/` |
| `slicer/` | OrcaSlicer 3MF projects for X1C and MK3S+, estimates (JSON) |
| `upstream/` | untouched upstream files (both Apache-2.0): rabhishek100 STLs, SO-ARM100 STL + STEP |
| `tools/` | scripts that regenerate `stl/`, `slicer/`, the tables and the renders |

Slide deck of every part as oriented for printing, with parts list and totals first:

```bash
cd results/print_kit/feh && feh -F -Z --sort name --caption-path captions   # c toggles the caption
```

## Facts worth knowing up front

- **No CAD exists upstream for the extended links** (STL only). Closest real CAD: SO-ARM100's stock `Upper_arm_SO101.step` / `Under_arm_SO101.step`. See `SOURCES.md`. We did not fake a STEP file.
- **Belts and idlers in rabhishek100's README are not real** for the SO-101 (direct-drive servos). Nothing to tension.
- **The leader must be extended too** and it is not a drop-in: see `LEADER.md` (a longer leader carries ~30-40% more gravity load on shoulder and elbow while its servos are unpowered, so do the droop test).
- **The extended links lengthen the arm by 50 mm each**: more torque on the shoulder and elbow, possibly longer cables, a new URDF, and **the shared pi0.5 checkpoint was trained on a stock arm** (see `ASSEMBLY.md`).
- **Nothing here has been test-printed.** Estimates and 3MFs come from OrcaSlicer 2.5.1; gauge-test before the real parts.
- **Supernode does not state** its filament, booking or unattended-print rules. Bring PLA and ask (`SUPERNODE.md`).

## 6-DoF variant (not chosen: #31 picked Extended)

`upstream/rabhishek100/stl_files/so101_6dof/SO101_dof6_modified_links_mod.stl` is a single mesh of 4 bodies (not watertight). It has not been split, oriented or sliced
for this kit because #31 leans Extended (the 6-DoF upper arm is stock length, so it does not reach further). It adds one STS3215 (bus ID 7) and needs rabhishek100's LeRobot plugin.
If #31 picks 6-DoF or the combination, this section gets the same treatment as the Extended parts. Open question upstream: that servo's gear ratio (issue #2 on his repo, unanswered).

## Regenerate

```bash
python -I hardware/so101_extended_print/tools/build_oriented.py     # needs trimesh numpy scipy
```
(see `slicer/README.md` for the slicer steps).

## Results & presentation

- Deck (committed, 25 slides, overview `00_overview.png`): [results/print_kit/feh/](../../results/print_kit/feh/); open it with the command near the top of this page.
- Why this arm: [arm choice](../../src/robot/arms/README.md) and [RESULTS.md](../../RESULTS.md) entry "Arm choice".
- Issue [#32](https://github.com/flhkl1/chess-bot/issues/32), PRs #36, #41, #43 (merged).
- Related: the 57 mm reach and statics/FEA study (branch `arm-57mm`, PR #44, in progress), the pi0.5 retrain for this arm (branch `pi05-extended`, PR #40, in progress), [board geometry](../../docs/board_geometry.md).
- All decks: [docs/PRESENTATIONS.md](../../docs/PRESENTATIONS.md). Project index: [README](../../README.md#subprojects).
