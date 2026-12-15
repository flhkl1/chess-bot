# Print materials for the long follower (issue #32; study 2026-11-18)

> **SUPERSEDED (2026-11-20): the user chose PLA only on the Bambu X1C, so ASA is dropped and the decision below no longer applies.** This study is kept as the record of why heat is the key risk: with PLA the servo-pocket walls must be shown to stay cool (test T7, a hard pass/fail gate: pocket wall below 45 C), not fixed by another plastic. The ASA, PETG and CF-nylon rows are history. The PLA numbers (sag 3.9 mm with Bambu PLA Basic data-sheet E, 2.0 and 1.6 sustained SF at a 55 C wall for the bracket and the upper-arm yoke, both FAIL at 55 C) are the starting point of the PLA recompute **#136**, which is open: masses, FE with interlayer strength, creep under the spring preload, heat and spring sizing. Nothing in this file is final.


**Earlier decision (user, 2026-11-18; SUPERSEDED, see the banner): ASA on the Bambu X1C.**

The question was: PLA is the baseline of the structural study, but servo cases reach 60-70 C near stall and PLA softens at 54-57 C. Could a different plastic (ABS, ASA, PETG, carbon-fibre filled PETG or nylon) be better, and can infill or perimeters be changed region by region for strength? All numbers below come from the same CalculiX model as `docs/STRUCTURAL_VERIFICATION.md` (honest FDM model: per-element shell fraction, anisotropic layer strength with the 50% inter-layer knock-down, the same load cases), with only the material constants changed. Code: `src/robot/analysis/structural/materials_study.py` (`run_fe.py --mat <X>_TDS`), results: `results/structural/materials/materials_table.json`, `results/structural/fe/{fore,upper}_e140_150_mat_*.json`.

## 1. Material constants (Bambu Lab technical data sheets, dry 100%-infill specimens, ISO 527 / ISO 75)

| material | data sheet | E xy / z (MPa) | tensile xy / z (MPa) | Tg (C) | HDT 1.8 / 0.45 MPa (C) | density (g/cm3) |
| --- | --- | --- | --- | --- | --- | --- |
| PLA Basic | [V2.0](https://cdn.shopify.com/s/files/1/0380/5149/files/Bambu_PLA_Basic_Technical_Data_Sheet.pdf) | 2680 / 2160 | 39 / 35 | 60 | 54 / 57 | 1.24 |
| PETG Basic | [V2.0](https://cdn.shopify.com/s/files/1/0380/5149/files/Bambu_PETG_Basic_Technical_Data_Sheet.pdf) | 1460 / 1120 | 48 / 39 | 68 | 65 / 69 | 1.25 |
| ABS | [V2.0](https://cdn.shopify.com/s/files/1/0584/7236/6216/files/Bambu_ABS_Technical_Data_Sheet.pdf) | 2200 / 1960 | 41 / 32 | N/A (about 102, estimate) | 84 / 87 | 1.05 |
| **ASA** | [V2.0](https://cdn.shopify.com/s/files/1/0584/7236/6216/files/Bambu_ASA_Technical_Data_Sheet.pdf) | 2450 / 2120 | 52 / 35 | N/A (about 115, estimate) | 92 / 100 | 1.05 |
| PETG-CF | [V2.0](https://cdn.shopify.com/s/files/1/0380/5149/files/Bambu_PETG-CF_Technical_Data_Sheet.pdf) | 2460 / 1340 | 59 / 38 | 68 | 68 / 74 | 1.25 |
| PAHT-CF | [V2.0](https://cdn.shopify.com/s/files/1/0380/5149/files/Bambu_PAHT-CF_Technical_Data_Sheet.pdf) | 3860 / 2180 | 88 / 64 | 70 | 170 / 194 | 1.06 |
| PA6-CF | [V3.0](https://cdn.shopify.com/s/files/1/0584/7236/6216/files/Bambu_PA6-CF_Technical_Data_Sheet.pdf) | 4430 / 2170 | 102 / 48 | 68 | 164 / 186 | 1.09 |

Caveats you should know: the sheets are the vendor's own samples ("for design reference"); the nylon-CF values are **dry and annealed** (a damp nylon part has a lower modulus and Tg); ASA/ABS Tg is "N/A" on the sheets, so the creep model uses HDT(0.45 MPa) + 15 K; G_xz = 0.37 E_z and the layer shear strength = 0.6 x the z tensile strength follow the PLA row of the earlier study; the 50% inter-layer knock-down (sensitivity 40-60%) is applied to every material. **Our earlier PLA numbers (E 3200 MPa) were optimistic: Bambu PLA Basic is 2680 MPa, so PLA link sag is 3.9 mm, not 3.3 mm.**

## 2. Results (follower, +140/+150 mm links, spring on; SF targets: sustained 3, transient 2)

| material | TCP sag (mm, worst of 128 poses) | forearm transient SF | upper arm transient SF | upper-arm yoke, sustained with creep at a pocket wall of 45 / 55 / 65 C | shoulder bracket sustained at 55 C | wall temperature limit (HDT 1.8 - 10 K) |
| --- | --- | --- | --- | --- | --- | --- |
| PLA | 3.9 | 4.9 | 3.3 | 2.4 / **1.6** / **1.2** FAIL | **2.0** FAIL | 44 C |
| PETG | 7.2 | 5.5 | 3.7 | 3.3 / 2.5 / 1.6 | 3.1 | 55 C |
| ABS | 4.8 | 4.4 | 3.0 | 3.2 / 3.0 / 2.7 | 3.7 | 74 C |
| **ASA** | **4.3** | **4.8** | **3.3** | **3.7 / 3.4 / 3.2** | **4.3** | **82 C** |
| PETG-CF | 4.3 | 5.7 | 3.6 | 3.3 / 2.6 / 1.7 | 3.0 | 58 C |
| PAHT-CF | 2.7 | 9.6 | 6.1 | 5.7 / 4.7 / 4.7 | 5.4 | 160 C |
| PA6-CF | 2.4 | 7.4 | 4.6 | 4.3 / 3.6 / 3.6 | 4.1 | 154 C |

How to read it:
- **Stiffness (placement accuracy).** TCP sag scales with 1/E_xy of the material (hand-beam model, 3.29 mm at E = 3200); the FE distal rotation of the links agrees within 4% (PLA 1.20x, ASA 1.30x, PETG 2.2x, PAHT-CF 0.86x, PA6-CF 0.77x of the earlier PLA run). ASA costs 0.4 mm of sag against Bambu PLA. PETG doubles the sag: wrong for the long links.
- **Strength.** Transient SFs (servo stall in five directions) are 3.0-9.6 for every material; the weakest spot of the upper arm is the horn-hole yoke (layer adhesion), as in the earlier study. The links are never limited by their long spans.
- **Heat and creep (the real differentiator).** "Sustained" is the creep-adjusted index: SF on the short-term strength x f(T)/0.35, with f the 1-year creep-rupture fraction (PLA anchors from `docs/STRUCTURAL_VERIFICATION.md` section 6: 0.35 at 23 C, 0.20 at 45 C; same shape in (T - 23)/(Tg - 15 - 23) for the others, falling toward 0.10 at Tg for amorphous plastics, an estimate). The pocket-wall temperature is not known yet (T7 in `docs/USER_CHECKLIST.md`); 45 / 55 / 65 C bracket it. PLA fails at a 55 C wall; PETG and PETG-CF are marginal (they only buy 11-14 K of HDT); ABS, ASA and the CF nylons pass.
- Each link is ONE printed part and both its ends hold servos, so "stiff plastic for the plates, a heat-resistant one next to the servos" cannot be done inside a link (the two-piece links could, but add a splice). ASA is the best single-material choice that is both stiff enough (+0.4 mm) and printable on a machine we can reach.
- **Mixed plan that beats a single material?** Not worth it: the only mixed option with a real gain is PAHT-CF for the links (sag 2.7 mm instead of 4.3 mm) which costs drying at 80 C, a 0.6 mm nozzle recommendation, and moisture sensitivity; ASA everywhere is simpler and passes every gate. If the measured sag (T1) or backlash budget (T8) shows the 4.3 mm is too much, **PAHT-CF is the upgrade** for the two links; PA6-CF is not recommended (hygroscopic: the modulus and Tg drop in room air).

## 3. Printability at Supernode (246 Cory Hall)

| | Bambu X1C | Prusa MK3S+ |
| --- | --- | --- |
| frame | fully enclosed, active chamber heating off but door and lid closed hold the heat | open frame |
| nozzle | **hardened-steel 0.4 mm** (Supernode equipment page): fine for carbon fibre | brass 0.4 mm: no carbon fibre |
| bed | textured PEI | textured or smooth PEI |
| PLA, PETG | yes (PLA: door open or lid off) | yes |
| **ASA / ABS** | **yes: door closed, bed 90-100 C, nozzle 240-270 C, 5 mm brim on the long parts (in the 3MFs); dry the spool 8 h at 80 C** | no (corners lift, layers split on 280 mm parts) |
| PETG-CF | yes (hardened nozzle) | no |
| PAHT-CF / PA6-CF | yes with a dry spool (80 C, 8-12 h), nozzle 260-290 C, bed 80-100 C, PVP glue, chamber 45-60 C (Bambu sheet recommends a 0.6 mm nozzle; 0.4 mm works but clogs more easily) | no |
| fumes | **ASA/ABS release styrene: the user must get Supernode's OK first.** PLA/PETG: negligible | same |
| shrinkage | ASA shrinks more than PLA: **re-run the servo-pocket gauge in ASA** (`PRINT_SETTINGS.md`) | |

The long one-piece links (282 / 281 mm) fit only the X1C. The MK3S+ files in `slicer/prusa_mk3s_projects/PLA/` are the two-piece fallback (PLA only, see `README.md` "Two-piece links").

## 4. Per-region strength: what the FE says about perimeters and infill

The slicer can raise perimeters and infill inside a modifier volume while the rest of the part keeps cheap settings. The FE model has a per-element shell fraction, so the effect can be measured (ASA, 2.4 mm bricks, same load cases; run with `STRUCT_WALLS=n STRUCT_INFILL_E=x run_fe.py ... --mat ASA_TDS --tag ...`, aggregated by `region_study.py`, results in `results/structural/materials/region_study.json`). Minimum safety factor in the region, sustained / transient (targets 3 / 2); rotation = distal rotation of the link at the far pose, proportional to the TCP sag it causes:

Upper arm (with the spring ear):

| variant | yoke / horn holes | servo-pocket end | long span | transitions incl. spring-ear root | rotation (mrad) |
| --- | --- | --- | --- | --- | --- |
| 4 walls, 20% (baseline) | 4.2 / 3.0 | 25.4 / 4.6 | 12.5 / 7.6 | 15.6 / 8.8 | 6.79 |
| 6 walls, 20% | 4.3 / 3.0 | 31.1 / 5.0 | 13.2 / 8.7 | 17.7 / 9.5 | 6.30 (-7%) |
| 8 walls, 20% | 4.3 / 3.0 | 32.1 / 5.1 | 13.5 / 9.1 | 18.3 / 9.8 | 6.07 (-11%) |
| 4 walls, 40% | 4.3 / 3.1 | 28.5 / 5.0 | 14.3 / 8.9 | 21.2 / 9.4 | 5.46 (-20%) |
| 6 walls, 40% | 4.4 / 3.1 | 32.8 / 5.2 | 14.8 / 10.0 | 24.5 / 9.9 | 5.21 (-23%) |

Forearm:

| variant | yoke / horn holes | servo-pocket end | long span | transitions | rotation (mrad) |
| --- | --- | --- | --- | --- | --- |
| 4 walls, 20% (baseline) | 12.0 / 4.8 | 114 / 16.8 | 27.0 / 10.9 | 35.6 / 13.9 | 5.17 |
| 6 walls, 20% | 12.1 / 4.8 | 119 / 14.1 | 27.9 / 11.1 | 36.7 / 14.2 | 4.73 (-8%) |
| 8 walls, 20% | 12.1 / 4.9 | 121 / 21.6 | 29.2 / 11.7 | 37.3 / 14.5 | 4.49 (-13%) |
| 4 walls, 40% | 13.9 / 5.6 | 118 / 20.4 | 29.6 / 11.9 | 44.3 / 17.2 | 4.23 (-18%) |
| 6 walls, 40% | 13.9 / 5.6 | 122 / 19.8 | 31.0 / 12.5 | 45.2 / 17.7 | 4.00 (-23%) |

Findings (this refutes the folk rule "more perimeters at the weak spots"):
1. **The weak spot is not helped by perimeters or infill.** The yoke (horn holes) interlayer SF is 4.2 sustained / 3.0 transient on the upper arm in every variant (+-5%): the prongs are already solid shell, so the limit is the layer adhesion of the material and the print orientation, not the wall count. The cures for that spot are the material (ASA's heat and creep margin: section 2) and, if the T2 horn-torque test shows cracks, printing the yoke piece standing on its cheek (as was done for the old leader pieces; the splice makes this possible).
2. **Every region already meets the targets** with the baseline (4 walls, 20%): upper-arm minimum 4.2 sustained (3 target) and 3.0 transient (2). The spring-ear root is inside "transitions": 15.6 / 8.8 (the 6 mm octagon pin itself is a hand calculation in `README.md`, SF 3.0 across layers at 31.7 N).
3. **Infill is the stiffness lever, not strength**: 40% gyroid instead of 20% cuts the link rotation (and so the sag it causes) by 18-20%, and 6 walls on top add 3-5% more. The long spans carry the bending, which is why the modifiers in the project files sit on the **long spans**, not on the ends: 40% infill over the span of both links. Estimated effect on the TCP sag with ASA: 4.3 mm -> about 3.5 mm (rotation ratio 0.80-0.82). Cost (Orca estimates, ASA): the forearm goes from about 3 h 27 m / 87 g to 4 h 38 m / 95 g and the upper arm from about 5 h 19 m / 133 g to 7 h 39 m / 141 g (baselines scaled from the earlier PLA kit estimates by density); delete the modifier if the time matters more than 0.8 mm of sag.
4. Walls are cheap strength at the servo-pocket end (SF x1.2) but that region is at 25-120 sustained, nowhere near limiting.

| region | modifier in the project files | why |
| --- | --- | --- |
| long span of each link (upper arm y 46-238 mm, forearm x 48-232 mm in the STL frame) | 40% gyroid infill | stiffness: -18..-20% link rotation (FE) |
| yoke ends, pocket ends, spring-ear root | none (baseline 4 walls, 5 on the upper arm) | FE: more walls or infill change the yoke SF by less than 5% |
| splice zone (two-piece links on the MK3S+) | none; reaming to 3.0 mm and the dowels carry it (bearing SF >= 14.7) | |

## 5. Project files (Bambu Studio for the X1C, PrusaSlicer for the MK3S+)

`slicer/bambu_x1c_projects/<ASA|PLA>/*.3mf` (open in Bambu Studio or OrcaSlicer): filament preset (Bambu ASA / Bambu PLA Basic), textured PEI plate, 0.2 mm, tree supports at 45 degrees, brim 5 mm (ASA), a modifier volume "span stiffness" (40% infill) visible in the object list, plate arranged diagonally for the long links. G-code is not embedded (re-slice with one click; the estimates are in `slicer/projects_estimates.json` and in the table in `PRINT_DAY.md`).
`slicer/prusa_mk3s_projects/PLA/*.3mf` (PrusaSlicer 2.8): Prusament PLA, MK3S+ preset, 0.2 mm QUALITY, gyroid 20%, organic supports, modifier volumes, embedded print config. Generated by `tools/build_project_3mfs.py` (Orca CLI, validated by slicing every project: no error) and `tools/build_prusa_projects.py` (PrusaSlicer 2.8.1 CLI, validated by slicing every project). **Not opened in the GUI of either slicer by us** (no display here): if a file does not load, import the STLs in `stl/` and apply `PRINT_SETTINGS.md`.
