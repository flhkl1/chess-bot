# Print materials for the long follower (issue #32; study 2026-11-18)

**Decision (user, 2026-11-18): ASA on the Bambu X1C for the two long links, the shoulder bracket and the base capture frame.** PLA stays for the fit gauges, the wrist camera mount and the bring-up fallback.
**Before print day, confirm with Supernode that ASA may be printed on the X1C** (styrene fumes; their site states no policy). Print the forearm first as the warp test.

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

## 4. Per-region strength: modifiers, not a different plastic

The slicer lets you raise perimeters and infill inside a modifier volume while the rest of the part keeps its cheap settings. The FE model has a per-element shell fraction, so it can quantify the effect (run: `STRUCT_WALLS=n STRUCT_INFILL_E=x python run_fe.py ... --mat ASA_TDS --tag ...`; the tag table below). Where: the places the structural study found weakest.

| region | why | modifier in the project files |
| --- | --- | --- |
| yoke ends of both links (horn holes, servo pockets) | layer adhesion at the horn holes, the hottest zone (touches the servo) | box over the last 46-50 mm: 6 perimeters, 30% infill |
| spring-ear root on the upper arm | layer adhesion, sharp-corner hot spot | box over the ear root: 8 perimeters, 100% infill |
| splice dowel zone (two-piece links only) | dowel bearing on the hole walls | box around the dowel holes: 6 perimeters, 40% infill |
| everything else | long spans are never limiting (stress SFs 5-24) | 4 perimeters, 20% gyroid (5 on the bracket, 6 on the frame) |

FE of the effect (ASA, 2.4 mm bricks, minimum safety factor in the region over the sustained / stall cases): see section 6 (filled when the runs finish).

## 5. Project files (Bambu Studio for the X1C, PrusaSlicer for the MK3S+)

`slicer/bambu_x1c_projects/<ASA|PLA>/*.3mf` (open in Bambu Studio or OrcaSlicer): filament preset (Bambu ASA / Bambu PLA Basic), textured PEI plate, 0.2 mm, tree supports at 45 degrees, brim 5 mm (ASA), modifier volumes visible in the object list ("yoke end", "spring ear root"), plate arranged diagonally for the long links. G-code is not embedded (re-slice with one click; the estimates are in `slicer/projects_estimates.json` and in the table in `PRINT_DAY.md`).
`slicer/prusa_mk3s_projects/PLA/*.3mf` (PrusaSlicer 2.8): Prusament PLA, MK3S+ preset, 0.2 mm QUALITY, gyroid 20%, organic supports, modifier volumes, embedded print config. Generated by `tools/build_project_3mfs.py` (Orca CLI, validated by slicing every project: no error) and `tools/build_prusa_projects.py` (PrusaSlicer 2.8.1 CLI, validated by slicing every project). **Not opened in the GUI of either slicer by us** (no display here): if a file does not load, import the STLs in `stl/` and apply `PRINT_SETTINGS.md`.
