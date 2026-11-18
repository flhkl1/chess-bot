# Structural verification of the long-arm SO-101 (issue #53)

Results and verdict: [`docs/STRUCTURAL_VERIFICATION.md`](../../../../docs/STRUCTURAL_VERIFICATION.md). Deck: `results/structural/feh/`. Raw numbers: `results/structural/*.json`, `results/structural/fe/*.json`.

## Tools (no root; `~/.local/opt/`)
| tool | where | use |
|---|---|---|
| CalculiX 2.23 (`ccx`) | `~/.local/opt/ccx` (micromamba, conda-forge, 86 MB) | all solid FEA (C3D8I bricks, C3D10 tets), orthotropic per-element FDM materials |
| gmsh 4.15, scikit-fem 12, pyamg | `~/.local/opt/fea` | tet meshes (original STLs), independent P2 solve (`skfem_check.py`) |
| pymeshfix, tetgen, fast-simplification, scikit-image | `~/.local/opt/fea_tetgen` | STL repair for the voxel mesher (`vox.py`); TetGen/gmsh could not tetrahedralise the print kit's forearm / spring-ear plate (sliver facets) |
| MuJoCo 3.12 | chess-bot venv | rigid-body interface wrenches, servo torques, Jacobians |

## Files
| file | what |
|---|---|
| `common.py` | frames (print frame <-> MuJoCo body frame, validated against hole centres and servo pocket), materials, `stl_path(link, ext, spring)`, parametric in (dU, dF) |
| `loads.py` | MuJoCo model for any (dU, dF), shoulder spring as an external force, per-link interface wrenches in the print frame (checked: axis moment = qfrc_inverse to 1e-15), `servo_torque` |
| `cases.py` | load cases: far-reach static, scanned worst static, torque-capped dynamic, TCP-blocked stall in 5 directions, pan stall, leader hand force |
| `sections.py`, `handcalc.py` | rasterised STL cross-sections with shell/infill, Euler-Bernoulli hand beams for every link and case |
| `mesh.py`, `vox.py`, `link_model.py`, `fe.py`, `run_fe.py` | meshing (gmsh tets or voxel bricks), shell-fraction per element from the slicer settings, load distribution on hole walls / pocket linings, CalculiX input/output, per-region results |
| `bracket.py` | shoulder bracket (Rotation_Pitch with the printed spring post) FE |
| `skfem_check.py` | the same case solved with scikit-fem (P2) vs CalculiX |
| `tcp_budget.py`, `spring_signfix.py` | TCP error budget over the 8x8 board (backlash, encoder, gear-lash side), spring preload/anchor study |
| `checks.py` | horn screws, ear screws, creep/fatigue allowables |
| `stability_whole.py` | tipping, sliding, plate stiffness, base designs |
| `plots.py`, `make_deck.py` | figures and the feh deck |

## Run
```bash
cd src/robot/analysis
dibs submit --cpus 3 --mem 4G --time 20m -- python structural/run_fe.py --du 140 --df 150 --link fore --vox 1.5 --tag v15
dibs submit --cpus 3 --mem 4G --time 20m -- python structural/run_fe.py --du 140 --df 150 --link upper --spring-stl --vox 1.5 --tag v15
python structural/cases.py 140,150; python structural/handcalc.py 140,150; python structural/tcp_budget.py --ext 140,150
```
Heavy jobs go through `dibs`; keep RAM requests at 3-4 GB (the voxel meshes at 1.5 mm are 55-80k bricks).
