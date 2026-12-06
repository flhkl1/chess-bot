# Sources, licences and what we changed

Everything under `upstream/` is an unmodified copy of a file from one of the two repositories below, both **Apache-2.0**
(`upstream/rabhishek100/LICENSE`, `upstream/SO-ARM100/LICENSE`; this folder's `LICENSE` is the same text).
Files under `stl/` are **derived** from them (split, moved to the bed, re-oriented; no geometry edited). Apache-2.0 section 4(b)
asks us to say so: this is that statement.

| Upstream | Commit we copied | Files used |
| --- | --- | --- |
| [rabhishek100/so101-6dof-and-extended-versions](https://github.com/rabhishek100/so101-6dof-and-extended-versions) | `4431247328acc333ab40fc4b202ffda1646660d0` (committed 2025-11-03) | `stl_files/so101_extended/SO101_extended_links_mod.stl` (+ its PNG render), `stl_files/so101_6dof/SO101_dof6_modified_links_mod.stl`, README, `lerobot_robot_so101e/README.md` |
| [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) | `a758567c3978dfeefe282ede0500085a48fe8f78` (2026-10-06) | `STL/SO101/Individual/*` (15 parts we use, including the three leader-only parts), `STL/SO101/Leader/Prusa_Leader_SO101.stl`, `STL/SO101/Follower/Prusa_Follower_SO101.stl`, `STL/Gauges/*`, `STEP/SO101/*` (the 12 parts), `Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module`, `Optional/Overhead_Cam_Mount_32x32_UVC_Module`, `Optional/Overhead_Cam_Mount_Webcam`, README |

Not copied because they are large (link instead): the rabhishek100 assembled reference STLs (`S101_extended_assembled_mod.stl` 61 MB,
`SO101_dof6_assembled_mod.stl` 62 MB), SO-ARM100's `STEP/SO101/SO101 Assembly.step` (20 MB), `STL/SO101/Individual/SO101 Assembly.stl` (38 MB)
and the Ender follower plate (25 MB).

## What `stl/` is derived from

| File(s) | From | Change |
| --- | --- | --- |
| `stl/superseded_extended_50mm/Upper_arm_SO101_extended.stl`, `Under_arm_SO101_extended.stl` (superseded) | the two bodies of `SO101_extended_links_mod.stl` | split into one file per link; laid flat on the bed (face chosen for the least overhang area, see `tools/build_oriented.py`); no geometry change |
| `stl/stock_oriented/*.stl` | the 11 bodies of `Prusa_Follower_SO101.stl` and the 3 leader-only bodies of `Prusa_Leader_SO101.stl` (already arranged for printing, z up, by TheRobotStudio) | split into one file per part, each moved to the origin |
| `stl/optional/wrist_hexnut_camera_mount.stl` | `Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module/stl/SO-ARM101_camera_wrist_mount.stl` | unchanged copy (upstream: "print as oriented in the STL") |
| `src/robot/assets/wrist_hw/camera_module.stl` (sim only) | `Simulation/SO101/assets/wrist_camera_so101_v1.stl` at `a758567c3978dfeefe282ede0500085a48fe8f78` (fetched 2026-11-20) | unchanged copy (Apache-2.0, same licence text as `upstream/SO-ARM100/LICENSE`); poses in `src/robot/wrist_hw.py` are from that repo's `so101_new_calib_camera.xml` |
| `src/robot/assets/wrist_hw/mount_c0..7.stl` (sim only) | the hex-nut mount STL above | derived: 8 convex pieces for the collision model by CoACD (`decompose_mount.py`); not printed |
| `stl/optional/overhead_*.stl` | `Optional/Overhead_Cam_Mount_*/stl/*.stl` | those STLs are in assembled pose, so laid flat the same way; the long side is along X |

`tools/build_oriented.py` regenerates all of `stl/` from `upstream/`. `slicer/` is produced by `tools/slice_kit.py` and `tools/estimate_parts.py`.

| `stl/long_arm/Upper_arm_SO101_plus140_spring.stl` | stock `Upper_arm_SO101.stl` | stretched +140 mm by `tools/lengthen_link.py` in its stock section (world-frame cut z about 203 mm), spring ear and pin added by `tools/build_spring_anchors.py`, then laid flat (`LENGTHENING.md`) |
| `stl/springs/Rotation_Pitch_SO101_springpost.stl` | stock `Rotation_Pitch_SO101.stl` | strut and pin added (`tools/build_spring_anchors.py`), then oriented lift-axis up |
| `stl/long_arm/Under_arm_SO101_plus150.stl` | the forearm body of `SO101_extended_links_mod.stl` | stretched a further +100 mm in its two-rail span (cut x0 about 2.6 mm) to stock +150, then laid flat |
| `stl/candidates/*` | same sources | other lengths and sections tried for the 57 mm decision; **not for printing** |

## CAD: there is no CAD for the extended links

rabhishek100 publishes **STL meshes only** for both variants. There is no STEP, Fusion, Onshape or other parametric file in the repo,
its two issues, its README, or the YouTube short it links (checked 2026-11-17). We have not converted the mesh to STEP: a triangle-mesh "STEP" is not
real CAD and cannot be edited like one.

The closest real CAD is the stock links in SO-ARM100:
`upstream/SO-ARM100/STEP/SO101/Upper_arm_SO101.step` and `Under_arm_SO101.step` (plus the 10 other stock parts, and the hex-nut camera mount's
`SO-ARM101_camera_wrist_mount.step`). If you ever need to change the extended links, stretch those STEP files by 125 mm in CAD (the
`stl/long_arm` STLs are the geometric reference to check against), or ask the repo author whether he has the source CAD (open an issue on his repo).
