# Slicer projects

`bambu_x1c/` and `prusa_mk3s/` hold OrcaSlicer 2.5.1 3MF projects (orientation, supports, 4 walls, 20% gyroid, PLA, already arranged on the bed) for the three plates you need now:

- `0_fit_gauges.3mf` : print this first.
- `1_upper_arm_plus125.3mf` and `1_forearm_plus125.3mf` : the two long links (stock +125 mm), one link per plate, diagonal on the bed. Print each twice (follower and leader); print the upper arm first.
- `2_wrist_camera_mount.3mf` : default print (our wrist-camera code assumes it).

`process_flattened.json` is the full process profile used. `estimates.json` = per plate, `estimates_per_part.json` = per part (all parts, both printers).
The 3MFs for the spare stock parts and the (not needed) overhead mounts were not kept (1-11 MB each); regenerate with the scripts in `../tools/`:

```bash
# one-time: OrcaSlicer AppImage (v2.5.1) extracted with `unsquashfs -o $(./x.AppImage --appimage-offset)`, and a sparse checkout of
# https://github.com/OrcaSlicer/OrcaSlicer (tag v2.5.1) resources/profiles
python3 tools/slice_kit.py <orca AppRun> <orca>/resources/profiles /tmp/work
python3 tools/estimate_parts.py <orca AppRun> /tmp/work
```

Nobody has test-printed these projects. The X1C 3MF uses the stock "Bambu Lab X1 Carbon 0.4 nozzle / 0.20mm Standard / Bambu PLA Basic" profiles with the overrides above;
the MK3S+ one uses "Prusa MK3S 0.4 nozzle / 0.20mm Standard @MK3S 0.4" and the generic PLA profile of the MK4 (there is no generic MK3S PLA profile in Orca; temperatures are the same class).
If a slicer refuses the file, import the STLs from `../stl/` and use `../PRINT_SETTINGS.md`.
