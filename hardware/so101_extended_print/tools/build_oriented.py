"""Build print-oriented STLs for the extended SO-101 kit.

- Splits upstream Prusa_Follower_SO101.stl (already laid out for printing, z up) into one STL per part.
- Splits upstream SO101_extended_links_mod.stl into the two stretched links and lays each flat, choosing the
  orientation with the least overhang area (checked against stock, whose upstream orientation is known).
Run: python -I tools/build_oriented.py   (needs trimesh numpy scipy)
"""
import json, pathlib, numpy as np, trimesh
ROOT = pathlib.Path(__file__).resolve().parents[1]
STK = ROOT / "upstream/SO-ARM100/STL/SO101"
EXT = ROOT / "upstream/rabhishek100/stl_files/so101_extended/SO101_extended_links_mod.stl"
names = ["Base_SO101","Base_motor_holder_SO101","Motor_holder_SO101_Base","Motor_holder_SO101_Wrist",
         "Rotation_Pitch_SO101","Wrist_Roll_Pitch_SO101","WaveShare_Mounting_Plate_SO101",
         "Moving_Jaw_SO101","Wrist_Roll_Follower_SO101","Upper_arm_SO101","Under_arm_SO101",
         "Handle_SO101","Trigger_SO101","Wrist_Roll_SO101"]  # last three: leader-only parts, from Prusa_Leader_SO101.stl
ind = {n: trimesh.load(STK/"Individual"/f"{n}.stl", force="mesh") for n in names}

def drop(m):
    m = m.copy(); m.apply_translation(-m.bounds[0]); return m

def overhang(m, ang=45.0):
    """area (mm2) of downward faces steeper than ang from vertical, not touching the bed"""
    n = m.face_normals; a = m.area_faces
    low = m.triangles[:, :, 2].min(axis=1) > m.bounds[0][2] + 0.3
    return float(a[(n[:, 2] < -np.cos(np.radians(ang))) & low].sum())

def best_flat(m):
    best = None
    for rx in (0, 90, 180, 270):
        for ry in (0, 90, 180, 270):
            T = trimesh.transformations.concatenate_matrices(
                trimesh.transformations.rotation_matrix(np.radians(ry), [0, 1, 0]),
                trimesh.transformations.rotation_matrix(np.radians(rx), [1, 0, 0]))
            q = m.copy(); q.apply_transform(T); q = drop(q)
            # footprint must be the largest-area face down: prefer small height, then low overhang
            key = (round(q.extents[2], 0), overhang(q))
            if best is None or key < best[0]: best = (key, q)
    return best[1]

info = {}
# ---- stock parts in upstream print orientation
pf = trimesh.load(ROOT/"upstream/SO-ARM100/STL/SO101/Follower/Prusa_Follower_SO101.stl", force="mesh").split(only_watertight=False)
LEADER_ONLY = {"Handle_SO101", "Trigger_SO101", "Wrist_Roll_SO101"}
pf = [b for b in pf if True] + trimesh.load(ROOT/"upstream/SO-ARM100/STL/SO101/Leader/Prusa_Leader_SO101.stl", force="mesh").split(only_watertight=False)
done = set()
for b in pf:
    match = [n for n in names if abs(b.volume - ind[n].volume) < 0.03*ind[n].volume and (np.allclose(sorted(b.extents), sorted(ind[n].extents), atol=1.0) or len(b.faces) == len(ind[n].faces))]
    if len(match) != 1:
        print("skip body", len(b.faces), np.round(b.extents, 1), match); continue
    n = match[0]
    if n in done: continue
    done.add(n); q = drop(b); q.export(ROOT/"stl/stock_oriented"/f"{n}.stl")
    info[n] = dict(ext=[round(x, 1) for x in q.extents], overhang_mm2=round(overhang(q)), vol_cm3=round(q.volume/1000, 1))
    print("stock", n, info[n])
# ---- extended links
parts = trimesh.load(EXT, force="mesh").split(only_watertight=False)
parts.sort(key=lambda p: -p.extents.max())
for p, name in zip(parts, ["Upper_arm_SO101_extended", "Under_arm_SO101_extended"]):
    if name.startswith("Upper"): assert abs(p.extents.max() - 192.2) < 0.5
    q = best_flat(p); q.export(ROOT/"stl"/"superseded_extended_50mm"/f"{name}.stl")
    info[name] = dict(ext=[round(x, 1) for x in q.extents], overhang_mm2=round(overhang(q)), vol_cm3=round(q.volume/1000, 1), watertight=bool(q.is_watertight))
    print("ext", name, info[name])
# ---- optional camera mounts. The hex-nut wrist mount keeps upstream's orientation (upstream says print as oriented).
# The overhead-mount STLs are in assembled pose, so lay them flat the same way and put the long side along X.
OPT = ROOT/"upstream/SO-ARM100/Optional"
import shutil
shutil.copy(OPT/"SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module/stl/SO-ARM101_camera_wrist_mount.stl", ROOT/"stl/optional/wrist_hexnut_camera_mount.stl")
for d, tag in (("Overhead_Cam_Mount_32x32_UVC_Module", "uvc32"), ("Overhead_Cam_Mount_Webcam", "webcam")):
    for f in sorted((OPT/d/"stl").glob("*.stl")):
        q = best_flat(trimesh.load(f, force="mesh"))
        if q.extents[1] > q.extents[0]:
            q.apply_transform(trimesh.transformations.rotation_matrix(np.pi/2, [0, 0, 1])); q = drop(q)
        q.export(ROOT/"stl/optional"/f"overhead_{tag}_{f.stem}.stl")
        info[f"overhead_{tag}_{f.stem}"] = dict(ext=[round(float(x), 1) for x in q.extents], overhang_mm2=round(overhang(q)), vol_cm3=round(q.volume/1000, 1))
        print("optional", tag, f.stem, info[f"overhead_{tag}_{f.stem}"])
json.dump(info, open(ROOT/"tools/part_geometry.json", "w"), indent=1)
# sanity: the auto-orientation heuristic applied to stock links should reproduce upstream's orientation (same overhang)
for n in ("Upper_arm_SO101", "Under_arm_SO101"):
    print("check", n, "auto overhang", round(overhang(best_flat(ind[n]))), "upstream", info[n]["overhang_mm2"])
