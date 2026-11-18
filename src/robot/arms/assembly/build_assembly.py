#!/usr/bin/env python3
"""Assembled single-mesh STLs (and coloured PLYs for rendering) of the stock and the long (+140/+150) SO-101, built with MuJoCo FK from the models' visual meshes.

  python src/robot/arms/assembly/build_assembly.py           # writes next to this file

Outputs (metres, z up, arm base at the origin, arm pointing +x):
  so101_<arm>_<pose>.stl   one arm, pose in {ready, stretched}; arm in {stock, long}
  compare_<pose>_57mm_board.stl   both arms, each at its own 57 mm board (pan axis border + 50 mm = 75 mm behind the playing area (25 mm board border), mid-side), side by side
  *.ply                    the same with vertex colours (printed parts yellow, servos black, the two links that change orange in the long arm)
READY = Kripner's READY joint angles in model radians (docs/ready_pose.jpg): pan -0.1043, lift -0.6796, elbow -0.4111, wrist_flex 1.6582, roll 0.0456, jaw 0.35.
STRETCHED = upper arm and forearm horizontal (lift +pi/2, elbow -pi/2, wrist 0), the worst case for gravity.
GitHub renders the STL files in an interactive 3D viewer.
"""
from __future__ import annotations

import sys
from pathlib import Path

import mujoco
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
ARMS = HERE.parent
sys.path.insert(0, str(ARMS))
import make_arm  # noqa: E402

POSES = {
    "ready": dict(shoulder_pan=-0.1043, shoulder_lift=-0.6796, elbow_flex=-0.4111, wrist_flex=1.6582, wrist_roll=0.0456, gripper=0.35),
    "stretched": dict(shoulder_pan=0.0, shoulder_lift=np.pi / 2, elbow_flex=-np.pi / 2, wrist_flex=0.0, wrist_roll=0.0, gripper=0.35),
}
YELLOW = (255, 209, 31, 255); BLACK = (30, 30, 30, 255); ORANGE = (255, 110, 20, 255)
CHANGING = ("upper_arm_so101_v1", "under_arm_so101_v1")


def arm_model(name):
    if name == "stock":
        return mujoco.MjModel.from_xml_path(str(ARMS / "so101_stock.xml"))
    xml, _ = make_arm.build(*make_arm.PRESETS["long"], name="long_tmp", out_dir=ARMS, dynamics_only=False)
    m = mujoco.MjModel.from_xml_path(str(xml))
    Path(xml).unlink(missing_ok=True); Path(str(xml).replace(".xml", ".urdf")).unlink(missing_ok=True)
    return m


def arm_mesh(name, pose, highlight=False):
    m = arm_model(name); d = mujoco.MjData(m)
    for j, v in POSES[pose].items():
        d.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_forward(m, d)
    parts = []
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] != 2:
            continue
        mid = m.geom_dataid[g]; a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]; fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
        v = m.mesh_vert[a:a + n].reshape(-1, 3); f = m.mesh_face[fa:fa + fn].reshape(-1, 3)
        w = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        mname = m.mesh(mid).name
        rgba = BLACK if "sts3215" in mname else (ORANGE if (highlight and name == "long" and any(c in mname for c in CHANGING)) else YELLOW)
        t = trimesh.Trimesh(w, f, process=False); t.visual.vertex_colors = np.tile(np.array(rgba, np.uint8), (len(w), 1))
        parts.append(t)
    return trimesh.util.concatenate(parts)


BORDER = 0.025   # board border width, m (roll-up vinyl tournament board: ~25 mm); pan axis >= border + 0.05 m from the playing area (layout.py)


def board_mesh(s=0.057, top=0.0235, border=BORDER):
    parts = []
    slab = trimesh.creation.box(extents=[8 * s + 2 * border, 8 * s + 2 * border, top], transform=trimesh.transformations.translation_matrix([0, 0, top / 2]))
    slab.visual.vertex_colors = np.tile(np.array((90, 60, 40, 255), np.uint8), (len(slab.vertices), 1)); parts.append(slab)
    for i in range(8):
        for j in range(8):
            c = (200, 200, 190, 255) if (i + j) % 2 == 0 else (60, 70, 60, 255)
            b = trimesh.creation.box(extents=[s, s, 0.0012], transform=trimesh.transformations.translation_matrix([(i - 3.5) * s, (j - 3.5) * s, top + 0.0006]))
            b.visual.vertex_colors = np.tile(np.array(c, np.uint8), (len(b.vertices), 1)); parts.append(b)
    return trimesh.util.concatenate(parts)


def place(mesh, board_centre_xy, d=None, s=0.057):
    """Arm base so that the pan axis is d behind the near edge of the PLAYING AREA of a board centred at board_centre_xy (arm points +y); default d = border + 50 mm."""
    d = BORDER + 0.050 if d is None else d
    pan = np.array([board_centre_xy[0], board_centre_xy[1] - (4 * s + d)])
    yaw = np.pi / 2
    R = trimesh.transformations.rotation_matrix(yaw, [0, 0, 1])
    base = pan - np.array([np.cos(yaw), np.sin(yaw)]) * 0.0388353
    T = trimesh.transformations.translation_matrix([base[0], base[1], 0]) @ R
    out = mesh.copy(); out.apply_transform(T); return out


def main():
    for pose in POSES:
        meshes = {}
        for arm in ("stock", "long"):
            t = arm_mesh(arm, pose, highlight=False); meshes[arm] = t
            t.export(HERE / f"so101_{arm}_{pose}.stl"); arm_mesh(arm, pose, highlight=True).export(HERE / f"so101_{arm}_{pose}.ply")
        comp = [board_mesh().copy(), board_mesh().copy()]
        comp[0].apply_translation([-0.45, 0, 0]); comp[1].apply_translation([0.45, 0, 0])
        a = place(meshes["stock"], (-0.45, 0)); b = place(meshes["long"], (0.45, 0))
        allm = trimesh.util.concatenate([a, b] + comp)
        allm.export(HERE / f"compare_{pose}_57mm_board.stl")
        ca = place(arm_mesh("stock", pose, True), (-0.45, 0)); cb = place(arm_mesh("long", pose, True), (0.45, 0))
        trimesh.util.concatenate([ca, cb] + comp).export(HERE / f"compare_{pose}_57mm_board.ply")
        print(pose, "extents long arm (m):", np.round(meshes["long"].extents, 3), "stock:", np.round(meshes["stock"].extents, 3))
    for f in sorted(HERE.glob("*.stl")):
        print(f.name, round(f.stat().st_size / 1e6, 2), "MB")


if __name__ == "__main__":
    main()
