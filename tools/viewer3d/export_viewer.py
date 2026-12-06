#!/usr/bin/env python
"""Export the SO-101 long-arm design to the web viewer (tools/viewer3d/web).

    PYTHONPATH= .venv/bin/python tools/viewer3d/export_viewer.py [--out tools/viewer3d/web/data] [--arm ext:140,150]

Deterministic and re-runnable: re-run it whenever a STL, the arm generator, masses_pla.json or a doc changes.

Writes
  data/scene.json        kinematic tree (bodies, joint axes, limits), parts (metadata, explode vectors), presets, spring,
                         weak spots, assembly steps, print plates, simul scene, trajectories
  data/parts/<id>.glb    one binary glTF per part, vertices in the BODY frame (metres, Z up), so a part moves with its body
Sources (read, not guessed)
  kinematics   the MuJoCo arm model the IK sim uses (ik_chess.scene.arm_xml -> src/robot/arms/make_arm.py), compiled
  geometry     the print kit STLs (hardware/so101_extended_print/stl, upstream/SO-ARM100/STL) registered onto the sim's body frames
               by trimmed ICP (the sim's `_lp` meshes are only the registration target); servos come from the sim's own mesh
  metadata     masses_pla.json, PARTS.md, slicer/packing/plates.json, ASSEMBLY.md, PRINT_DAY_PROTOTYPE.md
Meshes are tiny already (the STLs are 8-14k triangles), so no decimation is needed; the total is well under 30 MB."""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
KIT = ROOT / "hardware" / "so101_extended_print"
UP = KIT / "upstream" / "SO-ARM100" / "STL" / "SO101" / "Individual"
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src" / "robot" / "arms"))
os.environ.setdefault("MUJOCO_GL", "osmesa")

import mujoco  # noqa: E402
import trimesh  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402
from scipy.spatial.transform import Rotation as Rot  # noqa: E402

GH = "https://github.com/flhkl1/chess-bot/blob/main/"
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
SERVO = {"base": "Servo 1 (shoulder_pan)", "shoulder": "Servo 2 (shoulder_lift)", "upper_arm": "Servo 3 (elbow_flex)",
         "lower_arm": "Servo 4 (wrist_flex)", "wrist": "Servo 5 (wrist_roll)", "gripper": "Servo 6 (gripper)"}

# mesh name in the sim model -> (part id, display name, source STL relative to repo root or None, masses_pla key, doc refs)
PRINTED = {
    "upper_arm_so101_v1": ("upper_arm", "Upper arm +140 (spring ear)", "hardware/so101_extended_print/stl/long_arm/Upper_arm_SO101_plus140_spring.stl", "upper_arm_plus140_spring", "new"),
    "under_arm_so101_v1": ("forearm", "Forearm +150", "hardware/so101_extended_print/stl/long_arm/Under_arm_SO101_plus150.stl", "forearm_plus150", "new"),
    "rotation_pitch_so101_v1": ("shoulder_bracket", "Shoulder bracket + spring post", "hardware/so101_extended_print/stl/springs/Rotation_Pitch_SO101_springpost.stl", "shoulder_bracket_springpost", "new"),
    "base_so101_v2": ("base", "Base", "hardware/so101_extended_print/upstream/SO-ARM100/STL/SO101/Individual/Base_SO101.stl", None, "reused"),
    "base_motor_holder_so101_v1": ("base_motor_holder", "Base motor holder", "hardware/so101_extended_print/upstream/SO-ARM100/STL/SO101/Individual/Base_motor_holder_SO101.stl", None, "reused"),
    "motor_holder_so101_base_v1": ("motor_holder_base", "Motor holder (shoulder)", "hardware/so101_extended_print/upstream/SO-ARM100/STL/SO101/Individual/Motor_holder_SO101_Base.stl", None, "reused"),
    "motor_holder_so101_wrist_v1": ("motor_holder_wrist", "Motor holder (wrist)", "hardware/so101_extended_print/upstream/SO-ARM100/STL/SO101/Individual/Motor_holder_SO101_Wrist.stl", None, "reused"),
    "wrist_roll_pitch_so101_v2": ("wrist_roll_pitch", "Wrist roll / pitch", "hardware/so101_extended_print/upstream/SO-ARM100/STL/SO101/Individual/Wrist_Roll_Pitch_SO101.stl", None, "reused"),
    "wrist_roll_follower_so101_v1": ("wrist_roll_follower", "Gripper body (wrist roll follower)", "hardware/so101_extended_print/upstream/SO-ARM100/STL/SO101/Individual/Wrist_Roll_Follower_SO101.stl", None, "reused"),
    "moving_jaw_so101_v1": ("moving_jaw", "Moving jaw", "hardware/so101_extended_print/upstream/SO-ARM100/STL/SO101/Individual/Moving_Jaw_SO101.stl", None, "reused"),
    "waveshare_mounting_plate_so101_v2": ("waveshare_plate", "Waveshare board plate", "hardware/so101_extended_print/upstream/SO-ARM100/STL/SO101/Individual/WaveShare_Mounting_Plate_SO101.stl", None, "reused"),
}
PLATE_OF = {"upper_arm": "A2_upper_arm_no_gauges", "forearm": "B_forearm", "shoulder_bracket": "B_forearm"}
BOM_ROW = {"upper_arm": "PARTS.md row 3; BOM 'Spring pin hardware' (M5 x 20 steel pin)", "forearm": "PARTS.md row 4",
           "shoulder_bracket": "PARTS.md row 5; BOM 'Spring pin hardware' (M5 x 40 steel pin)"}


def rel(p):
    return str(Path(p).resolve().relative_to(ROOT))


# ---------------------------------------------------------------- registration ------------------------------------------------
def _rot24():
    out = []
    import itertools
    for perm in itertools.permutations(range(3)):
        for sg in itertools.product([1, -1], repeat=3):
            R = np.zeros((3, 3))
            for i, (p, s) in enumerate(zip(perm, sg)):
                R[i, p] = s
            if np.linalg.det(R) > 0:
                out.append(R)
    return out


def _kabsch(A, B):
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    return R, cb - R @ ca


def _icp(src, tree, R, t, iters, keep=0.7):
    for _ in range(iters):
        P = src @ R.T + t
        d, i = tree.query(P)
        m = d <= np.quantile(d, keep)
        dR, dt = _kabsch(P[m], tree.data[i[m]])
        R, t = dR @ R, dR @ t + dt
    P = src @ R.T + t
    d, _ = tree.query(P)
    return R, t, float(np.sqrt(np.mean(np.sort(d)[: int(len(d) * keep)] ** 2)))


def register(src_m: trimesh.Trimesh, tgt_pts: np.ndarray, seed=0):
    """Rigid transform (R, t) putting `src_m` (metres) onto the point cloud `tgt_pts` (the sim mesh in the body frame); trimmed ICP over the
    24 axis-aligned starting rotations (the print kit's links are stored in print orientation). Returns R, t, rms (m)."""
    rng = np.random.default_rng(seed)
    src = src_m.sample(5000, return_index=False) if len(src_m.faces) else src_m.vertices
    src = np.asarray(src)
    tree = cKDTree(tgt_pts)
    best = None
    for R0 in _rot24():
        c_s = (src @ R0.T).mean(0)
        t0 = tgt_pts.mean(0) - c_s
        R, t, rms = _icp(src, tree, R0, t0, 12)
        if best is None or rms < best[2]:
            best = (R, t, rms)
    R, t, rms = _icp(src, tree, best[0], best[1], 40, keep=0.8)
    return R, t, rms


# ---------------------------------------------------------------- model -------------------------------------------------------
def build_model(arm):
    from ik_chess import scene
    scene.apply_joint_limits(arm)
    xml = scene.arm_xml(arm)
    return mujoco.MjModel.from_xml_path(str(xml)), Path(xml)


def geom_world_pts(model, g):
    mid = int(model.geom_dataid[g])
    a, n = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
    v = model.mesh_vert[a:a + n].astype(np.float64)
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, model.geom_quat[g])
    return v @ R.reshape(3, 3).T + model.geom_pos[g], mid


def write_glb(path: Path, verts, faces):
    m = trimesh.Trimesh(vertices=np.asarray(verts, np.float32), faces=faces, process=False)
    m.export(path, file_type="glb")
    return path.stat().st_size


def parse_parts_md():
    rows = {}
    for line in (KIT / "PARTS.md").read_text().splitlines():
        if not line.startswith("| ") or "`" not in line:
            continue
        c = [x.strip() for x in line.strip("|").split("|")]
        m = re.search(r"`([^`]+\.(?:stl|STL))`", c[1])
        if not m:
            continue
        x = re.match(r"(.+?), (\d+) g \((\d+)\)", c[6])
        rows[Path(m.group(1)).name] = dict(row=int(c[0]), status=c[3], needed=c[4], x1c_time=x.group(1) if x else c[6],
                                           x1c_g=int(x.group(2)) if x else None, support_g=int(x.group(3)) if x else None)
    return rows


def glb_to_json(f: Path) -> dict:
    import base64
    m = trimesh.load(f, force="mesh", process=False)
    v = np.ascontiguousarray(m.vertices, np.float32)
    big = len(v) > 65535
    idx = np.ascontiguousarray(m.faces.reshape(-1), np.uint32 if big else np.uint16)
    return dict(n=int(len(v)), pos=base64.b64encode(v.tobytes()).decode(), idx=base64.b64encode(idx.tobytes()).decode(), idxType="u32" if big else "u16")


def publish(data: Path, dest: Path, web: Path | None = None):
    """The artifact-host build: every GLB as JSON, scene.json marked mesh_ext=json, index.html stripped of doctype/html/head/body/meta (the host supplies them),
    the same viewer.js. Built beside `dest` and swapped in."""
    web = web or data.parent
    tmp = dest.with_name(dest.name + ".tmp")
    shutil.rmtree(tmp, ignore_errors=True)
    (tmp / "data").mkdir(parents=True)
    for f in sorted(data.rglob("*.glb")):
        o = tmp / "data" / f.relative_to(data).with_suffix(".json")
        o.parent.mkdir(parents=True, exist_ok=True)
        o.write_text(json.dumps(glb_to_json(f), separators=(",", ":")))
    sc = json.loads((data / "scene.json").read_text())
    sc["mesh_ext"] = "json"
    (tmp / "data" / "scene.json").write_text(json.dumps(sc, separators=(",", ":")))
    for f in data.rglob("*.json"):                          # traces and other JSON data ride along unchanged
        o = tmp / "data" / f.relative_to(data)
        if not o.exists():
            o.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy(f, o)
    html = (web / "index.html").read_text()
    for pat in (r"<!doctype html>\s*", r"</?html[^>]*>\s*", r"</?head>\s*", r"</?body>\s*", r'<meta [^>]*>\s*'):
        html = re.sub(pat, "", html, flags=re.I)
    (tmp / "index.html").write_text(html)
    shutil.copy(web / "viewer.js", tmp / "viewer.js")
    old = dest.with_name(dest.name + ".old")
    shutil.rmtree(old, ignore_errors=True)
    if dest.exists():
        os.replace(dest, old)
    os.replace(tmp, dest)
    shutil.rmtree(old, ignore_errors=True)
    print(f"publish dir {dest}: {sum(f.stat().st_size for f in dest.rglob('*') if f.is_file()) / 1e6:.2f} MB")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(HERE / "web" / "data"))
    ap.add_argument("--arm", default="ext:140,150")
    ap.add_argument("--publish-dir", help="also write the artifact-host build here: meshes as JSON (the host does not serve .glb), index.html without doctype/html/head/body")
    ap.add_argument("--publish-only", action="store_true", help="skip the export, only (re)build --publish-dir from the current --out")
    ap.add_argument("--no-trajectories", action="store_true")
    ap.add_argument("--max-rms-mm", type=float, default=2.5, help="registration residual above which the sim mesh is shown instead of the STL")
    a = ap.parse_args()
    final = Path(a.out)
    if a.publish_only:
        publish(final, Path(a.publish_dir))
        return
    out = final.with_name(final.name + ".tmp")          # build beside, swap in at the end: the web folder is never half-written
    shutil.rmtree(out, ignore_errors=True)
    (out / "parts").mkdir(parents=True)

    model, xml = build_model(a.arm)
    d = mujoco.MjData(model)
    mujoco.mj_forward(model, d)
    bname = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b) for b in range(model.nbody)]
    masses = json.loads((KIT / "masses_pla.json").read_text())
    pmd = parse_parts_md()
    plates = json.loads((KIT / "slicer" / "packing" / "plates.json").read_text())

    # ---- bodies --------------------------------------------------------------------------------------------------------------
    bodies = []
    for b in range(1, model.nbody):
        j = None
        if model.body_jntnum[b]:
            ji = int(model.body_jntadr[b])
            j = dict(name=mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, ji), axis=model.jnt_axis[ji].tolist(), pos=model.jnt_pos[ji].tolist(),
                     range=model.jnt_range[ji].tolist(), qadr=int(model.jnt_qposadr[ji]))
        bodies.append(dict(name=bname[b], parent=bname[model.body_parentid[b]] if model.body_parentid[b] else None, pos=model.body_pos[b].tolist(),
                           quat=model.body_quat[b].tolist(), joint=j, mass_kg=float(model.body_mass[b])))

    # ---- parts ---------------------------------------------------------------------------------------------------------------
    parts, report = [], []
    for g in range(model.ngeom):
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or model.geom_group[g] != 2:
            continue
        b = int(model.geom_bodyid[g])
        body = bname[b]
        pts, mid = geom_world_pts(model, g)       # sim mesh in the BODY frame
        mname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, mid)
        base = re.sub(r"_ext\d+_lp$|_lp$", "", mname)
        a0, n0 = model.mesh_faceadr[mid], model.mesh_facenum[mid]
        faces = model.mesh_face[a0:a0 + n0]
        verts_body, src_note, rms_mm = pts, "sim mesh", None
        if mname in PRINTED:
            pid, title, stl, mkey, status = PRINTED[mname]
            cat = "printed_new" if status == "new" else "printed_reused"
            sp = ROOT / stl
            sm = trimesh.load(sp, force="mesh")
            sm.apply_scale(0.001)
            if pid == "shoulder_bracket":          # the kit ships this one already in the arm-XML world frame at q = 0: no registration needed
                wsm = trimesh.load(KIT / "stl/springs/world/Rotation_Pitch_SO101_springpost_world.stl", force="mesh")
                wsm.apply_scale(0.001)
                bR = d.xmat[b].reshape(3, 3)
                vb = (wsm.vertices - d.xpos[b]) @ bR
                rms = 0.0                            # exact: same frame as the sim model (the stock mesh differs by the new strut)
                sm = trimesh.Trimesh(vb, wsm.faces, process=False)
                R, t = np.eye(3), np.zeros(3)
                stl = "hardware/so101_extended_print/stl/springs/world/Rotation_Pitch_SO101_springpost_world.stl"
            else:
                tgt = trimesh.Trimesh(vertices=pts, faces=faces, process=False)
                R, t, rms = register(sm, np.asarray(tgt.sample(40000)))     # dense surface samples: the sim mesh is decimated (~1000 vertices)
            rms_mm = rms * 1000
            if rms_mm <= a.max_rms_mm:
                verts_body, faces, src_note = sm.vertices @ R.T + t, sm.faces, "STL"
            else:
                src_note = f"sim mesh (STL registration residual {rms_mm:.1f} mm too large)"
        elif mname.startswith("sts3215"):
            pid, title, stl, mkey, cat = f"servo_{body}", SERVO[body] + " STS3215", None, None, "servo"
            if mname.endswith("no_horn_v1"):
                title += ", no horn"
        else:
            print("WARNING unmapped visual mesh", mname, "in", body)
            continue
        suffix = f"_{pid}" if False else ""
        info = dict(source=stl or "src/robot/arms/assets/sts3215_03a_v1_lp.stl (sim mesh; STS3215 CAD not in the kit)", geometry=src_note)
        if rms_mm is not None:
            info["registration_rms_mm"] = round(rms_mm, 2)
        mass = None
        if mkey:
            e = masses["printed_parts"][mkey]
            mass = dict(g=e.get("measured_g") or e["net_g"], measured=e.get("measured_g") is not None, note=e["source"])
        elif cat == "servo":
            mass = dict(g=masses["hardware"]["sts3215_servo_g"], measured=False, note="assumed " + masses["hardware"]["sts3215_note"])
        row = pmd.get(Path(stl).name) if stl else None
        if row:
            info["plate_estimate"] = dict(x1c=f"{row['x1c_time']}, {row['x1c_g']} g (+{row['support_g']} g support)", parts_md_row=row["row"], status=row["status"])
        if pid in PLATE_OF:
            info["plate"] = PLATE_OF[pid]
        if pid in BOM_ROW:
            info["bom"] = BOM_ROW[pid]
        glb = f"parts/{pid}.glb"
        size = write_glb(out / glb, verts_body, faces)
        parts.append(dict(id=pid, name=title, body=body, glb=glb, category=cat, mass=mass, info=info,
                          centroid=np.asarray(verts_body).mean(0).round(5).tolist(), bytes=size))
        report.append((pid, src_note, rms_mm, size, len(faces)))

    # ---- spring post and ear (kit meshes in the arm-XML world frame at q = 0, mm) ------------------------------------------------
    for body, fn, pid, title in (("shoulder", "base_anchor_features_world.stl", "spring_post", "Spring post + anchor (bracket side)"),
                                 ("upper_arm", "arm_hook_posts_world.stl", "spring_ear", "Spring ear + pin boss (upper arm)")):
        f = KIT / "stl" / "springs" / "world" / fn
        sm = trimesh.load(f, force="mesh")
        sm.apply_scale(0.001)
        bid = model.body(body).id
        R = d.xmat[bid].reshape(3, 3)
        v = (sm.vertices - d.xpos[bid]) @ R           # world -> body frame
        size = write_glb(out / f"parts/{pid}.glb", v, sm.faces)
        parts.append(dict(id=pid, name=title, body=body, glb=f"parts/{pid}.glb", category="printed_new", mass=None, centroid=v.mean(0).round(5).tolist(),
                          bytes=size, info=dict(source=rel(f), geometry="STL (already in the arm frame)",
                                                note="print feature of the new bracket / upper arm (steel M5 pin through the boss)")))
        report.append((pid, "STL world", None, size, len(sm.faces)))

    # ---- Jack's wrist camera (PR #235 model: calib/ik_real.json setup.wrist_housing + calib/wrist_hand_eye.json), gripper frame --------------------
    import importlib.util
    _sp = importlib.util.spec_from_file_location("wrist_housing", ROOT / "ik_chess" / "real" / "wrist_housing.py")
    WH = importlib.util.module_from_spec(_sp)
    _sp.loader.exec_module(WH)
    ik_real = json.loads((ROOT / "calib" / "ik_real.json").read_text())
    he_path = ROOT / "calib" / "wrist_hand_eye.json"
    spec = ik_real["setup"]["wrist_housing"]
    T_cam = np.asarray(json.loads(he_path.read_text())["T_gripper_cam"], float)
    geoms = WH.housing_geoms(he_path, spec)
    env_meshes = []
    for gm in geoms:
        if gm[0] == "box":
            _, pos, quat, half = gm
            m = trimesh.creation.box(extents=2 * np.array(half))
            Rm = np.zeros(9)
            mujoco.mju_quat2Mat(Rm, np.array(quat))
            M = np.eye(4)
            M[:3, :3], M[:3, 3] = Rm.reshape(3, 3), pos
            m.apply_transform(M)
            env_meshes.append(m)
        else:
            _, ft, r = gm
            p0, p1 = np.array(ft[:3]), np.array(ft[3:])
            env_meshes.append(trimesh.creation.cylinder(radius=r, segment=np.stack([p0, p1])))
    env = trimesh.util.concatenate(env_meshes)
    size = write_glb(out / "parts/wrist_camera_envelope.glb", env.vertices, env.faces)
    parts.append(dict(id="wrist_camera_envelope", name="Wrist camera + bracket (envelope)", body="gripper", glb="parts/wrist_camera_envelope.glb", category="camera",
                      mass=dict(g=WH.WRIST_HOUSING_MASS_G, measured=False, note="ESTIMATE (WRIST_HOUSING_MASS_G); nobody has weighed Jack's camera"),
                      centroid=env.vertices.mean(0).round(5).tolist(), bytes=size, translucent=True,
                      info=dict(source="calib/ik_real.json setup.wrist_housing (box_cam_mm, bracket_mm) + calib/wrist_hand_eye.json",
                                geometry="ENVELOPE of the collision model (PR #235), not the real camera: about 2x too thick (measured: bare global-shutter board on a thin white plate, about 38 x 43 mm). Conservative.",
                                note="Jack's global-shutter camera on his L-bracket; reused unchanged on every arm, hand-eye calibration and housing model are in the gripper frame (ASSEMBLY.md step 7)")))
    lens = trimesh.creation.cylinder(radius=0.006, height=0.008)       # lens at the HAND-EYE camera centre, looking along camera +z (measured pose)
    lens.apply_transform(np.block([[T_cam[:3, :3], T_cam[:3, 3:4] + T_cam[:3, :3] @ np.array([[0], [0], [0.004]])], [np.zeros((1, 3)), np.ones((1, 1))]]))
    size = write_glb(out / "parts/wrist_camera_lens.glb", lens.vertices, lens.faces)
    parts.append(dict(id="wrist_camera_lens", name="Wrist camera lens (hand-eye pose)", body="gripper", glb="parts/wrist_camera_lens.glb", category="camera", mass=None,
                      centroid=lens.vertices.mean(0).round(5).tolist(), bytes=size,
                      info=dict(source="calib/wrist_hand_eye.json T_gripper_cam", geometry="marker: a 12 mm cylinder at the measured camera centre, along the optical axis (the lens size is NOT measured)",
                                note=f"hand-eye rms {json.loads(he_path.read_text())['rms_mm']:.1f} mm (2026-11-21, stock arm)")))
    report += [("wrist_camera_envelope", "calib envelope", None, size, len(env.faces)), ("wrist_camera_lens", "marker", None, size, len(lens.faces))]

    # ---- explode vectors (body frame, metres at slider = 1) -----------------------------------------------------------------
    ref = d.xpos[model.body("base").id] + np.array([0, 0, 0.03])
    for p in parts:
        bid = model.body(p["body"]).id
        R = d.xmat[bid].reshape(3, 3)
        cw = d.xpos[bid] + R @ np.array(p["centroid"])        # centroid at q = 0
        radial = 0.22 * (cw - ref)
        axial = {"servo": 0.07, "printed_new": -0.035, "printed_reused": -0.035, "camera": 0.09}[p["category"]] * R[:, 2]
        p["explode"] = (R.T @ (radial + axial)).round(5).tolist()

    # ---- spring anchors (scene._add_spring) ---------------------------------------------------------------------------------------
    from ik_chess import scene, spring_law      # #399 replaced scene.SPRING_K / SPRING_L0 by the measured law
    S = d.xpos[model.body("upper_arm").id].copy()
    Aw = S + np.array([-scene.SPRING_BEHIND, 0.0, scene.SPRING_ABOVE])
    Bw = S + np.array([-scene.SPRING_C, 0.0, scene.SPRING_B])

    def loc(body, P):
        bid = model.body(body).id
        return (d.xmat[bid].reshape(3, 3).T @ (P - d.xpos[bid])).round(5).tolist()
    spring = dict(base=dict(body="shoulder", pos=loc("shoulder", Aw)), arm=dict(body="upper_arm", pos=loc("upper_arm", Bw)),
                  k_n_per_m=spring_law.K, free_len_m=spring_law.LP, od_m=0.012, wire_m=0.0012,
                  note=f"CREEYA 1.2 x 12 x 70 mm; measured rate {spring_law.K / 1000:.3f} N/mm, initial tension {spring_law.IT} N, the pull starts at {spring_law.LP * 1000:.1f} mm pin-centre (Lp provisional, #408); hard stop 173 mm / 31 N (ASSEMBLY.md step 8)")

    # ---- presets ---------------------------------------------------------------------------------------------------------------
    from ik_chess import arm as armmod
    home_center = json.loads((ROOT / "ik_chess/ik_chess/assets/home_center.json").read_text())
    hc = next(iter(home_center.values()))["q"]
    # long-arm rest: ONE shared source = ik_chess.arm.HOME_Q once the rest-pose PR has replaced the sideways pan; until then a provisional pose
    # (pan 0, lift at the spring post, elbow and wrist folded) built from the sim's own limits
    hq = [float(x) for x in armmod.HOME_Q]
    if abs(hq[0]) < 0.2:
        park_q, park_prov, park_note = hq, False, "ik_chess.arm.HOME_Q (the sim's long-arm rest pose, shared source)"
    else:
        park_q = [0.0, float(scene.LIFT_LIMIT_LONG), 1.45, -1.5707, 0.0, 0.3]
        park_prov, park_note = True, "PROVISIONAL, pending the rest-pose PR: pan 0, shoulder_lift at the spring post (-57 deg), elbow and wrist folded. arm.HOME_Q is still the sideways pan, so it is not used"
    presets = {
        "READY": dict(q=[-0.1043, -0.6796, -0.4111, 1.6582, 0.0456, 0.35], note="Kripner's READY pose (src/robot/arms/assembly/build_assembly.py)"),
        "HOME (chess)": dict(q=hc, note="home_center.json: the centred home pose the IK player parks at"),
        "PARKED (long arm)": dict(q=park_q, note=park_note, provisional=park_prov),
        "STOCK rest (reference)": dict(q=[float(np.radians(x)) for x in ik_real["home_q_deg"]],
                                       note="the STOCK SO-101 rest on its stops (calib/ik_real.json home_q_deg, planner model degrees). Reference only: it lies beyond the long arm's -57 deg spring-post limit and the +-95 deg wrist_flex model range, so the sliders widen to show it"),
        "STRETCHED": dict(q=[0.0, float(np.pi / 2), float(-np.pi / 2), 0.0, 0.0, 0.35], note="upper arm and forearm horizontal: worst-case gravity"),
        "ZERO": dict(q=[0.0] * 6, note="all joints 0"),
    }
    for b_ in bodies:                       # slider ranges: the model range, widened to contain every preset
        j_ = b_["joint"]
        if j_:
            k_ = JOINTS.index(j_["name"])
            qs = [pr["q"][k_] for pr in presets.values()]
            j_["range_view"] = [min(j_["range"][0], min(qs)), max(j_["range"][1], max(qs))]
    lift_soft = float(np.deg2rad(-55.0))
    soft = {"shoulder_lift": [lift_soft, None]}

    # ---- weak spots (docs/PRINT_DAY_PROTOTYPE.md section 5, issue #138) ------------------------------------------------------
    cen = {p["id"]: p["centroid"] for p in parts}
    weak = [
        dict(id="ear_boss", title="Upper-arm ear boss under the steel pin", severity="high", body="upper_arm", pos=spring["arm"]["pos"], issue="#138",
             text="FE safety factor 2.0 at the 27.5 N working peak, 1.5 at the 36.7 N hard stop (target 3). Governing stress: across-layer tension and shear at the hole wall. Inspect after the first powered hour and after T5: whitening, a crack from the hole edge toward the rail, or an oval hole = FAIL.",
             doc="docs/PRINT_DAY_PROTOTYPE.md"),
        dict(id="bracket_boss", title="Shoulder bracket boss and steel stack", severity="medium", body="shoulder", pos=spring["base"]["pos"], issue="#151",
             text="Boss SF 3.2 or more up to 40 N (local FE, not verified). The outer steel stack touches the upper-arm plates at shoulder_lift -60 deg and below: powered limit is -55 deg (#152); hand check needs at least 2 mm gap.", doc="hardware/so101_extended_print/ASSEMBLY.md"),
        dict(id="shoulder_heat", title="PLA heat at the shoulder servo", severity="medium", body="shoulder", pos=cen.get("servo_shoulder"), issue="#138",
             text="The shoulder holds torque and PLA softens at 54-60 C. T7: pocket wall under 45 C always, steady at or below 38 C.", doc="docs/PRINT_DAY_PROTOTYPE.md"),
        dict(id="elbow_servo", title="Elbow servo torque margin", severity="medium", body="upper_arm", pos=cen.get("servo_upper_arm"), issue="#141",
             text="Elbow (and borderline shoulder) torque margin does not fit LeRobot's 6 deg lead cap at P 16; latched overload protection (#141). The servo-settings test is not yet run.", doc="docs/PRINT_DAY_PROTOTYPE.md"),
        dict(id="cclamp", title="Base hold-down: C-clamp ears", severity="high", body="base", pos=[-0.03, 0.045, 0.02], issue="#61",
             text="Base held by two C-clamps on its rear side ears with printed PLA shoes (brittle). T11 needs at least 86 kgf per clamp; at 80 kgf the safety factor is 1.39 against 1.5. Highest safety risk. (Marker is illustrative: the ear position is not modelled.)", doc="docs/PRINT_DAY_PROTOTYPE.md"),
        dict(id="sag", title="Upper-arm sag over the long span", severity="low", body="upper_arm", pos=[-0.2, 0.0, 0.0], issue="#138",
             text="FE: about 1.4 mm plate-tip drop at 3 g; several mm = stop and report. A 40% span-stiffness modifier box is in the 3MF.", doc="docs/PRINT_DAY_PROTOTYPE.md"),
    ]
    for w in weak:
        w["pos"] = [round(float(x), 5) for x in w["pos"]]
        w["gh"] = GH + w["doc"]

    # ---- assembly steps (ASSEMBLY.md order of operations) -----------------------------------------------------------------------
    steps = [
        dict(title="Printed parts on the bench", text="Print order: fit gauges, forearm plate (B), upper-arm plate (A2). Everything below is reused from the stock arm except the three new parts.",
             show=[p["id"] for p in parts if p["category"] != "servo" or True][:0], pose="READY"),
    ]
    new = ["upper_arm", "forearm", "shoulder_bracket", "spring_post", "spring_ear"]
    servos = [p["id"] for p in parts if p["category"] == "servo"]
    reused = [p["id"] for p in parts if p["category"] == "printed_reused"]
    steps = [
        dict(title="1. Base, shoulder pan servo and bracket holder", text="Reused stock base, base motor holder, Waveshare plate; servo 1 (shoulder_pan).",
             show=["base", "base_motor_holder", "waveshare_plate", "servo_base"], pose="ZERO"),
        dict(title="2. Shoulder bracket with spring post (NEW)", text="The printed bracket replaces the stock Rotation_Pitch; servo 2 (shoulder_lift) and its holder sit on it. The M5 x 40 steel pin goes through the post boss later (step 8).",
             show=["base", "base_motor_holder", "waveshare_plate", "servo_base", "motor_holder_base", "servo_shoulder", "shoulder_bracket", "spring_post"], pose="ZERO"),
        dict(title="3. Swap the upper arm (NEW, 282 mm)", text="ASSEMBLY.md step 4: move the elbow servo (3) onto the new +140 mm link.",
             show=["base", "base_motor_holder", "waveshare_plate", "servo_base", "motor_holder_base", "servo_shoulder", "shoulder_bracket", "spring_post", "upper_arm", "spring_ear", "servo_upper_arm"], pose="ZERO"),
        dict(title="4. Swap the forearm (NEW, 281 mm)", text="ASSEMBLY.md step 5: wrist-flex servo (4) and its holder onto the +150 mm forearm.",
             show=[p["id"] for p in parts if p["body"] in ("base", "shoulder", "upper_arm", "lower_arm")], pose="ZERO"),
        dict(title="5. Wrist and gripper (reused, carry Jack's camera)", text="ASSEMBLY.md step 7: wrist roll servo (5), wrist roll/pitch, gripper body, servo 6 and the moving jaw are reused unchanged.",
             show=[p["id"] for p in parts], pose="READY"),
        dict(title="6. Gravity spring and steel pins", text="ASSEMBLY.md step 8: arm leaning back (about -45 deg) so the spring is shortest. Head on the OUTER side, thin nut inside. Hand check: 2 mm gap at -55 deg.",
             show=[p["id"] for p in parts], pose="READY", spring=True),
        dict(title="7. Hold-down and limit", text="Two C-clamps with printed shoes on the rear ears; software limit shoulder_lift >= -55 deg (#152).", show=[p["id"] for p in parts], pose="READY", spring=True),
    ]

    # ---- print plates (v2 view) --------------------------------------------------------------------------------------------------
    plate_names = {"A2_upper_arm_no_gauges": "A2: upper arm + camera mount", "B_forearm": "B: forearm, bracket, C-clamp shoes", "G_gauges": "G: fit gauges", "A_upper_arm": "A: upper arm + camera mount + gauges"}

    scene_json = dict(
        version=1, units="m", up="z", arm=dict(name=a.arm, xml=rel(xml) if str(xml).startswith(str(ROOT)) else xml.name, joints=JOINTS, bodies=bodies,
                                               soft_limits_rad=soft, limit_note="powered shoulder_lift >= -55 deg (#152); the model range stays at the spring post (-57 deg)"),
        parts=parts, presets=presets, spring=spring, weak_spots=weak, assembly_steps=steps, plates_meta=dict(bed_mm=[256, 256], packing=plates, names=plate_names),
        links=dict(repo=GH, docs=["hardware/so101_extended_print/ASSEMBLY.md", "hardware/so101_extended_print/PARTS.md", "hardware/so101_extended_print/BOM.md",
                                  "hardware/so101_extended_print/PRINT_DAY.md", "docs/PRINT_DAY_PROTOTYPE.md", "docs/SIMUL_RAIL.md"],
                   issues={"138": "print kit open problems", "136": "PLA + steel pins", "137": "fingertips", "61": "anti-tip / C-clamps", "151": "anchor clearance", "152": "shoulder_lift software limit"}),
        generator=dict(script="tools/viewer3d/export_viewer.py", mujoco=mujoco.__version__),
    )
    if not a.no_trajectories:
        try:
            import export_extras
            export_extras.add_all(scene_json, out, model, a)
        except ImportError:
            pass
    (out / "scene.json").write_text(json.dumps(scene_json, separators=(",", ":")))
    old = final.with_name(final.name + ".old")
    shutil.rmtree(old, ignore_errors=True)
    if final.exists():
        os.replace(final, old)
    os.replace(out, final)
    shutil.rmtree(old, ignore_errors=True)
    out = final
    tot = sum(f.stat().st_size for f in out.rglob("*") if f.is_file())
    for r in report:
        print(f"{r[0]:22s} {r[1]:40s} rms={'-' if r[2] is None else f'{r[2]:.2f}mm':>8s} {r[3]/1e3:7.1f} kB {r[4]} tris")
    print(f"total {tot/1e6:.2f} MB, {len(parts)} parts")
    if a.publish_dir:
        publish(final, Path(a.publish_dir))


if __name__ == "__main__":
    sys.path.insert(0, str(HERE))
    main()
