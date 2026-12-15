"""Viewer exporter (tools/viewer3d): the exported kinematic tree reproduces MuJoCo's forward kinematics to 0.1 mm, every part has a loadable GLB
within the size budget, the presets/weak spots are consistent, and the parked preset is the stock rest pose (pan about 0)."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "viewer3d"))


@pytest.fixture(scope="module")
def exported(tmp_path_factory):
    import export_viewer
    out = tmp_path_factory.mktemp("viewer3d")
    old = sys.argv
    sys.argv = ["export_viewer.py", "--out", str(out / "web_data")]
    try:
        export_viewer.main()
    finally:
        sys.argv = old
    out = out / "web_data"
    return out, json.loads((out / "scene.json").read_text())


def quat_mat(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def axis_mat(a, th):
    a = np.asarray(a, float) / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def json_fk(sc, q):
    """World pose (R, p) per body from scene.json only: T = T(pos) R(quat) T(jpos) R(axis, q) T(-jpos), the formula viewer.js uses."""
    T = {None: (np.eye(3), np.zeros(3))}
    for b in sc["arm"]["bodies"]:
        Rp, pp = T[b["parent"]]
        R0 = quat_mat(np.array(b["quat"]))
        R, p = R0, np.array(b["pos"])
        j = b["joint"]
        if j:
            Rj = axis_mat(j["axis"], q[j["qadr"]])
            jp = np.array(j["pos"])
            p = p + R0 @ (jp - Rj @ jp)
            R = R0 @ Rj
        T[b["name"]] = (Rp @ R, pp + Rp @ p)
    return T


def test_forward_kinematics_matches_mujoco(exported):
    import mujoco
    sys.path.insert(0, str(ROOT / "ik_chess"))
    from ik_chess import scene
    _, sc = exported
    scene.apply_joint_limits(sc["arm"]["name"])
    model = mujoco.MjModel.from_xml_path(str(scene.arm_xml(sc["arm"]["name"])))
    d = mujoco.MjData(model)
    rng = np.random.default_rng(0)
    lo, hi = model.jnt_range[:, 0], model.jnt_range[:, 1]
    poses = [np.zeros(6)] + [np.array(p["q"]) for p in sc["presets"].values()] + [rng.uniform(lo, hi) for _ in range(6)]
    worst = 0.0
    for q in poses:
        d.qpos[:6] = q
        mujoco.mj_kinematics(model, d)
        T = json_fk(sc, q)
        for b in range(1, model.nbody):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b)
            R, p = T[name]
            worst = max(worst, np.linalg.norm(p - d.xpos[b]))
            assert np.abs(R - d.xmat[b].reshape(3, 3)).max() < 1e-6, name
    assert worst < 1e-4, f"FK position error {worst * 1000:.4f} mm"      # 0.1 mm


def test_parts_and_budget(exported):
    out, sc = exported
    import trimesh
    ids = [p["id"] for p in sc["parts"]]
    assert len(ids) == len(set(ids))
    bodies = {b["name"] for b in sc["arm"]["bodies"]}
    total = 0
    for p in sc["parts"]:
        f = out / p["glb"]
        assert f.exists() and f.stat().st_size < 15e6
        total += f.stat().st_size
        m = trimesh.load(f, force="mesh")
        assert len(m.faces) > 50 and np.isfinite(m.vertices).all()
        assert p["body"] in bodies and len(p["explode"]) == 3
        assert 0.01 < np.ptp(m.vertices, axis=0).max() < 0.5, p["id"]      # metres, not mm
    assert total < 30e6
    new = {p["id"]: p for p in sc["parts"]}
    for pid in ("upper_arm", "forearm", "shoulder_bracket"):
        assert new[pid]["info"]["geometry"].startswith("STL"), f"{pid} fell back to the sim mesh"
        assert new[pid]["mass"]["g"] > 50
    assert "wrist_camera_envelope" in new and new["wrist_camera_envelope"]["body"] == "gripper"


def test_parked_is_not_sideways_and_stock_rest_is_reference(exported):
    _, sc = exported
    pk = sc["presets"]["PARKED (long arm)"]
    assert abs(np.degrees(pk["q"][0])) < 10, "the long arm's parked pan must be about 0, never sideways"
    lift = next(b["joint"]["range"] for b in sc["arm"]["bodies"] if b["joint"] and b["joint"]["name"] == "shoulder_lift")
    assert lift[0] - 1e-6 <= pk["q"][1], "long-arm rest must respect the spring-post lift limit"
    cal = json.loads((ROOT / "calib" / "ik_real.json").read_text())["home_q_deg"]
    assert np.allclose(np.degrees(sc["presets"]["STOCK rest (reference)"]["q"]), cal, atol=1e-6)
    for b in sc["arm"]["bodies"]:                      # the slider range must contain every preset
        j = b["joint"]
        if j:
            k = sc["arm"]["joints"].index(j["name"])
            assert all(j["range_view"][0] - 1e-9 <= pr["q"][k] <= j["range_view"][1] + 1e-9 for pr in sc["presets"].values())


def test_weak_spots_reference_real_bodies(exported):
    _, sc = exported
    bodies = {b["name"] for b in sc["arm"]["bodies"]}
    assert len(sc["weak_spots"]) >= 5
    for w in sc["weak_spots"]:
        assert w["body"] in bodies and len(w["pos"]) == 3 and w["issue"].startswith("#")


def _glb_vertex_count(f):
    """POSITION accessor count straight from the GLB's JSON chunk (independent of trimesh)."""
    import struct
    b = Path(f).read_bytes()
    n = struct.unpack("<I", b[12:16])[0]
    js = json.loads(b[20:20 + n])
    prim = js["meshes"][0]["primitives"][0]
    return js["accessors"][prim["attributes"]["POSITION"]]["count"]


def test_publish_build_has_only_json_and_js_meshes(exported, tmp_path):
    """The artifact host serves no .glb: the publish dir must carry JSON meshes with the same vertex counts, and an index.html without doctype/html/head/body."""
    import base64
    import export_viewer
    out, sc = exported
    pub = tmp_path / "pub"
    export_viewer.publish(out, pub, ROOT / "tools" / "viewer3d" / "web")
    exts = {f.suffix for f in pub.rglob("*") if f.is_file()}
    assert exts <= {".json", ".js", ".html"}, exts
    sc2 = json.loads((pub / "data" / "scene.json").read_text())
    assert sc2["mesh_ext"] == "json"
    n = 0
    for f in out.rglob("*.glb"):
        d = json.loads((pub / "data" / f.relative_to(out).with_suffix(".json")).read_text())
        assert d["n"] == _glb_vertex_count(f), f
        assert len(base64.b64decode(d["pos"])) == 12 * d["n"]
        isz = 4 if d["idxType"] == "u32" else 2
        assert len(base64.b64decode(d["idx"])) % (3 * isz) == 0
        n += 1
    assert n >= 20
    html = (pub / "index.html").read_text().lower()
    import re
    for tag in (r"<!doctype", r"<html[\s>]", r"<head[\s>]", r"<body[\s>]", r"</html>", r"</body>", r"</head>"):
        assert not re.search(tag, html), tag
    assert "<title>" in html and "importmap" in html
    for f in pub.rglob("*"):
        if f.is_file():
            assert f.stat().st_size < 15e6


def test_trajectories_listed(exported):
    out, sc = exported
    ids = {t["id"] for t in sc["trajectories"]}
    assert {"carriage_traverse", "e7e5_long57"} <= ids
    e = json.loads((out / "traj" / "e7e5_long57.traj.json").read_text())
    assert e["result"]["ok"] and e["result"]["uci"] == "e7e5" and e["arm"] == "ext:140,150"
    assert len(e["pieces"]) >= 32 and len(e["scenery"]) > 70 and e["buttons"]["depth"]
    q = np.array(e["q"])
    assert np.abs(np.diff(q, axis=0)).max() < 0.2, "joint stream must be continuous (no frame jumps)"
    for t in sc["trajectories"]:
        d = json.loads((out / t["file"]).read_text())
        assert d["n"] == len(d["q"]) and len(d["q"][0]) == 6
        q = np.array(d["q"])
        assert np.isfinite(q).all()
    ct = json.loads((out / "traj" / "carriage_traverse.traj.json").read_text())
    lo, hi = sc["simul"]["carriage"]["travel_x_mm"]
    assert min(ct["carriage_x_mm"]) >= lo - 1 and max(ct["carriage_x_mm"]) <= hi + 1
    v = np.abs(np.diff(ct["carriage_x_mm"])) / ct["dt"] / 1000.0
    assert v.max() <= sc["simul"]["carriage"]["v_max_m_s"] + 1e-3, "the traverse must respect the sim's carriage speed limit"
