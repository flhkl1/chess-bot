"""wrist_cam: FK + camera pose agree with MuJoCo's rendered wrist camera (skipped without the SO-101 MJCF)."""
import os
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src" / "robot")]
import wrist_cam as W  # noqa: E402


def test_pure_geometry():
    q = np.zeros(5)
    T = W.camera_pose(q)
    assert np.allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3), atol=1e-9) and np.linalg.det(T[:3, :3]) > 0
    # board frame: a point on the optical axis projects to the principal point
    Tcb = W.board_to_camera(q, (0.0, 0.238))
    Tb = np.linalg.inv(Tcb)
    c = Tb[:3, 3]; f = (Tb[:3, :3] @ np.array([0, 0, 1.0]))
    p = c + f * 300.0      # mm along the axis
    uv, z = W.project(p[None], Tcb)
    assert np.allclose(uv[0], [320, 180], atol=1e-6) and z[0] > 0
    # unproject inverts project on a plane
    pts = np.array([[10.0, -20.0, 0.0], [-30.0, 40.0, 0.0]])
    q2 = np.array([0.1, 0.3, 0.4, 0.2, 0.1])
    T2 = W.board_to_camera(q2, (0.0, 0.238))
    uv, z = W.project(pts, T2)
    assert np.allclose(W.unproject_to_plane(uv, T2, z_mm=0.0), pts, atol=1e-6)


def _mjcf():
    for p in (os.environ.get("SO101_XML"), ROOT / "ik_chess/ik_chess/assets/so101/so101.xml",
              ROOT / "third_party/vla-chess/assets/so101/so101.xml",
              "/home/andrew/berkeley/cs180/final_project/chess-bot/third_party/vla-chess/assets/so101/so101.xml"):
        if p and Path(p).exists():
            return Path(p)
    return None


@pytest.mark.skipif(_mjcf() is None, reason="so101.xml not available")
def test_matches_mujoco_render():
    import mujoco
    spec = mujoco.MjSpec.from_file(str(_mjcf()))
    base = next(b for b in spec.bodies if b.name == "base")
    base.pos = [0, 0, W.ARM_RAISE]
    base.quat = [np.cos(np.pi / 4), 0, 0, np.sin(np.pi / 4)]
    # a checker board plane at z=0.0235 centred (0, .238): 8x8 cells of 30.9 mm, light/dark
    sq = 0.0309
    for col in range(8):
        for row in range(8):
            g = spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[sq / 2, sq / 2, 0.0005],
                                        pos=[(col - 3.5) * sq, 0.238 + (row - 3.5) * sq, 0.0235],
                                        rgba=[1, 1, 1, 1] if (col + row) % 2 else [0.05, 0.05, 0.05, 1],
                                        contype=0, conaffinity=0)
    spec.worldbody.add_light(pos=[0, 0.2, 1], dir=[0, 0, -1], diffuse=[1, 1, 1], castshadow=False)
    spec.visual.headlight.ambient = [0.6, 0.6, 0.6]
    spec.visual.headlight.diffuse = [0.5, 0.5, 0.5]
    grip = next(b for b in spec.bodies if b.name == "gripper")
    cam = grip.add_camera(name="wrist")
    cam.pos = list(W.WRIST_T)
    R = W.mount_pose()[:3, :3] * np.array([1, -1, -1])   # OpenCV -> MuJoCo axes
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, R.flatten())
    cam.quat = list(quat)
    cam.fovy = float(np.rad2deg(2 * np.arctan(np.tan(np.deg2rad(W.CAM_HFOV) / 2) * 360 / 640)))
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 640, 360
    m = spec.compile()
    d = mujoco.MjData(m)
    q = np.array([-0.0688, -0.5217, 0.3345, 1.4612, -0.2679])   # ~20 cm above the board, looking down
    for n, v in zip(W.ARM_JOINTS, q):
        d.qpos[m.joint(n).qposadr[0]] = v
    mujoco.mj_forward(m, d)
    # FK parity: camera position and axes
    T = W.camera_pose(q)
    assert np.allclose(d.cam_xpos[m.camera("wrist").id], T[:3, 3], atol=1e-4)
    os.environ.setdefault("MUJOCO_GL", "osmesa")
    r = mujoco.Renderer(m, 360, 640)
    r.update_scene(d, camera="wrist")
    img = r.render().astype(float).mean(2)
    Tcb = W.board_to_camera(q, (0.0, 0.238))
    ok = tot = 0
    for col in range(8):
        for row in range(8):
            uv, zz = W.project([[(col - 3.5) * 30.9, (row - 3.5) * 30.9, 0.0]], Tcb)
            u, v, z = float(uv[0, 0]), float(uv[0, 1]), float(zz[0])
            if z > 0 and 3 <= u < 637 and 3 <= v < 357:
                tot += 1
                light = (col + row) % 2 == 1
                ok += (img[int(v), int(u)] > 128) == light
    assert tot >= 20 and ok >= 0.9 * tot, (ok, tot)   # a few centres are hidden by the jaw


def test_official_hexnut_matches_fit():
    a, b = W.mount_pose("kripner_fit"), W.mount_pose("hexnut_official")
    ang = np.degrees(np.arccos(np.clip(a[:3, 2] @ b[:3, 2], -1, 1)))
    assert ang < 1.0 and np.linalg.norm(a[:3, 3] - b[:3, 3]) < 0.007
