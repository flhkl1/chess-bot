import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
from real import handeye as H
from real.config import Config
from real.twin import Twin
from real.tests.test_boardlayout import make_model


@pytest.fixture(scope="module")
def kin():
    return Twin(Config(arm="extended"), make_model("black", cx=0, cy=232.4, yaw_files=180.0)).kin


def grid():
    xs, ys = np.meshgrid(np.arange(1, 7) * 0.03, np.arange(1, 4) * 0.03)
    return np.c_[xs.ravel(), ys.ravel(), np.zeros(xs.size)]


def synth(kin, Tgc, Tbt, n=20, noise=0.0, seed=1):
    rng = np.random.default_rng(seed)
    K = np.array([[826.0, 0, 640], [0, 826.0, 360], [0, 0, 1]])
    obj = grid()
    out = []
    q_base = np.array([0.0, -0.2, 0.9, 0.9, 0.0])
    while len(out) < n:
        q5 = q_base + rng.uniform(-0.35, 0.35, 5)
        Tcb = np.linalg.inv(H.gripper_pose(kin, q5) @ Tgc) @ Tbt
        pc = (Tcb[:3, :3] @ obj.T).T + Tcb[:3, 3]
        if (pc[:, 2] < 0.05).any():
            continue
        uv = (K @ pc.T).T
        uv = uv[:, :2] / uv[:, 2:3]
        if (uv[:, 0] < 20).any() or (uv[:, 0] > 1260).any() or (uv[:, 1] < 20).any() or (uv[:, 1] > 700).any():
            continue
        out.append(dict(q5=q5, obj=obj, img=uv + rng.normal(0, noise, uv.shape)))
    return out, K


def true_mount():
    R = cv2.Rodrigues(np.array([2.6, 0.1, -0.05]))[0]
    return H._T(R, [0.004, 0.066, -0.012])


def test_hand_eye_recovers_mount_without_noise(kin):
    # a board somewhere the camera can see: choose the target pose so that the base pose sees it
    Tgc = true_mount()
    Tg0 = H.gripper_pose(kin, [0.0, -0.2, 0.9, 0.9, 0.0])
    Tbt = Tg0 @ Tgc @ H._T(cv2.Rodrigues(np.array([0.05, 0.0, 0.0]))[0], [-0.09, -0.05, 0.25])
    obs, K = synth(kin, Tgc, Tbt, noise=0.0)
    res = H.solve_hand_eye(obs, kin, K, np.zeros(5))
    assert np.abs(res["T_gripper_cam"] - Tgc).max() < 2e-3
    assert H.accept(res)


def test_hand_eye_with_pixel_noise_is_accepted_and_close(kin):
    Tgc = true_mount()
    Tg0 = H.gripper_pose(kin, [0.0, -0.2, 0.9, 0.9, 0.0])
    Tbt = Tg0 @ Tgc @ H._T(np.eye(3), [-0.09, -0.05, 0.25])
    obs, K = synth(kin, Tgc, Tbt, n=25, noise=0.5)
    res = H.solve_hand_eye(obs, kin, K, np.zeros(5))
    assert np.linalg.norm(res["T_gripper_cam"][:3, 3] - Tgc[:3, 3]) < 0.01
    assert H.accept(res), (res["rms_px"], res["rms_mm"])


def test_wrong_fk_is_rejected(kin):
    """Corrupt one joint offset (the issue-#8 failure): the verification must NOT accept it."""
    Tgc = true_mount()
    Tg0 = H.gripper_pose(kin, [0.0, -0.2, 0.9, 0.9, 0.0])
    Tbt = Tg0 @ Tgc @ H._T(np.eye(3), [-0.09, -0.05, 0.25])
    obs, K = synth(kin, Tgc, Tbt, n=20)
    for o in obs:
        o["q5"] = o["q5"] + np.array([0.0, 0.12 * np.sin(3 * o["q5"][2]), 0.0, 0.08, 0.0]) * np.sign(o["q5"][1] + 0.2)
    res = H.solve_hand_eye(obs, kin, K, np.zeros(5))
    assert not H.accept(res)


def test_too_few_views(kin):
    with pytest.raises(ValueError):
        H.solve_hand_eye([], kin, np.eye(3), np.zeros(5))
