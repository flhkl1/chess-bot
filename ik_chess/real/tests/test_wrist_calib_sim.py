"""scripts/long_arm/wrist_calib.py offline (#602): wrist frames RENDERED in MuJoCo at the fixed poses through a KNOWN, perturbed camera mount
(3 mm and 1.5 deg), then

  control  the true mount          -> `check` PASSES (the renderer, the corner finder and the residuals agree);
  RED      the nominal calib file  -> `check` FAILS on the residual (not on too few corners);
  GREEN    `fit` from the nominal  -> recovers the mount within 0.5 mm / 0.2 deg, and `check` on poses the fit never saw PASSES.

Builds the long rig's twin (calib/ik_real_long.json, hardware/so101_long_print) and renders on CPU (MUJOCO_GL=osmesa on the runners)."""
import os
import sys
from pathlib import Path

import chess
import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "scripts" / "long_arm"))
import wrist_calib as WC  # noqa: E402

CFG = ROOT / "calib" / "ik_real_long.json"
# the perturbation of the camera, in its own frame: 3 mm and 1.5 deg about axes that are not the coordinate axes
TRUE_DELTA = np.r_[np.radians(1.5) * np.array([0.6, -0.5, 0.62]) / np.linalg.norm([0.6, -0.5, 0.62]), 3e-3 * np.array([0.5, -0.6, 0.62]) / np.linalg.norm([0.5, -0.6, 0.62])]
TOL_MM, TOL_DEG = 0.5, 0.2
# 10 poses to fit on (a few edge squares may be out of the planner's reach) (the full set's squares, heights and turns cycled), the 5 check poses to judge on (other squares: nothing is fitted to them)
FIT_POSES = [(sq, (92, 130)[i % 2], (0, 90, -90)[i % 3]) for i, sq in enumerate(("b2", "g2", "d3", "e4", "d5", "e6", "b7", "g7", "c4", "f5"))]


def _square_boxes(spec, bm, mujoco):
    """The 64 squares as thin boxes whose top faces lie on the board plane, corners on the model's lattice points (a1 dark)."""
    from real.wrist_board import board_point
    mat = spec.add_material()
    mat.name, mat.specular, mat.shininess, mat.reflectance = "flat", 0.0, 0.0, 0.0
    for f in range(8):
        for r in range(8):
            a, b, c = board_point(bm, f, r), board_point(bm, f + 1, r), board_point(bm, f, r + 1)
            ex, ey = b - a, c - a
            n = np.cross(ex, ey)
            n /= np.linalg.norm(n)
            R = np.stack([ex / np.linalg.norm(ex), ey / np.linalg.norm(ey), n], 1)
            quat = np.zeros(4)
            mujoco.mju_mat2Quat(quat, R.flatten())
            ctr = (board_point(bm, f + 0.5, r + 0.5)) - n * 0.0005
            g = spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[np.linalg.norm(ex) / 2, np.linalg.norm(ey) / 2, 0.0005],
                                        pos=ctr, quat=quat, contype=0, conaffinity=0, material="flat",
                                        rgba=[0.04, 0.04, 0.04, 1] if (f + r) % 2 == 0 else [0.95, 0.95, 0.95, 1])
    return spec


class Renderer:
    """A pinhole camera with newK's intrinsics at an OpenCV-convention pose T (4x4, robot frame, m), looking at the board's squares."""

    def __init__(self, bm, K, size, pp_add=-0.5):
        import mujoco
        self.mujoco, self.size = mujoco, size
        spec = mujoco.MjSpec()
        spec.visual.global_.offwidth, spec.visual.global_.offheight = size
        spec.visual.headlight.ambient = [0.7, 0.7, 0.7]
        spec.visual.headlight.diffuse = [0.3, 0.3, 0.3]
        spec.visual.headlight.specular = [0, 0, 0]
        _square_boxes(spec, bm, mujoco)
        body = spec.worldbody.add_body(name="cam", mocap=True)
        cam = body.add_camera(name="wrist")
        cam.resolution = list(size)
        cam.focal_pixel = [float(K[0, 0]), float(K[1, 1])]
        # MuJoCo's principal_pixel is the offset of the image center FROM the principal point (sign opposite to K's). Its pixel centers sit at +0.5
        # where OpenCV's sit at integers, and the corner finder reads OpenCV pixel coordinates. The constant pp_add was measured against the
        # projected lattice on 20 poses, 2026-12-14: +0.5 left every corner at exactly (-1.0, -1.0) px (median 1.4 px, the "1.4 px bias"), +1.5 at
        # (-2, -2), and -0.5 at (0.0, 0.0), median 0.05 px.
        cam.principal_pixel = [float(size[0] / 2 - K[0, 2]) + pp_add, float(size[1] / 2 - K[1, 2]) + pp_add]
        cam.sensor_size = [1.0, 1.0 * size[1] / size[0]]
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.r = mujoco.Renderer(self.model, size[1], size[0])

    def __call__(self, T):
        R = np.asarray(T[:3, :3]) @ np.diag([1.0, -1.0, -1.0])        # OpenCV (x right, y down, z forward) -> MuJoCo (x right, y up, looks down -z)
        quat = np.zeros(4)
        self.mujoco.mju_mat2Quat(quat, R.flatten())
        self.data.mocap_pos[0], self.data.mocap_quat[0] = T[:3, 3], quat
        self.mujoco.mj_forward(self.model, self.data)
        self.r.update_scene(self.data, camera="wrist")
        return self.r.render().copy()                                  # RGB


@pytest.fixture(scope="module")
def rig(tmp_path_factory):
    """cfg, flat-twin WristBoard (the nominal mount from the calib file), the planner twin, the true mount, and the frames of both pose sets."""
    from real.boardlayout import load_model
    from real.config import Config
    from real.twin import Twin
    cwd = os.getcwd()
    os.chdir(ROOT)
    try:
        cfg = Config.load(str(CFG))
        bm = load_model(cfg.board_model)
        wb, _ = WC.make_wb(cfg, bm)
        planner = Twin(cfg, bm)
        nominal = wb.mount.copy()
        true = nominal @ WC.mount_delta(TRUE_DELTA)
        rend = Renderer(bm, wb.K, (1280, 720))
        board = chess.Board(WC.EMPTY_FEN)

        def frames(specs, d):
            d.mkdir(parents=True, exist_ok=True)
            looks = []

            def move(plan, lock):
                return np.asarray(plan.traj[-1], float)
            for spec, q in WC.walk(planner, board, specs, planner.ready_q(), move):
                if q is None:
                    continue
                wb.mount = true
                T = wb.cam_pose(np.asarray(q, float)[:5])
                wb.mount = nominal
                name = f"look_{spec[0]}_{spec[1]}_{spec[2]:+d}.png"
                cv2.imwrite(str(d / name), cv2.cvtColor(rend(T), cv2.COLOR_RGB2BGR))
                looks.append(dict(square=spec[0], height_mm=spec[1], turn_deg=spec[2], q=[float(v) for v in q[:5]], image=name))
            return looks
        base = tmp_path_factory.mktemp("wrist_calib")
        fit_dir, chk_dir = base / "fit", base / "check"
        fit_looks, chk_looks = frames(FIT_POSES, fit_dir), frames(WC.CHECK_POSES, chk_dir)
    finally:
        os.chdir(cwd)
    assert len(fit_looks) >= WC.FIT_MIN_LOOKS, f"only {len(fit_looks)} of {len(FIT_POSES)} fit poses reachable: {[(l['square'], l['height_mm'], l['turn_deg']) for l in fit_looks]}"
    assert len(chk_looks) >= WC.MIN_LOOKS, f"only {len(chk_looks)} of {len(WC.CHECK_POSES)} check poses reachable"
    yield dict(wb=wb, bm=bm, nominal=nominal, true=true, fit=(fit_looks, fit_dir), chk=(chk_looks, chk_dir))
    wb.mount = nominal


def _judge(r, mount):
    wb = r["wb"]
    wb.mount = mount
    try:
        looks, d = r["chk"]
        st = WC.stats(wb, r["bm"], WC.detect(wb, looks, d))
        return st, WC.verdict(st)
    finally:
        wb.mount = r["nominal"]


def test_renderer_and_finder_agree_with_projection(rig):
    """The frames themselves: through the TRUE mount every found corner sits on its projected lattice point (renderer / K / pose conventions)."""
    wb = rig["wb"]
    looks, d = rig["chk"]
    wb.mount = rig["true"]
    try:
        st = WC.stats(wb, rig["bm"], WC.detect(wb, looks, d))
    finally:
        wb.mount = rig["nominal"]
    assert st["median_px"] < 0.5, st
    assert all(p["n_corners"] >= WC.MIN_CORNERS for p in st["per_look"]), st["per_look"]


def test_control_true_mount_passes(rig):
    st, (ok, why) = _judge(rig, rig["true"])
    assert ok, (st, why)


def test_red_nominal_calib_fails_on_the_residual(rig):
    st, (ok, why) = _judge(rig, rig["nominal"])
    assert not ok, st
    assert all(p["n_corners"] >= WC.MIN_CORNERS for p in st["per_look"]), "must fail on the residual, not because the corners were lost"
    assert 2.0 < st["median_mm"] < 12.0, st                 # a 3 mm + 1.5 deg camera error is a few mm at the board


def test_green_fit_recovers_the_mount_and_check_passes(rig):
    wb = rig["wb"]
    looks, d = rig["fit"]
    M, det, cond = WC.fit(wb, rig["bm"], looks, d)
    assert cond > 1e-4, f"the pose set does not constrain the mount (Jacobian conditioning {cond:.1e})"
    D = np.linalg.inv(rig["nominal"]) @ rig["true"]          # the truth, as the correction the fit must find
    E = np.linalg.inv(D) @ M
    err_deg = np.degrees(np.linalg.norm(WC.rot_vec(E)))
    err_mm = 1000 * np.linalg.norm(E[:3, 3])
    assert err_mm < TOL_MM and err_deg < TOL_DEG, f"recovered within {err_mm:.2f} mm / {err_deg:.2f} deg (tolerance {TOL_MM} / {TOL_DEG})"
    st, (ok, why) = _judge(rig, rig["nominal"] @ M)           # poses the fit never saw
    assert ok, (st, why)


def test_write_calib_keeps_old_file_and_records_fit(rig, tmp_path):
    import json
    p = tmp_path / "wrist_hand_eye_long.json"
    p.write_text(json.dumps({"T_gripper_cam": np.eye(4).tolist(), "image_size": [1280, 720], "arm": "stock"}))
    st = WC.stats(rig["wb"], rig["bm"], [dict(square="a1", height_mm=92, turn_deg=0, q=[0, 0, 0, 0, 0], corners=[])])
    WC.write_calib(p, rig["wb"], np.eye(4), dict(st, median_mm=0.4, max_mm=1.1, median_px=0.3, max_px=0.9))
    d = json.loads(p.read_text())
    assert d["arm"] == "long" and d["median_mm"] == 0.4 and d["max_mm"] == 1.1 and d["n_frames"] == 1 and d["git_sha"] and d["date"]
    assert d["image_size"] == [1280, 720]
    assert len(list(tmp_path.glob("wrist_hand_eye_long.json.before_*"))) == 1


# --- the verdict rule itself (pure, no rendering) ---
def _st(median, per):
    return dict(n_looks=len(per), n_corners=sum(n for n, _ in per), median_mm=median, max_mm=9.0, median_px=1.0, max_px=3.0,
                per_look=[dict(square="a1", height_mm=92, turn_deg=0, n_corners=n, median_mm=m) for n, m in per])


def test_verdict_rule():
    good = [(30, 0.6)] * 5
    assert WC.verdict(_st(0.9, good))[0]                                      # tonight's by-hand fit: 0.9 mm median passes
    assert not WC.verdict(_st(1.2, good))[0]                                  # median over the limit
    assert not WC.verdict(_st(0.8, good[:4] + [(30, 2.5)]))[0]                # one look over the worst-look limit
    assert not WC.verdict(_st(0.5, [(30, 0.5), (30, 0.5), (30, 0.5), (3, 0.5), (2, 0.5)]))[0]    # corners lost: too few looks
    assert not WC.verdict(_st(None, []))[0]                                   # nothing found at all
