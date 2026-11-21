"""Solve the wrist-camera hand-eye calibration from handeye_capture.py views, together with joint-angle corrections,
and measure the fixed cameras' robot calibration against it.

Unknowns (bundle adjustment on every ChArUco corner in every wrist view, robust loss):
  T_gripper<-cam (6), T_base<-sheet (6), and extra joint offsets for shoulder lift, elbow and wrist flex (on top of
  calib/joint_residual_deg.json). The base pan offset cannot be seen this way (it is the sheet's own heading) and the
  wrist-roll offset is absorbed by the camera mount (the camera sits after the roll joint), so both stay fixed.
Then the fixed cameras: their photos of the same sheet (fixed/*.jpg, taken by the capture before the arm went limp)
put the sheet in the robot frame through their CURRENT extrinsics; the hand-eye solve puts it there through the arm's
FK. The difference, in mm at the sheet, is the robot <-> fixed-camera calibration error the grasps inherit.

  python ik_chess/real/handeye_fit.py [--samples calib/wrist_handeye_samples] [--save]
--save writes calib/wrist_hand_eye.json (and, with --save_offsets, adds the fitted joint offsets to
calib/joint_residual_deg.json, keeping a copy of the old file).
"""
import argparse
import json
import shutil
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real import paths  # noqa: E402,F401
from real import handeye as H  # noqa: E402
from real.config import Config  # noqa: E402

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
FIT_J = (1, 2, 3)


def rv(T):
    return np.r_[cv2.Rodrigues(T[:3, :3])[0].ravel(), T[:3, 3]]


def fit(obs, kin, K, Tgc0, Tbt0, fit_j=FIT_J, prior_deg=5.0):
    """Bundle adjustment; returns (Tgc, Tbt, delta_rad (5,), per-view rms px, sol)."""
    nj = len(fit_j)

    def unpack(x):
        d = np.zeros(5)
        d[list(fit_j)] = x[12:12 + nj]
        return H._pose_from(x[:6]), H._pose_from(x[6:12]), d

    def res(x):
        Tgc, Tbt, d = unpack(x)
        out = []
        for o in obs:
            Tcb = np.linalg.inv(H.gripper_pose(kin, o["q5"] + d) @ Tgc) @ Tbt
            pc = (Tcb[:3, :3] @ o["obj"].T).T + Tcb[:3, 3]
            uv = (K @ pc.T).T
            out.append((uv[:, :2] / uv[:, 2:3] - o["img"]).ravel())
        out.append(x[12:12 + nj] / np.radians(prior_deg))         # weak prior: offsets of a few degrees
        return np.concatenate(out)

    x0 = np.r_[rv(Tgc0), rv(Tbt0), np.zeros(nj)]
    sol = least_squares(res, x0, loss="soft_l1", f_scale=2.0,
                        x_scale=np.r_[np.full(3, 0.05), np.full(3, 0.005), np.full(3, 0.05), np.full(3, 0.005),
                                      np.full(nj, 0.02)])
    Tgc, Tbt, d = unpack(sol.x)
    r = res(sol.x)
    r = r[:len(r) - nj].reshape(-1, 2)              # drop the prior terms ([:-0] would drop everything)
    per, k = [], 0
    for o in obs:
        n = len(o["img"])
        per.append(float(np.sqrt(np.mean(np.sum(r[k:k + n] ** 2, 1)))))
        k += n
    return Tgc, Tbt, d, np.array(per), sol


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default=None)
    ap.add_argument("--samples", default="calib/wrist_handeye_samples")
    ap.add_argument("--fixed", default=None, help="fixed-camera photos of the sheet (default SAMPLES/fixed, else the "
                    "hand-held capture's: the sheet stays put between the two captures)")
    ap.add_argument("--save", action="store_true")
    ap.add_argument("--save_offsets", action="store_true")
    a = ap.parse_args()
    cfg = Config.load(a.config)
    from board_geometry import Camera, load_board_model
    from calib_charuco import detect, make_board
    from real.twin import Twin
    dirs = [Path(x) for x in a.samples.split(",")]             # several captures of the same, unmoved sheet
    d = dirs[0]
    obs, frames = [], []
    for dd in dirs:
        meta = json.loads((dd / "samples.json").read_text())
        K, sq = np.array(meta["K"]), meta.get("square_mm", 30.0)
        board = make_board(sq)
        fr = [(cv2.cvtColor(cv2.imread(str(dd / s["image"])), cv2.COLOR_BGR2RGB), s["q5"]) for s in meta["samples"]]
        frames += fr
        obs += H.observations_from_frames(fr, board)
    q = np.degrees(np.array([o["q5"] for o in obs]))
    print(f"{len(obs)} views; joint ranges (deg): " + ", ".join(f"{j} {q[:, i].min():.0f}..{q[:, i].max():.0f}"
                                                                for i, j in enumerate(JOINTS)))
    kin = Twin(cfg, load_board_model(cfg.board_model)).kin
    Tbg = [H.gripper_pose(kin, o["q5"]) for o in obs]
    Tct = [H.pnp(o["obj"], o["img"], K, np.zeros(5))[0] for o in obs]
    starts = []
    for m in ("TSAI", "PARK", "DANIILIDIS"):
        R, t = cv2.calibrateHandEye([T[:3, :3] for T in Tbg], [T[:3, 3:] for T in Tbg],
                                    [T[:3, :3] for T in Tct], [T[:3, 3:] for T in Tct],
                                    method=getattr(cv2, "CALIB_HAND_EYE_" + m))
        if np.isfinite(R).all() and np.isfinite(t).all():
            Tgc = H._T(R, t)
            starts.append((m, Tgc, H._mean_pose([Tbg[i] @ Tgc @ Tct[i] for i in range(len(obs))])))
    if not starts:
        sys.exit("no closed-form start: the views lack rotation variety (turn the wrist roll and tilt more)")
    best = None
    for m, Tgc0, Tbt0 in starts:                          # FK as it is (no joint corrections) from each start
        r0 = fit(obs, kin, K, Tgc0, Tbt0, fit_j=())
        if best is None or np.sqrt(np.mean(r0[3] ** 2)) < np.sqrt(np.mean(best[1][3] ** 2)):
            best = (m, r0)
    m, (Tgc_a, Tbt_a, _, per_a, _) = best
    print(f"hand-eye with the arm model as it is ({m} start): reprojection rms {np.sqrt(np.mean(per_a ** 2)):.2f} px, "
          f"worst view {per_a.max():.1f} px")
    Tgc, Tbt, dq, per, _ = fit(obs, kin, K, Tgc_a, Tbt_a)
    print(f"... and with joint corrections: rms {np.sqrt(np.mean(per ** 2)):.2f} px, worst {per.max():.1f} px; "
          "corrections (deg): " + ", ".join(f"{JOINTS[j]} {np.degrees(dq[j]):+.2f}" for j in FIT_J))
    zc = np.array([np.linalg.norm((np.linalg.inv(Tbg[i] @ Tgc) @ Tbt)[:3, 3]) for i in range(len(obs))])
    print(f"   (1 px at the median view distance {np.median(zc) * 1000:.0f} mm = {np.median(zc) / K[0, 0] * 1000:.2f} mm)")
    print("per-view rms px:", np.round(per, 1).tolist())
    print("camera position on the gripper (mm, gripper frame):", np.round(Tgc[:3, 3] * 1000, 1).tolist())

    # the fixed cameras' view of the same sheet
    cams = {c["name"]: Camera.from_dict(c) for c in json.load(open(cfg.extrinsics_overhead))}
    corners = board.getChessboardCorners().astype(float)          # sheet frame, mm
    out = dict(n=len(obs), samples=a.samples, K=K.tolist(), rms_mm=float(np.sqrt(np.mean(per ** 2)) * np.median(zc) / K[0, 0] * 1000),
               rms_px_model=float(np.sqrt(np.mean(per_a ** 2))), rms_px=float(np.sqrt(np.mean(per ** 2))),
               joint_corrections_deg={JOINTS[j]: float(np.degrees(dq[j])) for j in FIT_J},
               T_gripper_cam=Tgc.tolist(), T_base_sheet=Tbt.tolist(), fixed={})
    sheet_he = (Tbt[:3, :3] @ (corners / 1000).T).T * 1000 + Tbt[:3, 3] * 1000          # robot frame, mm, via the arm
    sheet_he_model = (Tbt_a[:3, :3] @ (corners / 1000).T).T * 1000 + Tbt_a[:3, 3] * 1000
    for v in ("overhead", "diagonal"):
        fdir = Path(a.fixed) if a.fixed else (d / "fixed" if (d / "fixed").exists() else Path("calib/wrist_handeye_samples/fixed"))
        img = cv2.imread(str(fdir / f"{v}.jpg"))
        if img is None:
            continue
        c, ids = detect(img, board)
        if ids is None or len(ids) < 8:
            print(f"{v}: the sheet is not visible enough in fixed/{v}.jpg")
            continue
        obj, im = board.matchImagePoints(c, ids)
        cam = cams[v]
        ok, rvec, tvec = cv2.solvePnP(obj, im, cam.K, cam.dist)
        Tcs = H._T(cv2.Rodrigues(rvec)[0], tvec.ravel())                        # mm
        Trs = cam.T_rc @ Tcs
        sheet_cam = (Trs[:3, :3] @ corners.T).T + Trs[:3, 3]
        dv = sheet_cam - sheet_he
        dv_a = sheet_cam - sheet_he_model
        print(f"{v}: sheet via the camera's extrinsics minus via the arm: mean {np.round(dv.mean(0), 1).tolist()} mm "
              f"(|.| {np.linalg.norm(dv.mean(0)):.1f}), spread {np.linalg.norm(dv - dv.mean(0), axis=1).max():.1f} mm"
              f" | without joint corrections: mean {np.round(dv_a.mean(0), 1).tolist()} (|.| {np.linalg.norm(dv_a.mean(0)):.1f})")
        out["fixed"][v] = dict(mean_mm=dv.mean(0).tolist(), mean_mm_model=dv_a.mean(0).tolist(),
                               spread_mm=float(np.linalg.norm(dv - dv.mean(0), axis=1).max()), T_robot_sheet_cam=Trs.tolist())
    res_dir = Path("runs") / f"handeye_{time.strftime('%Y%m%d_%H%M%S')}"
    res_dir.mkdir(parents=True, exist_ok=True)
    (res_dir / "fit.json").write_text(json.dumps(out, indent=1))
    print("wrote", res_dir / "fit.json")
    if a.save:
        res = dict(T_gripper_cam=Tgc, rms_px=out["rms_px"], rms_mm=float(out["rms_px"] * np.median(zc) / K[0, 0] * 1000),
                   n=len(obs), method=f"{m}+bundle(joint offsets {'on' if a.save_offsets else 'NOT saved: mount from the as-is model'})")
        if not a.save_offsets:
            res["T_gripper_cam"] = Tgc_a                    # consistent with the arm model as it is
        H.save(res, cfg.hand_eye, K, np.zeros(5), frames[0][0].shape[1::-1], cfg.arm)
        print("saved", cfg.hand_eye)
    if a.save_offsets:
        p = Path(cfg.joint_residual)
        shutil.copy(p, p.with_name(p.stem + time.strftime("_before_handeye_%H%M%S") + ".json"))
        r = json.loads(p.read_text())
        for j in FIT_J:
            r[JOINTS[j]] = round(float(r.get(JOINTS[j], 0.0)) + float(np.degrees(dq[j])), 3)
        r["_comment"] = r.get("_comment", "") + f"; + wrist hand-eye joint corrections {time.strftime('%H:%M')}"
        p.write_text(json.dumps(r, indent=1))
        print("updated", p)


if __name__ == "__main__":
    main()
