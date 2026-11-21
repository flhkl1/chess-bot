"""Apply a wrist hand-eye solve (handeye_fit.py's fit.json) to the rig's calibration, in one consistent step:

  1. joint corrections (shoulder lift, elbow, wrist flex) are added to calib/joint_residual_deg.json, so the arm's
     model matches what the wrist camera saw;
  2. the fixed cameras and the board model move together by ONE rigid correction T_corr = T_base<-sheet (the arm's
     view of the ChArUco sheet, through the corrected FK) @ inv(T_robot<-sheet as the fixed cameras put it). Moving
     both cameras and the board by the same transform keeps everything the cameras measured (board, pieces) exactly as
     it was relative to the cameras, and puts it where the ARM finds it;
  3. the wrist mount T_gripper<-cam goes to calib/wrist_hand_eye.json.
Every changed file is copied to calib/before_handeye_<time>/ first.

  python ik_chess/real/apply_handeye.py runs/handeye_<time>/fit.json [--dry]
"""
import argparse
import json
import shutil
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real import paths  # noqa: E402,F401
from real.config import Config  # noqa: E402


def rot_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def mean_T(Ts):
    t = np.mean([T[:3, 3] for T in Ts], 0)
    U, _, Vt = np.linalg.svd(np.mean([T[:3, :3] for T in Ts], 0))
    R = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("fit")
    ap.add_argument("--config", default=None)
    ap.add_argument("--dry", action="store_true", help="print what would change, write nothing")
    a = ap.parse_args()
    cfg = Config.load(a.config)
    fit = json.loads(Path(a.fit).read_text())
    Tbs = np.array(fit["T_base_sheet"], float)
    Tbs[:3, 3] *= 1000.0                                          # m -> mm (the fixed-camera files are in mm)
    corr = {}
    for v, f in fit["fixed"].items():
        Trs = np.array(f["T_robot_sheet_cam"], float)
        corr[v] = Tbs @ np.linalg.inv(Trs)
    if not corr:
        sys.exit("fit.json has no fixed-camera view of the sheet")
    T = mean_T(list(corr.values()))
    centre = np.array(json.loads(Path(cfg.board_model).read_text())["center_mm"], float)
    for v, Tv in corr.items():
        moved = (Tv @ np.r_[centre, 1])[:3] - centre
        print(f"{v}: correction moves the board centre by {np.round(moved, 1).tolist()} mm, rotation {rot_deg(Tv[:3, :3]):.2f} deg")
    moved = (T @ np.r_[centre, 1])[:3] - centre
    spread = max(np.linalg.norm((Tv @ np.r_[centre, 1])[:3] - (T @ np.r_[centre, 1])[:3]) for Tv in corr.values())
    print(f"applied (mean of {len(corr)}): board centre moves {np.round(moved, 1).tolist()} mm (|.| {np.linalg.norm(moved):.1f}), "
          f"rotation {rot_deg(T[:3, :3]):.2f} deg; the cameras disagree by {spread:.1f} mm at the board centre")
    jc = fit["joint_corrections_deg"]
    print("joint corrections (deg):", {k: round(v, 2) for k, v in jc.items()})
    if a.dry:
        print("--dry: nothing written")
        return

    root = Path(cfg.board_model).parent
    bak = root / time.strftime("before_handeye_%Y%m%d_%H%M%S")
    bak.mkdir()
    for p in (cfg.board_model, cfg.extrinsics_overhead, cfg.joint_residual, cfg.hand_eye):
        if Path(p).exists():
            shutil.copy(p, bak / Path(p).name)
    R, t = T[:3, :3], T[:3, 3]
    P = lambda x: (R @ np.asarray(x, float) + t).tolist()       # noqa: E731
    D = lambda x: (R @ np.asarray(x, float)).tolist()           # noqa: E731

    cams = json.loads(Path(cfg.extrinsics_overhead).read_text())
    for c in cams:
        c["T_rc"] = (T @ np.array(c["T_rc"], float)).tolist()
    Path(cfg.extrinsics_overhead).write_text(json.dumps(cams, indent=1))

    bm = json.loads(Path(cfg.board_model).read_text())
    bm["corners_mm"] = {k: P(v) for k, v in bm["corners_mm"].items()}
    for k in ("center_mm", "origin_mm"):
        if bm.get(k) is not None:
            bm[k] = P(bm[k])
    for k in ("normal", "files_dir", "ranks_dir"):
        bm[k] = D(bm[k])
    bm["top_surface_z_mm"] = bm["center_mm"][2]
    bm["yaw_deg"] = float(np.degrees(np.arctan2(bm["files_dir"][1], bm["files_dir"][0])))
    bm.setdefault("notes", {})["handeye_correction"] = dict(fit=str(a.fit), T_corr=T.tolist(), date=time.strftime("%Y-%m-%d %H:%M"))
    Path(cfg.board_model).write_text(json.dumps(bm, indent=1))

    r = json.loads(Path(cfg.joint_residual).read_text())
    for k, v in jc.items():
        r[k] = round(float(r.get(k, 0.0)) + float(v), 3)
    r["_comment"] = r.get("_comment", "") + f"; + wrist hand-eye joint corrections ({Path(a.fit).parent.name})"
    Path(cfg.joint_residual).write_text(json.dumps(r, indent=1))

    from real import handeye as H
    Tgc = np.array(fit["T_gripper_cam"], float)
    K = np.array(fit.get("K", [[1, 0, 0], [0, 1, 0], [0, 0, 1]]), float)
    H.save(dict(T_gripper_cam=Tgc, rms_px=fit["rms_px"], rms_mm=fit.get("rms_mm", 0.0), n=fit["n"],
                method="bundle adjustment with joint corrections (handeye_fit.py)"), cfg.hand_eye, K, np.zeros(5),
           tuple(cfg.cam_size), cfg.arm)
    print(f"written: {cfg.extrinsics_overhead}, {cfg.board_model}, {cfg.joint_residual}, {cfg.hand_eye}; backups in {bak}")


if __name__ == "__main__":
    main()
