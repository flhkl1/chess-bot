"""Sim check for the far travel limit of layout_10ft_D.json (rev 12): with the platform at x 2750 the camera pairs see NO ChArUco tile (T2a/T2b are loose spares), so the
carriage must localize from board 3's visible corners. This projects the 49 inner checker corners of board 3 into the row's two platform cameras (pinhole, same model as
check_layout_10ft_D_cameras.py), adds Gaussian pixel noise (sigma = 0.58 px, the rig's pose_ov_guided residual), fits the camera pose with cv2.solvePnP (planar, iterative) from
the corners that are inside the frame (20 px margin) and reports the error of the recovered PLATFORM position (x, y) and yaw against the truth, 95th percentile over trials.
Pose is fitted per camera and the pair is combined by averaging the two platform estimates. Not a render: no blur, no lens distortion, no corner mis-detection (the rig matched
42 of 49). Usage: python3 check_far_limit_localization_10ft_D.py [layout.json] [platform_x]
"""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import check_layout_10ft_D_cameras as cc  # noqa: E402

SIGMA_PX = 0.58
TRIALS = 200


def inner_corners(b):
    s, br, z = b["square_mm"], b["border_mm"], b["top_z_above_table"]
    sg = 1.0 if b["y_near"] > 0 else -1.0
    x0 = b["centre_x"] - 4 * s
    y0 = b["y_near"] + sg * br
    return np.array([[x0 + i * s, y0 + sg * j * s, z] for j in range(1, 8) for i in range(1, 8)])


def main(path=None, xp=None, seed=1):
    L = json.loads(Path(path or Path(__file__).resolve().parents[1] / "layout_10ft_D.json").read_text())
    xp = L["travel"]["platform_centre_x"][1] if xp is None else xp
    rng = np.random.default_rng(seed)
    out = {"rev": L["rev"], "platform_x": xp, "sigma_px": SIGMA_PX, "trials": TRIALS, "rows": {}}
    for row in (1, 2):
        b = next(b for b in L["boards"] if b["row"] == row and b["index"] == 3)
        P = inner_corners(b)
        cams = [c for c in cc.cameras_at(L, xp) if c[0]["row"] == row]
        K, seen = [], []
        for (c, p, R, f, w, h) in cams:
            u, v, z = cc.project(R, p, f, w, h, P)
            ok = cc.in_frame(u, v, z, w, h)
            seen.append(int(ok.sum()))
            K.append((c, p, R, f, w, h, ok, np.column_stack([u, v])))
        errs = []
        for _ in range(TRIALS):
            est = []
            for (c, p, R, f, w, h, ok, uv) in K:
                if ok.sum() < 6:
                    continue
                pix = uv[ok] + rng.normal(0, SIGMA_PX, (int(ok.sum()), 2))
                Km = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
                good, rv, tv = cv2.solvePnP(P[ok], pix, Km, None, flags=cv2.SOLVEPNP_ITERATIVE)
                if not good:
                    continue
                Rw2c = cv2.Rodrigues(rv)[0]
                cam_pos = (-Rw2c.T @ tv).ravel()                          # camera centre in the board/table frame
                Rc2w = Rw2c.T                                             # columns = camera axes in the table frame
                est.append((cam_pos - p, Rc2w, R))
            if len(est) < 2:
                errs.append((float("inf"), float("inf"), float("inf")))
                continue
            dx = np.mean([e[0][0] for e in est]); dy = np.mean([e[0][1] for e in est])
            yaws = []
            for (_, Rc2w, R) in est:
                Rerr = Rc2w.T @ R                                          # estimate-to-truth rotation
                yaws.append(math.degrees(math.atan2(Rerr[1, 0], Rerr[0, 0])))
            errs.append((dx, dy, float(np.mean(np.abs(yaws)))))
        E = np.array(errs)
        out["rows"][f"R{row}B3"] = {"corners_in_view_per_camera": seen, "platform_x_error_mm_p95": round(float(np.percentile(np.abs(E[:, 0]), 95)), 2),
                                    "platform_y_error_mm_p95": round(float(np.percentile(np.abs(E[:, 1]), 95)), 2), "rotation_error_deg_p95": round(float(np.percentile(E[:, 2], 95)), 3)}
    return out


if __name__ == "__main__":
    print(json.dumps(main(*(sys.argv[1:2] or [None]), *([float(sys.argv[2])] if len(sys.argv) > 2 else [])), indent=1))
