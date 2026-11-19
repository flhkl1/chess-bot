"""#21 test 5b, step 2: from the per-frame pattern poses of wrist_pnp.py, fit ONE board placement (x, y, yaw in the robot frame) and ONE camera mount (6-DoF in the gripper frame) to all frames, and
report the camera-pose error before (FK + Kripner's rig) and after, with episodes split in two halves (fit on one, test on the other).  python wrist_handeye.py FIT.json OUT.json"""
import json
import os
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "robot"), "/home/andrew/berkeley/cs180/final_project/chess-bot/third_party/vla-chess"]
import wrist_cam as W
import wrist_pnp as P

M0 = W.mount_pose()
RFB0 = (0.0, 0.238, 180.0)


def mount(v):
    M = np.eye(4)
    M[:3, :3] = cv2.Rodrigues(np.deg2rad(v[:3]).reshape(3, 1))[0] @ M0[:3, :3]
    M[:3, 3] = M0[:3, 3] + np.asarray(v[3:]) * 1e-3
    return M


def predict(row, board, M):
    G = W.gripper_pose(np.asarray(row["q"], float))
    RFB = W.robot_from_board((board[0], board[1]), board[2])
    return np.linalg.inv(G @ M) @ RFB


def resid(rows, board, M):
    out = []
    for r in rows:
        Tp, Tf = predict(r, board, M), np.array(r["T_fit"])
        Rp, tp = P.rigid(Tp)
        Rf, tf = P.rigid(Tf)
        cp, cf = -Rp.T @ tp * 1e3, -Rf.T @ tf * 1e3
        rv = cv2.Rodrigues(Rp @ Rf.T)[0].ravel()
        out.append(np.r_[(cp - cf), np.degrees(rv) * 3.0])  # 1 deg counts like 3 mm
    return np.concatenate(out)


def fit(rows):
    f = lambda p: resid(rows, (p[0], p[1], p[2]), mount(p[3:]))  # noqa: E731
    p0 = np.r_[RFB0[0], RFB0[1], RFB0[2], np.zeros(6)]
    r = least_squares(f, p0, loss="soft_l1", f_scale=15.0, x_scale=np.r_[0.01, 0.01, 2, 2, 2, 2, 5, 5, 5])
    return r.x


def err(rows, board, M):
    e = []
    for r in rows:
        te, de = P.pose_err(predict(r, board, M), np.array(r["T_fit"]))
        e.append((te, de))
    return np.array(e)


if __name__ == "__main__":
    R = [r for r in json.load(open(sys.argv[1])) if r["score_fit"] > 0.8 and r["n_sq"] >= 8]
    eps = sorted({r["ep"] for r in R})
    A = [r for r in R if eps.index(r["ep"]) % 2 == 0]
    B = [r for r in R if eps.index(r["ep"]) % 2 == 1]
    out = {"n_frames": len(R), "n_episodes": len(eps)}
    pct = lambda e: {"mm_p50": float(np.percentile(e[:, 0], 50)), "mm_p90": float(np.percentile(e[:, 0], 90)), "deg_p50": float(np.percentile(e[:, 1], 50)), "deg_p90": float(np.percentile(e[:, 1], 90))}  # noqa: E731
    out["fk_all"] = pct(err(R, RFB0, M0))
    for name, tr, te in (("fit_A_test_B", A, B), ("fit_B_test_A", B, A)):
        p = fit(tr)
        out[name] = {"params(x,y,yaw,rotXYZ deg,tXYZ mm)": p.tolist(), "train": pct(err(tr, p[:3], mount(p[3:]))), "test": pct(err(te, p[:3], mount(p[3:]))), "test_fk": pct(err(te, RFB0, M0))}
    p = fit(R)
    out["fit_all"] = {"params": p.tolist(), **pct(err(R, p[:3], mount(p[3:])))}
    json.dump(out, open(sys.argv[2], "w"), indent=1)
    print(json.dumps(out, indent=1))
