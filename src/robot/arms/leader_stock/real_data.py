#!/usr/bin/env python3
"""Real SO-101 teleop, stock leader -> stock follower: Kripner's 261 king-move episodes (HF Kripi/so101-chess-king-moves-real, 30 fps, 61 547 frames).
`action` is the LEADER's reading (LeRobot calibrated degrees); `observation.state` is the follower's.  We (1) check our FK reproduces the board geometry on the
stock arm, (2) feed the same leader angles to the LONG arm's kinematics and report what changes (reach, height, TCP path), (3) count how often the long
follower's soft limit (shoulder_lift >= -57 deg) would clip these real leader commands.   -> results/leader_stock/real_replay.{json,npz}
Needs: the dataset (chess-bot/data/lerobot/Kripi/...) and Kripner's repo (chess-bot/third_party/vla-chess, for his calibration mapping)."""
import glob
import json
import os
import sys
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
import kin_tools as K  # noqa: E402

MAIN = Path(os.environ.get("CHESS_BOT_MAIN", common.REPO.parent / "chess-bot"))
VLA = MAIN / "third_party" / "vla-chess"
DATA = MAIN / "data" / "lerobot" / "Kripi" / "so101-chess-king-moves-real"
OUT = common.REPO / "results" / "leader_stock"
CELL, BCEN = 0.2475 / 8, (0.0, 0.238)      # his board (30.9 mm cells), world frame; arm origin at (0, 0), facing +y


def world_to_arm(xy):      # his world frame is the arm frame rotated by +90 deg about z
    return np.array([xy[1], -xy[0]])


def main():
    sys.path.insert(0, str(VLA))
    from arm import mapping as MP          # noqa: E402  (Kripner's calibrated-degree <-> model-radian mapping)
    df = pd.concat([pd.read_parquet(f, columns=["observation.state", "action", "episode_index"]) for f in sorted(glob.glob(str(DATA / "data/chunk-000/*.parquet")))])      # joint columns only, never the videos
    A = np.stack(df["action"].values).astype(float); S = np.stack(df["observation.state"].values).astype(float)
    ep = df["episode_index"].values
    qa, _ = MP.urdf_from_deg(A)            # leader angles, model radians (5 arm joints)
    qs, _ = MP.urdf_from_deg(S)
    st, lg = K.stock(), K.long_arm()
    P_st = np.array([st.rel(q) for q in qa]); P_lg = np.array([lg.rel(q) for q in qa])
    P_stf = np.array([st.rel(q) for q in qs])
    lift = qa[:, 1]
    r_st = np.linalg.norm(P_st[:, :2], axis=1); r_lg = np.linalg.norm(P_lg[:, :2], axis=1)
    res = dict(
        frames=int(len(df)), episodes=int(len(np.unique(ep))), fps=30,
        leader_vs_follower_state_mean_abs_deg=[float(x) for x in np.abs(A - S).mean(0)],
        stock_tcp_forward_mm=[float(P_st[:, 1].min() * 0 + (P_st[:, 0] - 0).min() * 1000), float(P_st[:, 0].max() * 1000)],
        stock_tcp_radial_mm_p5_p95=[float(np.percentile(r_st, 5) * 1000), float(np.percentile(r_st, 95) * 1000)],
        long_tcp_radial_mm_p5_p95=[float(np.percentile(r_lg, 5) * 1000), float(np.percentile(r_lg, 95) * 1000)],
        radial_scale_median=float(np.median(r_lg / r_st)),
        long_tcp_height_mm_p5_p95=[float(np.percentile(P_lg[:, 2] * 1000, 5)), float(np.percentile(P_lg[:, 2] * 1000, 95))],
        stock_tcp_height_mm_p5_p95=[float(np.percentile(P_st[:, 2] * 1000, 5)), float(np.percentile(P_st[:, 2] * 1000, 95))],
        frac_long_tcp_below_table=float(np.mean(P_lg[:, 2] < -K.ARM_RAISE)),
        frac_stock_tcp_below_table=float(np.mean(P_st[:, 2] < -K.ARM_RAISE)),
        soft_limit_lift_rad=common.LIFT_SOFT_LIMIT_RAD,
        frac_frames_lift_below_soft_limit=float(np.mean(lift < common.LIFT_SOFT_LIMIT_RAD)),
        frac_episodes_with_any_clip=float(np.mean([np.any(lift[ep == e] < common.LIFT_SOFT_LIMIT_RAD) for e in np.unique(ep)])),
        lift_deg_p1_p50_p99=[float(np.degrees(np.percentile(lift, p))) for p in (1, 50, 99)], lift_deg_min=float(np.degrees(lift.min())),
        joint_range_deg={j: [float(np.degrees(qa[:, i].min())), float(np.degrees(qa[:, i].max()))] for i, j in enumerate(common.ARM_JOINTS)},
    )
    # FK check on the stock arm: at the grasp (gripper closes after being open) the TCP must be near the source cell, at the release near the target cell (his board)
    mv = json.load(open(DATA / "meta/moves.json"))["moves"]

    def cell_arm(sq):
        f = "abcdefgh".index(sq[0]); row = 8 - int(sq[1]); col = 7 - f      # row 0 = rank 8 nearest the robot; files from White's left = +x
        return world_to_arm((BCEN[0] + (col - 3.5) * CELL, BCEN[1] + (row - 3.5) * CELL))
    errs, errs_t, vec = [], [], []
    for e in np.unique(ep):
        i = np.where(ep == e)[0]; g = A[i, 5]
        op = np.where(g > 12)[0]
        if len(op) == 0:
            continue
        cl = [k for k in range(op[0], len(g)) if g[k] < 5 and g[k - 1] >= 5]
        if not cl:
            continue
        k0 = i[cl[0]]
        dv = (P_st[k0, :2] + st.pan_xy - cell_arm(mv[str(e)]["source"])) * 1000
        vec.append(dv)
        errs.append(float(np.linalg.norm(dv)))
        rel = [k for k in range(cl[0], len(g)) if g[k] > 8 and g[k - 1] <= 8]
        if rel:
            k1 = i[rel[0]]
            errs_t.append(float(np.linalg.norm(P_st[k1, :2] + st.pan_xy - cell_arm(mv[str(e)]["target"])) * 1000))
    res["fk_check_grasp_to_source_cell_mm_median_p90"] = [float(np.median(errs)), float(np.percentile(errs, 90))]
    res["fk_check_release_to_target_cell_mm_median_p90"] = [float(np.median(errs_t)), float(np.percentile(errs_t, 90))]
    vec = np.array(vec)
    res["fk_check_grasp_offset_mean_mm_arm_xy"] = [float(x) for x in vec.mean(0)]
    res["fk_check_grasp_scatter_about_mean_mm_rms"] = float(np.sqrt(((vec - vec.mean(0)) ** 2).sum(1).mean()))
    res["fk_check_n"] = [len(errs), len(errs_t)]
    OUT.mkdir(parents=True, exist_ok=True)
    json.dump(res, open(OUT / "real_replay.json", "w"), indent=1)
    np.savez_compressed(OUT / "real_replay.npz", episode=ep.astype(np.int16), q_leader=qa.astype(np.float32), P_stock=P_st.astype(np.float32), P_long=P_lg.astype(np.float32),
                        grip=A[:, 5].astype(np.float32), fps=30)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
