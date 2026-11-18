#!/usr/bin/env python3
"""Board-wide mapping: for the 64 squares of the 57 mm board (25 mm border, pan axis 100 mm from the playing area, robot on white's side) the LONG follower's
joint angles for a vertical grasp (pawn and king heights), the STOCK leader's TCP at the SAME angles, how well the two TCP maps agree up to a scale,
mm of follower TCP per leader encoder tick, and the leader's TCP height above its own base plane.  -> results/leader_stock/board_mapping.{json,npz}
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
import kin_tools as K  # noqa: E402

S, GAP, ZB = 0.057, 0.100, 0.0235
HK = 1.67 * S
Z_GRASP = {"pawn": ZB + 0.265 * HK, "king": ZB + 0.65 * HK}
OUT = common.REPO / "results" / "leader_stock"


def squares(arm):
    out = {}
    for f in range(8):
        for r in range(8):
            fwd = GAP + (r + 0.5) * S
            lat = (f - 3.5) * S
            out["abcdefgh"[f] + str(r + 1)] = np.array([arm.pan_xy[0] + fwd, arm.pan_xy[1] - lat])
    return out


def main():
    lg, st = K.long_arm(), K.stock()
    sq = squares(lg)
    names = list(sq)
    data = {}
    for kind, z in Z_GRASP.items():
        Q = []; Pl = []; Ps = []; err = []; tilt = []
        for n in names:
            tgt = np.array([sq[n][0], sq[n][1], z - K.ARM_RAISE])
            q, e, t = lg.solve(tgt)
            Q.append(q); Pl.append(lg.rel(q[:5])); Ps.append(st.rel(q[:5])); err.append(e * 1000); tilt.append(t)
        data[kind] = dict(Q=np.array(Q), Pl=np.array(Pl), Ps=np.array(Ps), err=np.array(err), tilt=np.array(tilt))
    res = dict(square_m=S, gap_m=GAP, squares=names)
    for kind, D in data.items():
        Pl, Ps, Q = D["Pl"], D["Ps"], D["Q"]
        # best similarity (scale s, translation t, no rotation: both arms point the same way) of leader TCP to follower TCP, in the horizontal plane + height
        A = np.hstack([Ps, np.ones((len(Ps), 1))])
        sol = np.linalg.lstsq(A[:, [0, 1, 3]], Pl[:, :2], rcond=None)[0]
        fit_xy = A[:, [0, 1, 3]] @ sol
        # scale-only through the pan axis (radial and lateral separately)
        rl = np.linalg.norm(Pl[:, :2], axis=1); rs = np.linalg.norm(Ps[:, :2], axis=1)
        scale_r = rl / rs
        zl_on_leader = Ps[:, 2]
        # mm of TCP per tick
        mm_tick_f = []; mm_tick_s = []
        for q in Q:
            for arm, acc in ((lg, mm_tick_f), (st, mm_tick_s)):
                J = arm.jac(q[:5])
                acc.append(np.linalg.norm(J[:, :4], axis=0) * K.TICK_RAD * 1000)       # pan, lift, elbow, wrist_flex  (mm per tick)
        mm_f, mm_s = np.array(mm_tick_f), np.array(mm_tick_s)
        res[kind] = dict(
            ik_pos_err_mm_max=float(D["err"].max()), tilt_deg_max=float(D["tilt"].max()),
            lift_deg_min=float(np.degrees(Q[:, 1].min())), lift_deg_max=float(np.degrees(Q[:, 1].max())),
            elbow_deg_range=[float(np.degrees(Q[:, 2].min())), float(np.degrees(Q[:, 2].max()))],
            wrist_deg_range=[float(np.degrees(Q[:, 3].min())), float(np.degrees(Q[:, 3].max()))],
            pan_deg_range=[float(np.degrees(Q[:, 0].min())), float(np.degrees(Q[:, 0].max()))],
            follower_radial_range_mm=[float(rl.min() * 1000), float(rl.max() * 1000)],
            leader_radial_range_mm=[float(rs.min() * 1000), float(rs.max() * 1000)],
            radial_scale_follower_over_leader=dict(mean=float(scale_r.mean()), min=float(scale_r.min()), max=float(scale_r.max())),
            similarity_fit_rms_mm_follower=float(np.sqrt(((fit_xy - Pl[:, :2]) ** 2).sum(1).mean()) * 1000),
            similarity_fit_max_mm_follower=float(np.sqrt(((fit_xy - Pl[:, :2]) ** 2).sum(1)).max() * 1000),
            similarity_scale_x=float(sol[0, 0]), similarity_scale_y=float(sol[1, 1]),
            leader_tcp_height_mm=dict(min=float(zl_on_leader.min() * 1000), max=float(zl_on_leader.max() * 1000)),
            follower_mm_per_tick=dict(pan=[float(mm_f[:, 0].min()), float(mm_f[:, 0].max())], lift=[float(mm_f[:, 1].min()), float(mm_f[:, 1].max())],
                                      elbow=[float(mm_f[:, 2].min()), float(mm_f[:, 2].max())], wrist=[float(mm_f[:, 3].min()), float(mm_f[:, 3].max())],
                                      worst_joint_max=float(mm_f.max())),
            stock_arm_mm_per_tick_worst=float(mm_s.max()),
        )
        # sensitivity: +-1 tick on all joints vs the worst-case +-0.5 deg backlash
        res[kind]["backlash_0p5deg_tcp_mm_follower_worst"] = float(mm_f.max() / K.TICK_RAD * np.radians(0.5))
    OUT.mkdir(parents=True, exist_ok=True)
    json.dump(res, open(OUT / "board_mapping.json", "w"), indent=1)
    np.savez_compressed(OUT / "board_mapping.npz", names=np.array(names), **{f"{k}_{n}": v for k, D in data.items() for n, v in D.items()})
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
