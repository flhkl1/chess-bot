#!/usr/bin/env python3
"""Step 2: closed physical replay. The operator's leader angles (operator_<case>.npz) go through the LeRobot teleop chain (common.teleop_map: stock-leader encoder
ticks, calibrated degrees, follower goal ticks, soft limit) and are sent as joint targets to the LONG follower in the full sim (pieces, board, clock).
No re-planning: the follower only gets the angles. Output results/leader_stock/replay_<case>_<variant>.{npz,json}.

  IK_CHESS_ROOT=... MUJOCO_GL=osmesa python replay_leader.py e7e5 h8h5 [--variants nominal,mid17,lift_truncated]
variants (follower calibration mismatch, ticks of 0.088 deg, vs the leader):
  identity       no quantisation, no calibration chain (sanity: must reproduce the planner exactly)
  nominal        identical recorded ranges: only the 12-bit quantisation of the leader and the int() truncation of LeRobot
  midN           follower's range midpoints off by +N ticks (0.088 deg each) on every joint: a hand-calibration mismatch (mid17 = 1.5 deg)
  post60_naive / post60_teleop_long   mocked bus (mock_bus.py), follower lift recorded to the -60 deg post: stock chain vs through teleop_long.py
  lift_truncated the naive calibration of the long follower: shoulder_lift range recorded only from the spring-post stop (-57 deg), so mid_F moves by 261 ticks
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import common  # noqa: E402
common.import_ik()
import chess  # noqa: E402
import mujoco  # noqa: E402
import plan_operator as PO  # noqa: E402
from ik_chess.motion import Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402

LIFT_STOP_TICKS = 2048 + common.LIFT_SOFT_LIMIT_RAD * common.TICK_PER_RAD     # raw tick of the -57 deg stop
VARIANTS = {
    "identity": None,
    "nominal": np.zeros(6),
    "lift_truncated": np.array([0, 0.5 * (LIFT_STOP_TICKS - common.CAL_STOCK["shoulder_lift"][0]), 0, 0, 0, 0]),
}


def _post60(qop, fixed):
    """Mocked-bus chain (mock_bus.py) with the follower calibrated the way LeRobot would on the long arm (shoulder_lift swept only to the spring post at -60 deg):
    fixed=False: leader.get_action() -> follower.send_action() as stock lerobot-teleoperate; fixed=True: through teleop_long.LongFollowerMap."""
    import mock_bus as B
    import teleop_long as T
    lead, fol = B.stock_calibration(), B.long_follower_calibration(-60.0)
    ld, fo = B.MockLeader(lead), B.MockFollower(fol)
    mp = T.LongFollowerMap(lead, fol)
    mid_rad = common.JOINT_MID_RAD[:5]
    out = np.array(qop, float)
    for i, q in enumerate(qop):
        for j, v in zip(B.ARM, B.physical_deg_from_model_rad(q[:5])):
            ld.physical[j] = v
        act = ld.get_action()
        if fixed:
            act, _ = mp.map(act)
        fo.send_action(act)
        out[i, :5] = np.radians([fo.physical[j] for j in B.ARM]) + mid_rad
    return out


def follower_targets(qop, variant):
    if variant == "identity":
        return qop.copy(), None
    if variant in ("post60_naive", "post60_teleop_long"):
        return _post60(qop, variant == "post60_teleop_long"), None
    shift = np.full(6, float(variant[3:])) if variant.startswith("mid") else VARIANTS[variant]
    if variant.startswith("mid"):
        shift[5] = 0.0         # the gripper uses LeRobot's RANGE_0_100 (a different normalisation), so a midpoint error does not apply to it
    qf, raw, deg, goal = common.teleop_map(qop, shift)
    return qf, raw


def replay(case, variant, save_frames=False):
    d = np.load(common.REPO / "results" / "leader_stock" / f"operator_{case}.npz")
    qop, fen, uci = d["q_cmd"], str(d["fen"]), str(d["uci"])
    b, L, w = PO.make_world(fen, int(d["seed"]))
    mo = Skills(w, 0)
    pl = Player(w, mo, "oracle")
    pl.reset(b)
    pos0 = {n: w.pos(n)[:2].copy() for n in pl.sq2name.values()}
    qf, _ = follower_targets(qop, variant)
    w.srv.set_pose(qf[0])
    ach, ctrl = [], []
    frames = []
    bt = {"w": 0.0, "b": 0.0}

    def hook(s):
        ach.append(s.q())
        for k in "wb":
            bt[k] = max(bt[k], w.button_depth(k))
        if save_frames and len(ach) % 2 == 0:
            frames.append(w.d.qpos.astype(np.float32).copy())
    w.srv.hooks.append(hook)
    for q in qf[1:]:
        w.srv.tick(q)
    for _ in range(40):
        w.srv.tick(qf[-1])
    # outcome: the moved piece on the destination square, nothing else displaced
    board = chess.Board(fen)
    mv = chess.Move.from_uci(uci)
    moved = pl.sq2name[uci[:2]]
    cen = L.square_xy(uci[2:4])
    err = float(np.linalg.norm(w.pos(moved)[:2] - cen) * 1000)
    upright = float(w.tilt_deg(moved))
    from_src_mm = float(np.linalg.norm(w.pos(moved)[:2] - pos0[moved]) * 1000)      # ~0: the piece never left its square (missed grasp)
    ts = w.truth_squares()
    others = [n for n in pl.sq2name.values() if n != moved]
    displaced = [n for n in others if np.linalg.norm(w.pos(n)[:2] - pos0[n]) > 0.002]
    after = chess.Board(fen); after.push(mv)
    res = dict(case=case, variant=variant, err_mm=err, moved_from_source_mm=from_src_mm, tilt_deg=upright, displaced=displaced, on_square=err < 0.4 * 57,
               clock_btn_mm=bt, ticks=len(ach), n_squares_after=len(ts), expected_squares=len(after.piece_map()))
    out = common.REPO / "results" / "leader_stock"
    json.dump(res, open(out / f"replay_{case}_{variant}.json", "w"), indent=1, default=float)
    np.savez_compressed(out / f"replay_{case}_{variant}.npz", q_leader=qop, q_follower_cmd=qf, q_follower=np.array(ach), dt=float(d["dt"]),
                        **({"frames": np.array(frames)} if save_frames else {}))
    print(json.dumps(res, default=float), flush=True)
    return res


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    vs = next((a.split("=")[1].split(",") for a in sys.argv[1:] if a.startswith("--variants=")), list(VARIANTS) + ["mid17"] + [f"mid{k}" for k in (2, 4, 6, 8, 12)])
    for c in args:
        for v in vs:
            replay(c, v, save_frames=("--frames" in sys.argv and v == "nominal"))
