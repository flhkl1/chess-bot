"""TAG-ONLY PROBE (#559): per-tick trace of the e7e5 pawn from the grasp to the failure/release on main's code with the wooden set. Never merged."""
import os
os.environ.setdefault("MUJOCO_GL", "osmesa")
from pathlib import Path

import chess
import numpy as np

from real.boardlayout import load_model
from real.config import Config
from real.session import DRY, Session
ROOT = Path(__file__).resolve().parents[3]
RIG = dict(arm="long", stall_guard_mm=40.0, pace_mm=0.0, cross_track_mm=0.0, joint_speed_dps=(60.0, 50.0, 50.0, 60.0, 50.0), max_speed_rad_s=1.6,
           home_q_deg=(60.0, -4.0, 72.0, -90.0, 0.0, 17.0), grip_squeeze_deg=2.0,
           workspace_xy_m=(-0.4, 0.4, -0.03, 0.7), workspace_z_m=(0.002, 0.45), shoulder_lift_max_deg=75.0, joint_margin_deg=0.5, planner_margin_deg=2.5)
SETUP = {"piece_profiles": str(ROOT / "calib" / "piece_profiles_long.json"), "grasp_min_above_com_mm": 5.0, "grasp_h_pref": {"queen": 0.6, "pawn": 0.7}, "jaw_mu": 0.8, "hinge_gap": 0.0, "arm_raise": 0.0, "jaw_shift": 0.0045}

HERE = Path(__file__).parent


def test_trace():
    bm = os.environ.get("TRACE_BOARD", "board_model_rig42_ruler.json")
    tw = Session(Config(**RIG, setup=dict(SETUP)), load_model(str(HERE / "data" / "probe_ruler.json")), DRY, out=lambda *a, **k: None).twin
    lh = tw.plan_leave_home(np.array(tw.w.home_q[0], float), chess.Board(None))
    w, mo = tw.w, tw.mo
    rows = []

    def hook(srv):
        h = mo.held
        name = h or next((n for n in w.names if w.where.get(n) == ("sq", "e7")), None)
        if name is None:
            return
        zb = w.L.board_top
        p = w.pos(name)
        tcp = np.asarray(tw.tcp_of(srv.q()[:5]), float)
        rows.append((round(srv.t, 2), mo._kind, bool(h), round(float(srv.q()[5]), 3), round(float(srv.q_cmd[5]), 3), round(float(w.tilt_deg(name)), 1), round(1000 * float(p[2] - zb), 1),
                     round(1000 * float(np.linalg.norm(p[:2] - tcp[:2])), 1), round(1000 * float(tcp[2] - zb), 1), sorted(mo._robot_touches(name)) if h else []))
    tw.mo.srv.hooks.append(hook)
    p = tw.plan_move(chess.Board("8/4p3/8/8/8/8/8/8 b - - 0 1"), chess.Move.from_uci("e7e5"), np.asarray(lh.traj[-1], float), None)
    tw.mo.srv.hooks.remove(hook)
    print(f"TRACE result ok={p.ok} why={p.why!r} timeline={p.result.timeline if p.result else None}")
    print("TRACE grasp_report pawn", tw.grasp_report.get("pawn"))
    print("TRACE grasp_log", [dict(x) for x in mo.grasp_log[-1:]])
    print("TRACE place_log", [dict(x) for x in mo.place_log[-1:]])
    print("TRACE columns: t kind held jaw_meas jaw_cmd tilt_deg pawn_z_mm pawn_xy_off_tcp_mm tcp_z_mm touches")
    first = next((i for i, r in enumerate(rows) if r[2]), 0)
    for i, r in enumerate(rows[first:]):
        if i % 4 == 0 or r[5] > 3.0:
            print("TRACE", r)
