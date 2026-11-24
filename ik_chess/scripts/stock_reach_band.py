"""Radial reach band of the team's STOCK SO-101 (nov21 rig) per base height and piece type: for which distances r from the pan axis (and pan angles) can the TCP stand at the grasp height AND at the
lowest descent start (grasp height + 35 mm) with the jaws vertical within 15 degrees, with the wrist at least `wrist_stop_margin_deg` from its measured stop (the Twin narrows the planner's joint limits).
    python stock_reach_band.py OUT.json [--raise-mm 5.5,15,25,35,43.1,55,65] [--r-step 5]
Point IK only (grasp height and 35 mm above it, 6 headings x 5 tilts): the screening stage of stock_placement.py; the full planner check (clearances, descent column, start position) is stage B.
Run from the repo root with PYTHONPATH=: MUJOCO_GL=osmesa python ik_chess/scripts/stock_reach_band.py ... (issue #142)."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "src" / "robot"))
from real.config import Config  # noqa: E402
from real.driver import Units  # noqa: E402
from real.twin import Twin  # noqa: E402
from real.boardlayout import load_model  # noqa: E402
from ik_chess.motion import YAWS  # noqa: E402


def make_twin(raise_m, bm=None):
    cfg = Config.load(ROOT / "calib" / "ik_real.json")
    cfg.setup = dict(cfg.setup)
    cfg.setup["piece_profiles"] = str(ROOT / "calib" / "piece_profiles.json")
    cfg.setup["arm_raise"] = float(raise_m)
    cfg.board_model = str(ROOT / "calib" / "board_model.json")
    u = Units.from_config(cfg)
    return Twin(cfg, bm if bm is not None else load_model(cfg.board_model), hw_limits=u.joint_limits_rad()), cfg


def feasible_point(tw, r, phi_deg, name, tilts=(0.0, 15.0, -15.0, 8.0, -8.0), yaws=None):
    """Point IK at the grasp height and at the descent start for a piece of type `name` centred at distance r (m) from the pan axis, azimuth phi from the arm's forward axis. -> (ok, tilt)."""
    mo, kin, L = tw.mo, tw.kin, tw.L
    typ, gh, rg, hh = mo.spec(name)
    zb = L.board_top
    pan = np.asarray(kin.pan_xy, float)
    ph = np.deg2rad(phi_deg)
    fwd = np.array([-np.sin(np.deg2rad(L.robots[0][2])), np.cos(np.deg2rad(L.robots[0][2]))])
    side = np.array([fwd[1], -fwd[0]])
    c = pan + r * (np.cos(ph) * fwd + np.sin(ph) * side)
    seed = mo.ready_pose()[:5]
    for tilt in tilts:
        for yaw in (YAWS[::6] if yaws is None else yaws):
            tcp = mo.tcp_from_center(c, rg, yaw)
            okk = True
            q = seed
            for z in (zb + gh + 0.035, zb + gh):          # the planner lowers the descent start until a column fits (down to 35 mm above the grasp height): that is the real requirement
                q5, e, te, he = kin.solve([tcp[0], tcp[1], z], yaw, tilt, q, iters=60)
                if not (e < 6e-4 and te < 2.0 and abs(he) < 0.07):
                    okk = False
                    break
                q = q5
            if okk:
                return True, tilt, float(np.degrees(q5[3]))
    return False, None, None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--raise-mm", default="-20,0,5.5,15,25,35,43.1,55,65")
    ap.add_argument("--r-step", type=float, default=5.0)
    ap.add_argument("--phis", default="-60,-30,0,30,60", help="azimuths (deg) to scan")
    ap.add_argument("--r-min", type=float, default=50.0)
    ap.add_argument("--r-max", type=float, default=430.0)
    a = ap.parse_args()
    res = {}
    for rm in [float(x) for x in a.raise_mm.split(",")]:
        tw, cfg = make_twin(rm * 1e-3)
        types = {"K": "b_K_0", "Q": "b_Q_0", "R": "b_R_0", "B": "b_B_0", "N": "b_N_0", "P": "b_P_0"}
        row = {"board_top_mm": tw.L.board_top * 1000, "pan_xy_mm": [float(v) * 1000 for v in tw.kin.pan_xy], "bands": {}}
        for t, nm in types.items():
            row["bands"][t] = {}
            for phi in [int(x) for x in a.phis.split(',')]:
                ok = []
                for r in np.arange(a.r_min, a.r_max + 1e-9, a.r_step):
                    f, tilt, wr = feasible_point(tw, r * 1e-3, phi, nm)
                    ok.append((float(r), bool(f), tilt, wr))
                row["bands"][t][str(phi)] = ok
                good = [x[0] for x in ok if x[1]]
                print(f"raise {rm:5.1f} mm  {t}  phi {phi:+3d}: reachable r = {min(good) if good else None} .. {max(good) if good else None} mm", flush=True)
        res[str(rm)] = row
        del tw
        import gc
        gc.collect()
    Path(a.out).write_text(json.dumps(res))


if __name__ == "__main__":
    main()
