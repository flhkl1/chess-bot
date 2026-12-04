"""Self-collision / clearance check of the calibration pose plan (scripts/long_arm/calib_pose_plan.json) on Jack's long-arm layout, in the sim:
the planner's own clearance function (Motion.cl.min_dist, MIN_CLEAR = 0.6 mm) at every pose and along a straight joint-space path between consecutive poses
in plan order, on an empty board (setup-board) and on the starting position. Dry run only.
  python ik_chess/scripts/calib_pose_check.py [--plan scripts/long_arm/calib_pose_plan.json] [--out report.json]
A pair_touch pose puts the jaw end ON the board by design: its board contact is listed apart ("intended"), every other pair must clear MIN_CLEAR."""
import argparse
import json
import sys
from pathlib import Path

import chess
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ik_chess"))
sys.path.insert(0, str(ROOT / "src"))
from ik_chess.motion import MIN_CLEAR  # noqa: E402
from real.boardlayout import load_model  # noqa: E402
from real.config import Config  # noqa: E402
from real.session import DRY, Session  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--plan", default=str(ROOT / "scripts" / "long_arm" / "calib_pose_plan.json"))
ap.add_argument("--out", default=None)
ap.add_argument("--write-plan", default=None, help="write the plan back with every pair_touch lifted to a 3 mm planner clearance above the board")
a = ap.parse_args()
plan = json.loads(Path(a.plan).read_text())
cfg = Config.load(str(ROOT / "calib" / "ik_real_long.json"))
s = Session(cfg, load_model(cfg.board_model), DRY, out=lambda *x, **k: None)
tw, mo = s.twin, s.twin.mo
home = np.asarray(s.home, float)
poses = [(p["id"], p["kind"], np.r_[np.asarray(p["q_rad"][:5], float), home[5]]) for p in plan["looks"]]
order = []
for p in plan["looks"]:
    order.append(p["id"])
    if p["kind"] == "pair_look":
        order.append(p["id"].replace("_look", "_touch"))
byid = {i: (k, q) for i, k, q in poses}
if a.write_plan:      # the sim's jaw geometry reaches 10-13 mm below the FK tip point: stand the touch pose off until the planner's clearance to the board is 3 mm
    sys.path.insert(0, str(ROOT / "scripts" / "long_arm"))
    import plan_calib_poses as PL
    PP = PL.Planner(str(ROOT / "calib" / "ik_real_long.json"), [str(ROOT / "runs" / "20261203_231154")])
    tw._begin(home.copy(), chess.Board(None))
    for t in plan["touches"]:
        f, r = t["lattice_point"]
        for lift in np.arange(0.0, 0.0301, 0.001):
            q5, err = PP.touch_q(float(f), float(r), 0.0, lift_m=float(lift))
            d, _ = mo.cl.min_dist(np.r_[q5, home[5]], None, None, detail=True)
            if d >= 0.003 and err < 1.5:
                break
        t.update(q_rad=[round(float(v), 5) for v in q5], q_deg=[round(float(np.degrees(v)), 2) for v in q5], standoff_mm=round(float(lift) * 1000, 1),
                 sim_clear_mm=round(float(d) * 1000, 1), solve_err_mm=round(err, 2), feasible=bool(d >= 0.003 and err < 1.5),
                 note="stand-off pose: the sim's jaws reach 10-13 mm below the FK tip, so lower along the board normal with the runner's guarded touch-down and record joints at contact")
    Path(a.write_plan).write_text(json.dumps(plan, indent=1))
    print("touch stand-offs (mm):", [t["standoff_mm"] for t in plan["touches"]])
for p in plan["touches"]:
    byid[p["id"]] = ("pair_touch", np.r_[np.asarray(p["q_rad"][:5], float), home[5]])
order = [i for i in order if i in byid]


def clr(q):
    d, who = mo.cl.min_dist(np.asarray(q, float), None, None, detail=True)
    return float(d), str(who)


report = {"min_clear_m": MIN_CLEAR, "scenes": {}}
for scene, board in (("empty board", chess.Board(None)), ("start position", chess.Board())):
    tw._begin(home.copy(), board)
    poses_out, bad = {}, []
    for pid in order:
        kind, q = byid[pid]
        d, who = clr(q)
        poses_out[pid] = dict(kind=kind, min_clear_mm=round(d * 1000, 2), who=who)
        if d < MIN_CLEAR:
            bad.append(pid)
    paths, bad_paths = {}, []
    for pid0, pid1 in zip(["HOME"] + order[:-1], order):
        q0 = home if pid0 == "HOME" else byid[pid0][1]
        q1 = byid[pid1][1]
        worst, wwho = 1.0, ""
        for t in np.linspace(0, 1, 41):
            d, who = clr((1 - t) * q0 + t * q1)
            if d < worst:
                worst, wwho = d, who
        paths[f"{pid0}->{pid1}"] = dict(min_clear_mm=round(worst * 1000, 2), who=wwho)
        if worst < MIN_CLEAR:
            bad_paths.append(f"{pid0}->{pid1}")
    report["scenes"][scene] = dict(poses=poses_out, paths=paths, poses_below_min_clear=bad, paths_below_min_clear=bad_paths)
    print(f"[{scene}] {len(order)} poses, below MIN_CLEAR: {len(bad)}; {len(paths)} straight joint-space paths, below: {len(bad_paths)}")
    for pid in bad:
        print("   pose", pid, poses_out[pid])
    for pp in bad_paths[:20]:
        print("   path", pp, paths[pp])
    print("   smallest pose clearances:", sorted((v["min_clear_mm"], k, v["who"]) for k, v in poses_out.items())[:5])
if a.out:
    Path(a.out).write_text(json.dumps(report, indent=1))
