"""#450 (percep): where does the planner's per-piece logic break when the perception error is SHARED by a group of pieces?

For every piece the arm can reach in the start position, put the open gripper at the grasp pose around the piece's TRUE centre (what the wrist look delivers for the piece being
grasped) and compare two clearances to the neighbours:
  believed  what the planner computes from w.perceived (neighbours as believed, with k x sigma margins, exactly motion.Clearance.min_dist)
  true      the physics' poses (oracle)
The planner accepts a path when believed >= MIN_CLEAR; the path really touches when true < MIN_CLEAR. Reported per belief model:
  missed   accepted although it touches (the dangerous case)       rejected  refused although it is free (an unnecessary re-plan)
Belief models: independent noise (today's NoiseScan: sigma 1.8 mm, knights 4.0), the same size but SHARED (common shift of every piece), a literal (-2.5, +8.7) mm shift (Jack's rig, #439),
camera-driven shifts (boardscan.GroupShiftScan: pose error of the overhead + diagonal cameras), each with and without CARRY (after the wrist look measures the grasped piece's offset, the
same correction is applied to the believed positions of its neighbours, with 1 mm of look noise): the repair the real runner uses (PR #447).
  python group_shift_study.py --out DIR [--seeds 8]"""
import argparse
import json
import os
import sys
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "osmesa")
import chess
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ik_chess.boardscan import CAM_ERROR, GroupShiftScan, NoiseScan  # noqa: E402
from ik_chess.geometry import layout_for  # noqa: E402
from ik_chess.motion import MIN_CLEAR, Clearance, Skills  # noqa: E402
from ik_chess.player import Player  # noqa: E402
from ik_chess.world import SimWorld  # noqa: E402


def beliefs(w, scan, rng, carry, target, look_sigma_mm=1.0):
    """w.perceived as Percept('scan') builds it; the grasped piece's belief is then the wrist look (true + look noise); with `carry` every other believed position is moved by the
    correction the look implies (look estimate minus the scan's belief of that piece)."""
    est = scan.scan(None)
    per = {}
    for sq, e in est.items():
        if sq.startswith("_"):
            continue
        c = w.L.square_xy(sq)
        per[e["name"]] = [float(c[0] + e["dx_mm"] / 1000.0), float(c[1] + e["dy_mm"] / 1000.0), float(e["sigma_mm"]) / 1000.0]
    look = w.pos(target)[:2] + rng.normal(0, look_sigma_mm / 1000.0, 2)
    delta = look - np.array(per[target][:2])
    for n in per:
        if carry and n != target:
            per[n][0] += delta[0]
            per[n][1] += delta[1]
    per[target] = [float(look[0]), float(look[1]), 0.0]
    return {k: tuple(v) for k, v in per.items()}, delta


def run(out, n_seeds, board=0.057):
    L = layout_for(board, "long", border=0.025, piece_set="fide_c02")
    rows, shifts = [], {}
    for seed in range(n_seeds):
        w = SimWorld(L, seed=seed, arm="long", offset_frac=0.10)
        w.reset_arms()
        mo = Skills(w, 0, log=None)
        pl = Player(w, [mo], "wrist")
        pl.reset(chess.Board())
        clr = Clearance(w, 0)
        targets = []
        for n in sorted(x for x in w.names if w.where[x][0] == "sq"):
            p = w.pos(n)
            q, pe, te, ye = w.kin.solve(np.array([p[0], p[1], L.board_top + 0.04]), 0.0, 0.0, mo.ready_pose()[:5])
            if pe < 2e-3:
                targets.append((n, np.append(q, 0.3)))
        models = {"independent (today)": lambda s: NoiseScan(w, seed=s),
                  "common shift (-2.5,+8.7) mm": lambda s: GroupShiftScan(w, seed=s, shift_mm=(-2.5, 8.7), scale_mm=0.0001, knight_mm=0.0001),
                  "common shift 9 mm, random direction": None}
        for cam in ("tiles", "fixed_good", "fixed_typical", "observed"):
            models[f"camera pose error: {cam}"] = (lambda c: (lambda s: GroupShiftScan(w, seed=s, cam=c)))(cam)
        for mname, mk in models.items():
            for carry in (False, True):
                rng = np.random.default_rng([seed, 7])
                for n, q in targets:
                    if mname.startswith("common shift 9"):
                        a = rng.uniform(0, 2 * np.pi)
                        scan = GroupShiftScan(w, seed=seed, shift_mm=(9 * np.cos(a), 9 * np.sin(a)), scale_mm=0.0001, knight_mm=0.0001)
                    else:
                        scan = mk(seed)
                    try:
                        w.perceived, delta = beliefs(w, scan, rng, carry, n)
                        w.perceived_k = 2.0
                        d_bel = clr.min_dist(q, ignore=(n,), statics=False)
                        w.perceived = None
                        d_true = clr.min_dist(q, ignore=(n,), statics=False, inflate=False)
                    finally:
                        w.perceived = None
                    if mname.startswith("camera") and not carry and n == targets[0][0]:
                        shifts.setdefault(mname, []).append([float(np.hypot(*v)) for v in scan.last_shift_mm.values()])
                    rows.append(dict(model=mname, carry=carry, seed=seed, piece=n, d_bel=float(d_bel), d_true=float(d_true),
                                     delta_mm=float(np.hypot(*delta) * 1000)))
    Path(out).mkdir(parents=True, exist_ok=True)
    json.dump(rows, open(Path(out) / "rows.json", "w"))
    json.dump({k: float(np.median(np.concatenate(v))) for k, v in shifts.items()}, open(Path(out) / "median_shift_mm.json", "w"))
    return rows, shifts


def table(rows):
    L = ["| belief model | carry to neighbours | picks | missed (accepted, touches) | rejected (free) | median believed - true (mm) | p5 |", "|---|---|---|---|---|---|---|"]
    for m in dict.fromkeys(r["model"] for r in rows):
        for carry in (False, True):
            rs = [r for r in rows if r["model"] == m and r["carry"] == carry]
            db = np.array([r["d_bel"] for r in rs])
            dt = np.array([r["d_true"] for r in rs])
            ok = db >= MIN_CLEAR
            miss = ok & (dt < MIN_CLEAR)
            rej = ~ok & (dt >= MIN_CLEAR)
            L.append(f"| {m} | {'yes' if carry else 'no'} | {len(rs)} | {miss.sum()} ({100 * miss.mean():.1f}%) | {rej.sum()} ({100 * rej.mean():.1f}%) | "
                     f"{np.median((db - dt) * 1000):.1f} | {np.percentile((db - dt) * 1000, 5):.1f} |")
    return "\n".join(L)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--seeds", type=int, default=8)
    a = ap.parse_args()
    rows, shifts = run(a.out, a.seeds)
    t = table(rows)
    (Path(a.out) / "table.md").write_text(t + "\n\nmedian shift of a piece (mm) per camera preset: " + json.dumps({k: round(float(np.median(np.concatenate(v))), 2) for k, v in shifts.items()}) + "\n")
    print(t)
    print({k: round(float(np.median(np.concatenate(v))), 2) for k, v in shifts.items()})
