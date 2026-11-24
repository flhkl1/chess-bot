"""Play one game with the IK player (pinned ik_chess checkout) and inject logged recovery perturbations from OUTSIDE the planner.

Wraps `ik_chess.motion.Skills` (monkeypatches only, no edit of the IK code) then runs `scripts/play_game.py` unchanged. On a random
~20% of plies (seeded by --perturb-seed and the ply number) one perturbation is applied once, on the first attempt:
  offset      the grasp target is shifted by 2-6 mm in a random direction (the planner's own grasp verify / retry / re-centre logic
              has to cope; with --boardscan the board scan re-centres what it finds off-centre)
  late_close  the gripper waits 0.4-1.0 s at the grasp pose before closing
  nudge       after the placement the piece is shoved 3-6 mm in a random direction (the post-place check can re-centre it)
Every perturbation is logged to <out_prefix>_perturb.json: {ply: {type, params, applied}}; the exporter labels those episodes "recovery".

  PYTHONPATH=<pin>/ik_chess python gen_games.py --perturb-frac 0.2 --perturb-seed 1 -- --pgn g000.pgn --out-prefix out/g000 ...
(everything after `--` goes to play_game.py)
"""
import argparse
import atexit
import json
import runpy
import sys
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--perturb-frac", type=float, default=0.2)
ap.add_argument("--perturb-seed", type=int, default=0)
ap.add_argument("--pin", type=Path, required=True, help="the pinned checkout dir (contains ik_chess/ and src/)")
a, rest = ap.parse_known_args()
rest = [x for x in rest if x != "--"]
sys.path.insert(0, str(a.pin / "ik_chess"))

from ik_chess import motion  # noqa: E402

LOG, DONE = {}, set()
out_prefix = rest[rest.index("--out-prefix") + 1]


def plan_for(ply: int):
    """The perturbation (or None) for a ply: pure function of (seed, ply)."""
    rng = np.random.default_rng([a.perturb_seed, ply])
    if rng.random() >= a.perturb_frac:
        return None
    kind = ["offset", "late_close", "nudge"][int(rng.integers(3))]
    ang = float(rng.uniform(0, 2 * np.pi))
    if kind == "offset":
        mm = float(rng.uniform(2, 6))
    elif kind == "nudge":
        mm = float(rng.uniform(3, 6))
    else:
        mm = 0.0
    return dict(type=kind, mm=round(mm, 2), angle_rad=round(ang, 3), delay_s=round(float(rng.uniform(0.4, 1.0)), 2) if kind == "late_close" else 0.0)


def _ply(self):
    tr = getattr(self, "trace", None)
    return int(getattr(tr, "ply", 0))


def _take(self, kind):
    """The pending perturbation of this ply if it is of `kind` and not applied yet (first attempt only)."""
    ply = _ply(self)
    p = plan_for(ply)
    if p is None or p["type"] != kind or (ply, kind) in DONE:
        return None
    DONE.add((ply, kind))
    LOG[str(ply)] = dict(p, applied=True)
    return p


_pick, _close, _place = motion.Skills.pick, motion.Skills._close, motion.Skills.place


def pick(self, name, c_xy, *args, **kw):
    p = _take(self, "offset")
    if p:
        d = p["mm"] / 1000.0 * np.array([np.cos(p["angle_rad"]), np.sin(p["angle_rad"])])
        c_xy = np.asarray(c_xy, float)[:2] + d
    return _pick(self, name, c_xy, *args, **kw)


def close(self, g_open, *args, **kw):
    p = _take(self, "late_close")
    if p:
        self.flush()
        for _ in range(int(p["delay_s"] / self.srv.dt)):
            self.srv.tick(self.srv.q_cmd.copy())
    return _close(self, g_open, *args, **kw)


def place(self, *args, **kw):
    out = _place(self, *args, **kw)
    p = _take(self, "nudge")
    if p and getattr(self, "held", None) is None:
        import mujoco
        name = getattr(self, "focus", None)
        w = self.w
        if name in w.qadr:
            d = p["mm"] / 1000.0 * np.array([np.cos(p["angle_rad"]), np.sin(p["angle_rad"])])
            w.d.qpos[w.qadr[name]:w.qadr[name] + 2] += d
            mujoco.mj_forward(w.m, w.d)
    return out


motion.Skills.pick, motion.Skills._close, motion.Skills.place = pick, close, place
def wrist_mount():
    """Wrist camera mount of this run: the pose name the pinned ik_chess used (its wristcam.MOUNT) and the IK_WRIST_HW switch (real-hardware hex-nut mount)."""
    import os
    wc = sys.modules.get("ik_chess.wristcam")
    return dict(pose=getattr(wc, "MOUNT", None), ik_wrist_hw=os.environ.get("IK_WRIST_HW", "0"))


PIN_COMMIT = (a.pin / "PIN_COMMIT.txt").read_text().strip() if (a.pin / "PIN_COMMIT.txt").exists() else None
atexit.register(lambda: json.dump(dict(frac=a.perturb_frac, seed=a.perturb_seed, plies=LOG, pin_commit=PIN_COMMIT, jaw_mu=float(__import__("os").environ.get("IK_JAW_MU", "2.2")), noslip_iterations=int(__import__("os").environ.get("IK_NOSLIP", "0")), wrist_mount=wrist_mount()), open(out_prefix + "_perturb.json", "w"), indent=1))
sys.argv = [str(a.pin / "ik_chess" / "scripts" / "play_game.py")] + rest
sys.path.insert(0, str(a.pin / "ik_chess" / "scripts"))
runpy.run_path(sys.argv[0], run_name="__main__")
