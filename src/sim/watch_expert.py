"""Watch Kripner's scripted IK expert move the king in his MuJoCo twin of the real setup.

Opens the interactive MuJoCo viewer and plays a chain of king moves in real time (each move's target is
the next move's source), grading every move with his ground-truth checker (chess/sim/truth.py).

macOS needs MuJoCo's own launcher for an interactive window:
  cd ~/Desktop/chess && .venv-sim/bin/mjpython src/sim/watch_expert.py --moves 6
Viewer: drag to rotate, right-drag to pan, scroll to zoom, double-click a body to track it, Space pauses.
"""

import argparse
import os
import sys
import time

import numpy as np

REPO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "third_party", "vla-chess")
sys.path.insert(0, os.path.abspath(REPO))
os.chdir(os.path.abspath(REPO))

import mujoco
import mujoco.viewer
from arm import mapping as J
from chess import task as T
from chess.real import phases
from chess.sim import expert as X
from chess.sim import scene, truth

FILES = "abcdefgh"


def random_chain(rng, n, start="e4"):
    sq = [start]
    while len(sq) < n + 1:
        s = f"{FILES[rng.integers(8)]}{rng.integers(1, 9)}"
        if s != sq[-1]:
            sq.append(s)
    return list(zip(sq[:-1], sq[1:], strict=True))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--moves", type=int, default=6)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed (1 = real time)")
    ap.add_argument(
        "--style",
        default="expert",
        choices=list(X.STYLES),
        help="expert = deterministic; reach = the randomized human-like expert",
    )
    a = ap.parse_args()

    model, meta = scene.build()
    d = mujoco.MjData(model)
    d.qpos[:] = meta["qpos_ready"]
    planner = phases.Planner(scene.BOARD_POSE_JSON, pose_ok=X.self_clearance(model, meta))
    substeps = max(1, int(round((1.0 / X.TICK_HZ) / model.opt.timestep)))
    k, arm_c = meta["king_qposadr"], meta["arm_ctrladr"]
    rng = np.random.default_rng(a.seed)
    moves = random_chain(rng, a.moves)

    # king on the first source square, arm at READY
    src0 = T.cell_from_name(moves[0][0])
    x, y = scene.cell_world(src0, meta["board_pose"])
    d.qpos[k : k + 7] = [x, y, T.BOARD_TOP + 0.001, 1, 0, 0, 0]
    for i, adr in zip(arm_c, meta["arm_qposadr"], strict=True):
        d.ctrl[i] = d.qpos[adr]
    mujoco.mj_forward(model, d)

    results = []
    with mujoco.viewer.launch_passive(model, d) as v:
        v.cam.lookat[:] = [0.0, 0.22, 0.05]
        v.cam.distance = 0.75
        v.cam.azimuth = 90
        v.cam.elevation = -40
        time.sleep(1.0)
        for n, (s, t) in enumerate(moves, 1):
            if not v.is_running():
                break
            src, tgt = T.cell_from_name(s), T.cell_from_name(t)
            print(f"move {n}/{len(moves)}: king {s} -> {t}", flush=True)
            style = X.make_style(a.style, np.random.default_rng([a.seed, n]))
            drv = X.ExpertDriver(
                planner,
                src,
                tgt,
                0.0,
                0.0,
                meta,
                "king",
                piece_xy=lambda: (float(d.qpos[k]), float(d.qpos[k + 1])),
                style=style,
                home_tail=True,
            )
            trace, end = [], "done"
            try:
                for _ in range(int(40 * X.TICK_HZ)):
                    t0 = time.time()
                    wire = drv.next_wire(d.qpos)
                    if wire is None:
                        break
                    d.ctrl[arm_c] = J.wire_to_qpos(wire)
                    for _ in range(substeps):
                        mujoco.mj_step(model, d)
                    trace.append(d.qpos.copy())
                    v.sync()
                    if not v.is_running():
                        break
                    time.sleep(max(0.0, 1.0 / (X.TICK_HZ * a.speed) - (time.time() - t0)))
            except RuntimeError as e:
                end = "error"
                print(f"  planner: {e}")
            res = truth.outcome(
                truth.Signals(np.asarray(trace or [d.qpos.copy()]), meta, "king"), src, tgt, end
            )
            results.append(truth.label(res))
            print(f"  result: {truth.label(res)}", flush=True)
        print(f"\n{sum(r == 'success' for r in results)}/{len(results)} moves graded success: {results}")
        print("Close the viewer window to exit.")
        while v.is_running():
            time.sleep(0.1)


if __name__ == "__main__":
    main()
