#!/usr/bin/env python3
"""Skill dataset for the hybrid move (chess.sim.hybrid): the scripted hybrid expert plays a seeded
move chain with perception error at the IK hand-offs, and only its pick (B) and place (D)
segments are written, each as its own episode, wrist camera only. Task text: "pick up the king" /
"place the king". Grades go to meta/outcomes.json (bad = the skill failed; the trainer drops those),
the hand-off of every episode to meta/skills.jsonl.

  python -m chess.sim.collect_skills skills_ext --n 500 --seed 7000 --noise-mm 15
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import numpy as np

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")

from arm import mapping as J
from chess import task as T
from chess.real import outcomes
from chess.real.eval_schedule import generate
from chess.sim import hybrid as H
from chess.sim import scene, truth
from chess.sim.expert import TICK_HZ
from chess.sim.record import dataset_root, git_sha
import model as M

EPISODE_CAP_S = 120.0
_W = {}


def _init_worker(cam_w, cam_h):
    import mujoco
    from chess.real import phases
    from chess.sim import expert as X
    model, meta = scene.build(cam_w=cam_w, cam_h=cam_h)
    _W.update(model=model, meta=meta, mujoco=mujoco, renderer=mujoco.Renderer(model, height=cam_h, width=cam_w),
              planner=phases.Planner(scene.BOARD_POSE_JSON, pose_ok=X.self_clearance(model, meta)),
              substeps=max(1, int(round((1.0 / TICK_HZ) / model.opt.timestep))))


def _run_episode(args):
    tr, piece, seed, noise_mm = args
    mujoco, model, meta = _W["mujoco"], _W["model"], _W["meta"]
    d = mujoco.MjData(model)
    d.qpos[:] = meta["qpos_ready"]
    k = meta["king_qposadr"]
    src, tgt = T.cell_from_name(tr["source"]), T.cell_from_name(tr["target"])
    x, y = scene.cell_world(src, meta["board_pose"], tr["dx_mm"] / 1000.0, tr["dy_mm"] / 1000.0)
    d.qpos[k:k + 7] = [x, y, T.BOARD_TOP + 0.001, 1, 0, 0, 0]
    mujoco.mj_forward(model, d)
    d.ctrl[meta["arm_ctrladr"]] = d.qpos[meta["arm_qposadr"]]
    qs, acts, ph, end = [], [], [], "done"
    drv = None
    try:
        drv = H.HybridDriver(_W["planner"], src, tgt, tr["dx_mm"], tr["dy_mm"], meta, piece,
                             rng=np.random.default_rng([int(seed), int(tr["i"])]), noise_mm=noise_mm)
        for _ in range(int(EPISODE_CAP_S * TICK_HZ)):
            wire = drv.next_wire(d.qpos)
            if wire is None:
                break
            d.ctrl[meta["arm_ctrladr"]] = J.wire_to_qpos(wire)
            for _ in range(_W["substeps"]):
                mujoco.mj_step(model, d)
            qs.append(np.asarray(d.qpos, np.float32).copy())
            acts.append(np.asarray(wire, np.float32).copy())
            ph.append(drv.phase)
        else:
            end = "timeout"
    except RuntimeError as e:
        end = "error"
        print(f"episode {tr['i']} {tr['source']}->{tr['target']}: {e}", flush=True)
    hand = {} if drv is None else {k2: v for k2, v in drv.hand.items() if k2.startswith("noise")}
    ph = np.array(ph)
    imgs = {}
    for p in ("B", "D"):
        idx = np.flatnonzero(ph == p)
        out = []
        for t in idx:
            d.qpos[:] = qs[t]
            mujoco.mj_forward(model, d)
            _W["renderer"].update_scene(d, camera=scene.WRIST_CAM)
            out.append(_W["renderer"].render().copy())
        imgs[p] = np.stack(out) if out else None
    return {"imgs": imgs, "i": tr["i"], "source": tr["source"], "target": tr["target"], "dx_mm": tr["dx_mm"],
            "dy_mm": tr["dy_mm"], "end": end, "hand": hand,
            "qpos": np.stack(qs) if qs else np.zeros((0, model.nq), np.float32),
            "act": np.stack(acts) if acts else np.zeros((0, 6), np.float32), "phase": ph}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name")
    ap.add_argument("--n", type=int, default=500, help="moves (each gives a pick and a place episode)")
    ap.add_argument("--seed", type=int, default=7000, help="NOT 0 (the evaluation schedules' seed)")
    ap.add_argument("--noise-mm", type=float, default=15.0, help="hand-off aim error radius")
    ap.add_argument("--start", default="e4")
    ap.add_argument("--cam-w", type=int, default=384)
    ap.add_argument("--cam-h", type=int, default=216)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--root", default=None)
    a = ap.parse_args()

    import mujoco
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    repo, root = dataset_root(a.name, a.root)
    if (root / "meta" / "info.json").exists():
        raise SystemExit(f"dataset already exists at {root}")
    sched = generate("hard", a.n, a.seed, a.start, scene.BOARD_POSE_JSON)
    trials = sched["trials"][: a.n]
    piece = "king"
    fps = int(round(TICK_HZ))
    model, meta = scene.build(cam_w=a.cam_w, cam_h=a.cam_h)
    names = list(M.MOTOR_NAMES)
    features = {
        "observation.state": {"dtype": "float32", "shape": [6], "names": names},
        "action": {"dtype": "float32", "shape": [6], "names": names},
        "observation.images.wrist": {"dtype": "video", "shape": [a.cam_h, a.cam_w, 3],
                                     "names": ["height", "width", "channels"]},
        "sim.qpos": {"dtype": "float32", "shape": [model.nq], "names": None},
    }
    root.parent.mkdir(parents=True, exist_ok=True)
    ds = LeRobotDataset.create(repo, fps, features, root=str(root), robot_type="so_follower",
                               use_videos=True, streaming_encoding=True, encoder_queue_maxsize=0)
    (root / "meta" / "sim.json").write_text(json.dumps(
        {"scene": "chess.sim.scene", "nq": model.nq, "git": git_sha(), "arm": os.environ.get("SO101_ARM", "stock"),
         "args": {"n": a.n, "seed": a.seed, "noise_mm": a.noise_mm, "cam": [a.cam_w, a.cam_h], "hybrid": True}},
        indent=2) + "\n")
    grades, ep = {}, 0
    counts = {"moves": 0, "B": 0, "B_ok": 0, "D": 0, "D_ok": 0, "move_ok": 0}
    side = open(root / "meta" / "skills.jsonl", "w")

    import multiprocessing as mp
    from concurrent.futures import ProcessPoolExecutor
    t0 = time.monotonic()
    print(f"{a.n} hybrid moves -> {root}  ({a.cam_w}x{a.cam_h} @ {fps} fps, seed {a.seed}, "
          f"noise {a.noise_mm:g} mm, arm {os.environ.get('SO101_ARM', 'stock')})", flush=True)
    from collections import deque

    def results(pool):
        todo, live = iter(trials), deque()
        for tr in todo:
            live.append(pool.submit(_run_episode, (tr, piece, a.seed, a.noise_mm)))
            if len(live) >= 2 * a.workers:
                break
        while live:
            r = live.popleft().result()
            nxt = next(todo, None)
            if nxt is not None:
                live.append(pool.submit(_run_episode, (nxt, piece, a.seed, a.noise_mm)))
            yield r

    with ProcessPoolExecutor(max_workers=a.workers, initializer=_init_worker, initargs=(a.cam_w, a.cam_h),
                             mp_context=mp.get_context("spawn")) as pool:
        for ti, r in enumerate(results(pool)):
            counts["moves"] += 1
            if len(r["qpos"]) < fps:
                continue
            src, tgt = T.cell_from_name(r["source"]), T.cell_from_name(r["target"])
            sig = truth.Signals(r["qpos"], meta, piece)
            res = truth.outcome(sig, src, tgt, r["end"])
            counts["move_ok"] += int(res["lenient"])
            for p in ("B", "D"):
                idx = np.flatnonzero(r["phase"] == p)
                if len(idx) < fps:
                    continue
                last = int(idx[-1])
                ok = bool(sig.carried[last]) if p == "B" else bool(res["lenient"])
                counts[p] += 1
                counts[p + "_ok"] += int(ok)
                task = H.skill_task(p, piece)
                for j, t in enumerate(idx):
                    img = r["imgs"][p][j]
                    deg6 = J.deg_from_qpos(np.asarray(r["qpos"][t][meta["arm_qposadr"]], float))
                    state = np.concatenate([deg6[:5], [float(J.grip_deg_to_0_100(deg6[5]))]])
                    ds.add_frame({"observation.state": np.asarray(state, np.float32), "action": r["act"][t],
                                  "observation.images.wrist": img, "task": task, "sim.qpos": r["qpos"][t]})
                ds.save_episode()
                grades[str(ep)] = "good" if ok else "bad"
                side.write(json.dumps({"episode": ep, "skill": p, "ok": ok, "move": r["i"], "source": r["source"],
                                       "target": r["target"], "offset_mm": [r["dx_mm"], r["dy_mm"]],
                                       "frames": int(len(idx)), **r["hand"]}) + "\n")
                ep += 1
            if (ti + 1) % 10 == 0 or ti + 1 == len(trials):
                el = time.monotonic() - t0
                print(f"{ti + 1}/{len(trials)} moves, {ep} episodes  pick ok {counts['B_ok']}/{counts['B']}  "
                      f"place ok {counts['D_ok']}/{counts['D']}  ({el:.0f}s)", flush=True)
    side.close()
    ds.finalize()
    outcomes.save(root, {"outcomes": grades})
    info = json.loads((root / "meta" / "info.json").read_text())
    print(f"done in {time.monotonic() - t0:.0f}s: {info['total_episodes']} episodes, {info['total_frames']} frames; "
          f"{counts}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
