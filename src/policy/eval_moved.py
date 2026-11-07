"""Moved-board evaluation in Kripner's sim: does the system keep working when the board moves?

Conditions (the experiment ladder, see src/policy/README.md):
  --mode e2e      pi0.5 does the WHOLE move from READY, exactly Kripner's evaluator (E0 when the
                  board is not moved, E1 when it is). Nothing tells it where the board is.
  --mode hybrid   the decomposed move. IK phases (Kripner's chess.real.phases) aim through a board
                  pose: A = READY -> hover over the source, C = carry to the target hover,
                  E = return to READY. The close-range skills B (pick) and D (place) start at those
                  hovers and are either pi0.5 (--skill policy: E3) or Kripner's scripted ones
                  (--skill scripted: the hand-off upper bound, runs on a Mac without a GPU).
  --pose-from     where the IK phases get the board pose: fixed (the nominal pose, Kripner's
                  hard-coded squares), detected (src/board/detect.py on the overhead render) or true.

Every trial is graded by Kripner's ground-truth checker against the TRUE board. Board poses are a
grid of (dx mm, dy mm, yaw deg) offsets from the nominal pose; poses that put the board inside the
robot are skipped (see src/sim/moved_board.py). The moves are the first --k of a fixed schedule,
the same at every pose.

  # Mac, no GPU: validate the hand-offs with scripted skills
  .venv-sim/bin/python src/policy/eval_moved.py --mode hybrid --skill scripted --pose-from detected --k 10
  # Colab, after training (run from the vla-chess checkout; ROOT is found from this file's location)
  python eval_moved.py --mode e2e --ckpt <run dir> --data local/king_reach --k 50 --out <dir>
  python eval_moved.py --mode hybrid --skill policy --pose-from detected --ckpt <run dir> --data local/king_reach --k 50
"""

import argparse
import functools
import json
import os
import sys
import tempfile
import time
from pathlib import Path

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
REPO = os.environ.get("VLA_CHESS", os.path.join(ROOT, "third_party", "vla-chess"))
sys.path[:0] = [REPO, os.path.join(ROOT, "src", "sim"), os.path.join(ROOT, "src", "board")]
os.chdir(REPO)

import moved_board as MB  # noqa: E402  (scene setup, board detection, pose files)
import mujoco  # noqa: E402
from arm import mapping as J  # noqa: E402
from chess import task as T  # noqa: E402
from chess.real import phases  # noqa: E402
from chess.sim import expert as X  # noqa: E402
from chess.sim import scene, truth  # noqa: E402

DEFAULT_POSES = "0,0,0;20,0,0;-20,0,0;0,20,0;0,40,0;20,20,0;0,0,10;0,0,-10;0,0,20;-20,20,-15"
STAGES = ("approach", "pick", "transport", "place", "home")


def parse_poses(spec):
    return [tuple(float(v) for v in p.split(",")) for p in spec.split(";") if p.strip()]


# ------------------------------------------------------------------ simulation helpers
class World:
    """One scene at one true board pose, stepped at the expert's 30 Hz tick with a qpos trace."""

    def __init__(self, true_pose, tmp, cam_w=scene.CAM_W, cam_h=scene.CAM_H):
        self.true_pose = true_pose
        self.model, self.meta = scene.build(
            cam_w=cam_w, cam_h=cam_h, board_pose=MB.pose_json(*true_pose, os.path.join(tmp, "true.json"))
        )
        self.model.vis.global_.offwidth, self.model.vis.global_.offheight = MB.RENDER_W, MB.RENDER_H
        self.d = mujoco.MjData(self.model)
        self.sub = max(1, int(round((1.0 / X.TICK_HZ) / self.model.opt.timestep)))
        self.k, self.arm_c, self.arm_q = (
            self.meta["king_qposadr"],
            self.meta["arm_ctrladr"],
            self.meta["arm_qposadr"],
        )
        self.trace = []

    def reset(self, src_name):
        MB.place_king(self.model, self.d, self.meta, src_name, self.true_pose)
        self.trace = []

    def tick(self, ctrl6=None):
        if ctrl6 is not None:
            self.d.ctrl[self.arm_c] = ctrl6
        for _ in range(self.sub):
            mujoco.mj_step(self.model, self.d)
        self.trace.append(self.d.qpos.copy())

    def toppled(self):
        return truth.up_cos(self.d.qpos[self.k + 3 : self.k + 7]) < truth.TOPPLED_COS

    def grade(self, src, tgt, end):
        sig = truth.Signals(np.asarray(self.trace or [self.d.qpos.copy()]), self.meta, "king")
        return truth.outcome(sig, T.cell_from_name(src), T.cell_from_name(tgt), end)


def run_wires(world, gen):
    """Stream a scripted generator of wire goals (30 Hz) into the world; returns its return value."""
    while True:
        try:
            wire = next(gen)
        except StopIteration as stop:
            return stop.value
        world.tick(J.wire_to_qpos(wire))
        if world.toppled():
            raise RuntimeError("toppled")


def board_pose_for(world, how, renderer, tmp):
    """(pose file for the IK planner, info) from the fixed nominal pose, the true pose or the detector."""
    nominal = scene.board_pose_xy_yaw()
    if how == "fixed":
        return str(scene.BOARD_POSE_JSON), {}
    if how == "true":
        return MB.pose_json(*world.true_pose, os.path.join(tmp, "plan.json")), {}
    found, _img, det = MB.find_board(world.model, world.d, renderer, nominal)
    if found is None:
        return None, {"det_ok": False}
    err = float(np.hypot(found[0] - world.true_pose[0], found[1] - world.true_pose[1]) * 1000)
    info = {
        "det_ok": bool(det["ok"]),
        "det_center_err_mm": err,
        "det_yaw_err_deg": found[2] - world.true_pose[2],
    }
    return MB.pose_json(*found[:3], os.path.join(tmp, "plan.json")), info


# ------------------------------------------------------------------ scripted skills (hand-off contract)
def _flat(stages):
    return [g for st in stages for g in st]


def scripted_pick(drv, hv, touch):
    """Phase B from the hover (phases.pick_plan with handoff=True), Kripner's expert logic."""
    pl = drv.pl
    approach, descent, lift, z_band = pl.pick_plan(hv, piece="king", handoff=True, touch=touch)
    yield from drv._chain([(_flat(approach), X.GRASP_REL, X.GRASP_SPEED)])
    engage, still, last = None, 0, None
    for _z_cmd, goal, follow in descent:
        yield from drv._stream(goal, settle_ticks=X._RUNG_TICKS, rel=X.GRASP_REL, speed=X.GRASP_SPEED)
        engage = follow
        z = drv._tcp_z()
        if z <= z_band + phases.GRASP_Z_TOL:
            break
        if last is not None and last - z < 0.4 * phases.GRASP_PUSH_STEP:
            still += 1
            if still >= 2:
                break
        else:
            still = 0
        last = z
    if engage is not None:
        yield from drv._stream(engage, rel=X.GRASP_REL, speed=X.GRASP_SPEED)
    goal = dict(engage if engage is not None else descent[-1][1])
    hold = yield from drv._close(goal)
    if hold is None:
        return None
    yield from drv._stream(goal, rel=X.GRASP_REL, speed=X.GRASP_SPEED)
    yield from drv._chain([(_flat(lift(hold)), X.GRASP_REL, X.GRASP_SPEED)])
    return hold


def scripted_place(drv, hv2, hold, touch):
    """Phase D from the target hover (phases.place_plan with handoff=True)."""
    pl = drv.pl
    approach_d, descent_d, release, _ = pl.place_plan(hv2, hold, piece="king", handoff=True, touch=touch)
    yield from drv._chain([(_flat(approach_d), X.GRASP_REL, X.GRASP_SPEED)])
    z_place = phases.real_grasp("king").z + phases.PLACE_DZ
    still, last = 0, None
    for _z_cmd, goal, _f in descent_d:
        yield from drv._stream(goal, settle_ticks=X._RUNG_TICKS, rel=X.GRASP_REL, speed=X.GRASP_SPEED)
        z = drv._tcp_z()
        if z <= z_place + phases.GRASP_Z_TOL:
            break
        if last is not None and last - z < 0.4 * phases.GRASP_PUSH_STEP:
            still += 1
            if still >= 2:
                break
        else:
            still = 0
        last = z
    stages = release()
    yield from drv._chain([(stages[0], X.GRASP_REL, X.GRASP_SPEED)], settle_ticks=X._RELEASE_TICKS)
    yield from drv._chain([(_flat(stages[1:]), X.GRASP_REL, X.GRASP_SPEED)], settle_ticks=X._RELEASE_TICKS)


# ------------------------------------------------------------------ pi0.5 skills
class Pi05Skill:
    """pi0.5 run from a hand-off hover under a forced stage label until its own stage predictor
    switches to the next stage (2 consecutive wins, as in Kripner's evaluator). Plain chunking
    (execute n_action_steps, replan), no real-time chunking."""

    def __init__(self, a, world):
        import torch
        from chess.sim import eval_e2e as ev

        from policy import pi05_subtask

        self.torch, self.ps, self.ev = torch, pi05_subtask, ev
        self.policy, self.pre, self.post, self.sub_tok, self.hz, self.pm = ev._load_policy(a)
        assert self.sub_tok is not None, "hybrid mode needs a stage-predicting pi0.5 checkpoint"
        self.nact = self.policy.config.n_action_steps
        self.renderer = mujoco.Renderer(world.model, height=world.meta["cam_h"], width=world.meta["cam_w"])
        self.reps = max(1, int(round(X.TICK_HZ / self.hz)))  # 30 Hz ticks per policy action

    def _batch(self, world, task):
        torch, d = self.torch, world.d
        imgs = {}
        for key, cam in (("wrist", scene.WRIST_CAM), ("overhead", scene.OVERHEAD_CAM)):
            self.renderer.update_scene(d, camera=cam)
            imgs[key] = (
                torch.as_tensor(self.renderer.render()[None], dtype=torch.float32).permute(0, 3, 1, 2) / 255.0
            )
        state = J.deg_from_qpos(np.asarray(d.qpos[world.arm_q], float))
        return self.pre(
            {
                "observation.images.wrist": imgs["wrist"],
                "observation.images.overhead": imgs["overhead"],
                "observation.state": torch.as_tensor(state[None], dtype=torch.float32),
                "task": [task],
            }
        )

    def run(self, world, stage, task, max_s=25.0):
        """-> 'switched' | 'timeout' (raises RuntimeError('toppled'))."""
        torch, si = self.torch, STAGES.index(stage)
        if hasattr(self.policy, "reset"):
            self.policy.reset()
        queue, wins = [], 0
        for _ in range(int(max_s * self.hz)):
            if not queue:
                b = self._batch(world, task)
                ct, cm = self.ps.label_tokens(self.sub_tok, [STAGES[si], STAGES[si + 1]])
                dev = b["observation.state"].device
                with torch.no_grad():
                    lp = self.policy.score_subtasks(b, ct.to(dev), cm.to(dev), n_cands=2)
                wins = wins + 1 if float(lp[0, 1]) > float(lp[0, 0]) else 0
                if wins >= self.ev.SWITCH_WINS:
                    return "switched"
                self.ps.attach_subtask(b, [STAGES[si]], self.sub_tok)
                with torch.no_grad():
                    full = self.policy.predict_action_chunk(b)
                queue = list(self.post(full[:, : self.nact]).float().cpu().numpy()[0])
            q5, jaw = J.urdf_from_deg(queue.pop(0))
            for _ in range(self.reps):
                world.tick(np.concatenate([q5, [float(jaw)]]))
            if world.toppled():
                raise RuntimeError("toppled")
        return "timeout"


# ------------------------------------------------------------------ one hybrid trial
def hybrid_trial(world, plan_pose, tr, skill, pi05=None):
    """A (IK) -> B (skill) -> C (IK) -> D (skill) -> E (IK). Returns (end, info)."""
    s, t = tr["source"], tr["target"]
    src, tgt = T.cell_from_name(s), T.cell_from_name(t)
    clear = X.self_clearance(world.model, world.meta)
    pl = phases.Planner(plan_pose, pose_ok=clear)
    d, k = world.d, world.k
    drv = X.ExpertDriver(
        pl, src, tgt, 0.0, 0.0, world.meta, "king", piece_xy=lambda: (float(d.qpos[k]), float(d.qpos[k + 1]))
    )

    def sync():  # the scripted cursor restarts from the measured pose after a learned phase
        drv.qpos = np.asarray(d.qpos, float)
        drv._cur = drv._wire_now()

    task = T.move_task(src, tgt, "king")
    touch = False  # the aim comes from a board pose, not from the piece's true position
    info = {}
    try:
        sync()
        hv = pl.hover(src, roll=pl.move_roll(src, tgt))
        open_w = pl.grip_wire(phases.real_grasp("king").open_gap)
        run_wires(
            world,
            drv._chain([([pl.goal(hv.q, open_w)], X.MAX_REL, X.TRAVEL_SPEED)], settle_ticks=X._DWELL_TICKS),
        )
        # B
        if skill == "scripted":
            hold = run_wires(world, scripted_pick(drv, hv, touch))
            if hold is None:
                return "done", {"phase_end": "B: nothing grasped"}
        else:
            info["B"] = pi05.run(world, "pick", task)
            sync()
            hold = float(drv._cur[5])
        # C
        sync()
        goals_c, hv2 = pl.transport_plan(hv, tgt, hold, piece="king")
        run_wires(world, drv._chain([(goals_c, X.CARRY_REL, X.TRAVEL_SPEED)]))
        # D
        if skill == "scripted":
            run_wires(world, scripted_place(drv, hv2, hold, touch))
        else:
            info["D"] = pi05.run(world, "place", task)
        # E
        sync()
        run_wires(
            world,
            drv._chain(
                [(pl.return_plan(list(drv._cur), rest="ready"), X.MAX_REL, X.TRAVEL_SPEED)],
                settle_ticks=X._DWELL_TICKS,
            ),
        )
        return "done", info
    except RuntimeError as e:
        return ("toppled" if "toppled" in str(e) else "error"), {**info, "error": str(e)[:120]}


# ------------------------------------------------------------------ modes
def run_hybrid(a, poses, trials, tmp):
    rows, pi05 = [], None
    for dx, dy, yaw in poses:
        nom = scene.board_pose_xy_yaw()
        true_pose = (nom[0] + dx / 1000, nom[1] + dy / 1000, nom[2] + yaw)
        world = World(true_pose, tmp, a.cam_w, a.cam_h)
        if MB.board_hits_robot(world.model, world.meta):
            print(f"pose ({dx:+.0f},{dy:+.0f},{yaw:+.0f}) skipped: board overlaps the robot")
            continue
        if a.skill == "policy" and pi05 is None:
            pi05 = Pi05Skill(a, world)
        elif pi05 is not None:  # same model, new scene: re-point the renderer
            pi05.renderer = mujoco.Renderer(
                world.model, height=world.meta["cam_h"], width=world.meta["cam_w"]
            )
        det_r = mujoco.Renderer(world.model, MB.RENDER_H, MB.RENDER_W)
        n_ok = 0
        for tr in trials:
            world.reset(tr["source"])
            plan_pose, pinfo = board_pose_for(world, a.pose_from, det_r, tmp)
            t0 = time.time()
            if plan_pose is None:
                end, info = "no_board", {}
            else:
                end, info = hybrid_trial(world, plan_pose, tr, a.skill, pi05)
            res = world.grade(tr["source"], tr["target"], end if end != "no_board" else "error")
            n_ok += int(res["success"])
            rows.append(
                {
                    "pose": [dx, dy, yaw],
                    "trial": tr["i"],
                    "move": f"{tr['source']}-{tr['target']}",
                    "end": end,
                    "label": truth.label(res),
                    "success": int(res["success"]),
                    "lenient": int(res["lenient"]),
                    "wall_s": round(time.time() - t0, 1),
                    **pinfo,
                    **info,
                }
            )
            if a.verbose:
                print(
                    f"  ({dx:+.0f},{dy:+.0f},{yaw:+.0f}) {tr['source']}-{tr['target']}: {truth.label(res)} {info}",
                    flush=True,
                )
        print(f"pose ({dx:+.0f} mm, {dy:+.0f} mm, {yaw:+.0f} deg): {n_ok}/{len(trials)} success", flush=True)
    return rows


def run_e2e(a, poses, trials, tmp):
    """Kripner's own evaluator (chess.sim.eval_e2e, RTC deployment loop) with the scene's board moved."""
    from chess.sim import eval_e2e as ev

    a.envs = getattr(a, "envs", 8)
    loaded, rows, orig_build = None, [], scene.build
    sched = json.loads(Path(a.schedule).read_text())
    for dx, dy, yaw in poses:
        nom = scene.board_pose_xy_yaw()
        true_pose = (nom[0] + dx / 1000, nom[1] + dy / 1000, nom[2] + yaw)
        pose_file = MB.pose_json(*true_pose, os.path.join(tmp, "true.json"))
        m, meta = orig_build(board_pose=pose_file)
        if MB.board_hits_robot(m, meta):
            print(f"pose ({dx:+.0f},{dy:+.0f},{yaw:+.0f}) skipped: board overlaps the robot")
            continue
        scene.build = functools.partial(orig_build, board_pose=pose_file)
        try:
            loaded = loaded or ev._load_policy(a)
            # part=(0, 2): verbose but no eval dir of its own; returns {"rows"} for us to collect
            out = ev._policy_mujoco(a, sched, trials, sched.get("piece", "king"), loaded=loaded, part=(0, 2))
        finally:
            scene.build = orig_build
        n_ok = sum(int(r["success"]) for r in out["rows"])
        print(f"pose ({dx:+.0f} mm, {dy:+.0f} mm, {yaw:+.0f} deg): {n_ok}/{len(trials)} success", flush=True)
        rows += [{"pose": [dx, dy, yaw], **r} for r in out["rows"]]
    return rows


def summarize(a, rows):
    by = {}
    for r in rows:
        by.setdefault(tuple(r["pose"]), []).append(r)
    cond = a.mode if a.mode == "e2e" else f"hybrid, skill={a.skill}, pose from {a.pose_from}"
    md = [
        f"# Moved-board eval: {cond}",
        "",
        f"schedule {Path(a.schedule).name}, first {a.k} moves per pose",
        "",
        "| Board offset (dx mm, dy mm, yaw deg) | Success | Lenient |",
        "|---|---|---|",
    ]
    for p, rs in by.items():
        md.append(
            f"| {p[0]:+.0f}, {p[1]:+.0f}, {p[2]:+.0f} | {np.mean([r['success'] for r in rs]):.0%} "
            f"| {np.mean([r['success'] or r['lenient'] for r in rs]):.0%} |"
        )
    allr = [r["success"] for r in rows]
    moved = [r["success"] for r in rows if any(r["pose"])]
    md += [
        "",
        f"All poses: {np.mean(allr):.0%} ({len(allr)} trials); moved poses only: "
        f"{np.mean(moved) if moved else float('nan'):.0%}",
    ]
    return "\n".join(md) + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mode", choices=["e2e", "hybrid"], required=True)
    ap.add_argument(
        "--skill", choices=["policy", "scripted"], default="policy", help="hybrid: who does pick/place"
    )
    ap.add_argument("--pose-from", choices=["fixed", "detected", "true"], default="detected")
    ap.add_argument("--poses", default=DEFAULT_POSES, help="'dx,dy,yaw;...' in mm, mm, deg")
    ap.add_argument("--schedule", default="schedules/easy_v1.json")
    ap.add_argument("--k", type=int, default=20, help="moves per pose")
    ap.add_argument("--ckpt")
    ap.add_argument("--data", help="training dataset (normalization stats), e.g. local/king_reach")
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--dtype", default=None, choices=["bfloat16", "float32"])
    ap.add_argument("--offload", action="store_true")
    ap.add_argument("--nact", type=int, default=10)
    ap.add_argument("--steps", type=int, default=None)
    ap.add_argument("--envs", type=int, default=8)
    ap.add_argument("--rtc-delay", type=int, default=5)
    ap.add_argument("--rtc-guidance", type=float, default=10.0)
    ap.add_argument("--rtc-horizon", type=int, default=None)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--cam-w", type=int, default=scene.CAM_W)
    ap.add_argument("--cam-h", type=int, default=scene.CAM_H)
    ap.add_argument("--out", default=None)
    ap.add_argument("--verbose", action="store_true")
    a = ap.parse_args()
    a.out = os.path.abspath(
        a.out or os.path.join(ROOT, "results", f"eval_moved_{a.mode}_{a.skill}_{a.pose_from}")
    )
    if (a.mode == "e2e" or a.skill == "policy") and not (a.ckpt and a.data):
        raise SystemExit("a policy run needs --ckpt and --data")
    poses = parse_poses(a.poses)
    trials = json.loads(Path(a.schedule).read_text())["trials"][: a.k]
    with tempfile.TemporaryDirectory() as tmp:
        rows = run_e2e(a, poses, trials, tmp) if a.mode == "e2e" else run_hybrid(a, poses, trials, tmp)
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "rows.json"), "w") as f:
        json.dump(rows, f, indent=1, default=str)
    md = summarize(a, rows)
    with open(os.path.join(a.out, "summary.md"), "w") as f:
        f.write(md)
    print(md)


if __name__ == "__main__":
    main()
