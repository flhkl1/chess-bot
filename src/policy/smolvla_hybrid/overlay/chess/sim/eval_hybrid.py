#!/usr/bin/env python3
"""Closed-loop evaluation of the hybrid move (chess.sim.hybrid): IK does A, C, E with a
perception error at each hand-off; B (pick) and D (place) are the scripted expert (--ik, the
baseline) or a policy checkpoint on the wrist camera. Graded with chess.sim.truth.

  python -m chess.sim.eval_hybrid --ik --schedule schedules/hard_v1.json --k 100
  python -m chess.sim.eval_hybrid --ckpt out/skills/checkpoints/last --data skills_ext \
      --schedule schedules/hard_v1.json --k 100
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

if sys.platform.startswith("linux"):
    os.environ.setdefault("MUJOCO_GL", "egl")

import model as M
from arm import mapping as J
from chess import task as T
from chess.real import phases
from chess.sim import expert as X
from chess.sim import hybrid as H
from chess.sim import scene, truth

SKILL_DESCENT = 0.03
SETTLE_S = 0.7
STEADY_WIRE = 0.6
BLOCKED_WIRE = 0.5


class PolicySkill:
    def __init__(self, ckpt, data, device, nact, noise_scale=1.0, samples=1):
        import torch
        from lerobot.datasets.lerobot_dataset import LeRobotDatasetMetadata
        from chess.real import outcomes
        from chess.sim.eval_e2e import _use_ckpt_stats
        from policy import control_rate, core
        pm = Path(os.path.expanduser(ckpt))
        if (pm / "checkpoints" / "last").exists():
            pm = pm / "checkpoints" / "last"
        if (pm / "pretrained_model").exists():
            pm = pm / "pretrained_model"
        meta = LeRobotDatasetMetadata(outcomes.repo_id(data), root=str(outcomes.dataset_root(data)))
        self.policy, self.pre, self.post = core.build_policy(meta, device=device, nact=nact,
                                                             pretrained=str(pm), use_overhead=False)
        _use_ckpt_stats(pm, self.pre, self.post)
        self.policy.eval()
        self.samples = samples
        if noise_scale != 1.0:
            self.policy.model.sample_noise = lambda shape, dev: noise_scale * torch.randn(shape, dtype=torch.float32, device=dev)
        self.control_hz = control_rate.load(pm) or 15.0
        self.nact = nact
        self.torch = torch
        sim = json.loads((outcomes.dataset_root(data) / "meta" / "sim.json").read_text())
        self.cam = sim["args"]["cam"]
        self.pm = pm

    def reset(self):
        if hasattr(self.policy, "reset"):
            self.policy.reset()

    def plan(self, img, state_deg, task):
        torch = self.torch
        batch = {"observation.images.wrist": torch.as_tensor(img[None], dtype=torch.float32).permute(0, 3, 1, 2) / 255.0,
                 "observation.state": torch.as_tensor(np.asarray(state_deg, np.float32)[None]),
                 "task": [task]}
        batch = self.pre(batch)
        with torch.no_grad():
            full = sum(self.policy.predict_action_chunk(batch) for _ in range(self.samples)) / self.samples
        return self.post(full[:, :self.nact]).float().cpu().numpy()[0]


def run_trial(model, meta, pl, tr, piece, noise_mm, seed, skill=None, renderer=None,
              skill_timeout_s=25.0, retries=1, blind=False, handoff="command", scripted_close=False):
    import mujoco
    d = mujoco.MjData(model)
    arm_q, arm_c, king_q = meta["arm_qposadr"], meta["arm_ctrladr"], meta["king_qposadr"]
    d.qpos[:] = meta["qpos_ready"]
    src, tgt = T.cell_from_name(tr["source"]), T.cell_from_name(tr["target"])
    x, y = scene.cell_world(src, meta["board_pose"], tr["dx_mm"] / 1000.0, tr["dy_mm"] / 1000.0)
    d.qpos[king_q:king_q + 7] = [x, y, T.BOARD_TOP + 0.001, 1, 0, 0, 0]
    mujoco.mj_forward(model, d)
    d.ctrl[arm_c] = d.qpos[arm_q]
    substeps = max(1, int(round((1.0 / X.TICK_HZ) / model.opt.timestep)))
    rng = np.random.default_rng([int(seed), int(tr["i"])])
    drv = H.HybridDriver(pl, src, tgt, tr["dx_mm"], tr["dy_mm"], meta, piece, rng=rng, noise_mm=noise_mm)
    trace, log = [], []
    t_phase = {}
    cmd = [None]

    def start_wire():
        if handoff == "command" and cmd[0] is not None:
            qq = np.array(d.qpos, float)
            qq[arm_q] = cmd[0]
            return H.wire_from_qpos(qq, meta)
        return H.wire_from_qpos(d.qpos, meta)

    def step_q(ctrl6):
        cmd[0] = np.array(ctrl6, float)
        d.ctrl[arm_c] = ctrl6
        for _ in range(substeps):
            mujoco.mj_step(model, d)
        trace.append(np.asarray(d.qpos, np.float32).copy())
        log.append(drv.phase)
        t_phase[drv.phase] = t_phase.get(drv.phase, 0) + 1

    def toppled():
        return truth.up_cos(d.qpos[king_q + 3:king_q + 7]) < truth.TOPPLED_COS

    def drive(gen):
        while True:
            drv.qpos = np.asarray(d.qpos, float)
            try:
                w = next(gen)
            except StopIteration as e:
                return e.value
            step_q(J.wire_to_qpos(w))
            if toppled():
                raise _Toppled()

    def lift_up(cell, grip):
        wire = H.wire_from_qpos(d.qpos, meta)
        cur = H.hover_from_wire(pl, wire, cell)
        up = pl.hover(cell, seed=cur.q, off=cur.off, roll=cur.roll)
        drv._cur = start_wire()
        drive(drv._chain([([pl.goal(up.q, grip)], X.GRASP_REL, X.GRASP_SPEED)], settle_ticks=X._DWELL_TICKS))

    def run_skill(phase, hover_z, cell):
        g = H.Gauges(pl, piece)
        task = H.skill_task(phase, piece)
        hold_ticks = max(1, int(round(X.TICK_HZ / skill.control_hz)))
        win = int(round(SETTLE_S * X.TICK_HZ))
        skill.reset()
        tries = 0
        seen = {"down": False, "open": False}
        hist = []
        for _ in range(int(skill_timeout_s * skill.control_hz / skill.nact) + 1):
            renderer.update_scene(d, camera=scene.WRIST_CAM)
            img = renderer.render()
            state = J.deg_from_qpos(np.asarray(d.qpos[arm_q], float))
            for a in skill.plan(img, state, task):
                q5, jaw = J.urdf_from_deg(a)
                for _ in range(hold_ticks):
                    step_q(np.concatenate([q5, [float(jaw)]]))
                    if toppled():
                        raise _Toppled()
                wire = H.wire_from_qpos(d.qpos, meta)
                if H.tcp_z(pl, wire) < hover_z - SKILL_DESCENT:
                    seen["down"] = True
                if wire[5] > g.released_w:
                    seen["open"] = True
                hist.append((len(log), float(wire[5]), float(J.grip_deg_to_0_100(a[5]))))
                if scripted_close and phase == "B" and seen["down"] and seen["open"] and hist[-1][2] < g.released_w:
                    goal = dict(zip(M.MOTOR_NAMES, (float(v) for v in start_wire())))
                    goal["gripper"] = min(float(wire[5]), hist[-1][2])
                    drv._cur = start_wire()
                    hold = drive(drv._close(goal))
                    w_now = H.wire_from_qpos(d.qpos, meta)[5]
                    if hold is not None and g.holding_w < w_now < g.released_w:
                        return "ok", hold
                    if tries >= retries:
                        return "empty", None
                    tries += 1
                    lift_up(cell, phases.SCRIPTED_GRIP)
                    t0[0] = len(log)
                    seen.update(down=False, open=False)
                    hist.clear()
                    skill.reset()
                    break
                if not (seen["down"] and (phase == "D" or seen["open"])):
                    continue
                recent = [h for h in hist if h[0] > len(log) - win]
                w5 = [h[1] for h in recent]
                if len(recent) < max(2, win // hold_ticks - 1) or max(w5) - min(w5) > STEADY_WIRE:
                    continue
                if phase == "B" and g.holding_w < wire[5] < g.released_w and all(h[2] < h[1] - BLOCKED_WIRE for h in recent):
                    hold = float(wire[5]) - phases.CLOSE_PRELOAD_WIRE
                    if handoff == "command":
                        hold = min(hold, hist[-1][2])
                    return "ok", max(0.0, hold)
                if phase == "B" and wire[5] < g.holding_w:
                    if tries >= retries:
                        return "empty", None
                    tries += 1
                    lift_up(cell, phases.SCRIPTED_GRIP)
                    t0[0] = len(log)
                    seen.update(down=False, open=False)
                    hist.clear()
                    skill.reset()
                    break
                if phase == "D" and wire[5] > g.released_w:
                    return "ok", None
        return "timeout", None

    end, info = "done", {"B": None, "D": None}
    t0 = [0]
    hold = None
    try:
        drv.qpos = np.asarray(d.qpos, float)
        drv._cur = drv._wire_now()
        roll = pl.move_roll(src, tgt)
        hv = pl.hover(src, off=drv.off, roll=roll)
        drive(drv.ik_to_source(hv))
        drv.phase = "B"
        if skill is None:
            hold = drive(drv.scripted_pick(drv.hand["hv_a"], touch=False) if blind else drv.scripted_pick(hv))
            info["B"] = "ok" if hold is not None else "empty"
        else:
            t0[0] = len(log)
            info["B"], hold = run_skill("B", hv.z, src)
            if hold is not None:
                lift_up(src, hold)
        if hold is None:
            end = "timeout" if info["B"] == "timeout" else "done"
            drv._cur = H.wire_from_qpos(d.qpos, meta)
            drive(drv.ik_home())
        else:
            if skill is None:
                drive(drv.ik_carry(hv, hold))
            else:
                wire = H.wire_from_qpos(d.qpos, meta)
                drv._cur = start_wire()
                drive(drv.ik_carry(H.hover_from_wire(pl, wire, src), hold))
            hv2 = drv.hand["hv_place"]
            drv.phase = "D"
            if skill is None:
                drive(drv.scripted_place(drv.hand["hv_c"], hold, touch=False) if blind else drv.scripted_place(hv2, hold))
                info["D"] = "ok"
            else:
                t0[0] = len(log)
                info["D"], _ = run_skill("D", hv2.z, tgt)
                if info["D"] == "ok":
                    lift_up(tgt, float(H.wire_from_qpos(d.qpos, meta)[5]))
                if info["D"] == "timeout":
                    end = "timeout"
            drv._cur = H.wire_from_qpos(d.qpos, meta)
            drive(drv.ik_home())
    except _Toppled:
        end = "toppled"
    except RuntimeError as e:
        end = "error"
        info["error"] = str(e)
    info["last_phase"] = log[-1] if log else None
    info["hold"] = hold
    sig = truth.Signals(np.asarray(trace), meta, piece)
    res = truth.outcome(sig, src, tgt, end if end in ("timeout",) else "done")
    return res, end, info, {k: v / X.TICK_HZ for k, v in t_phase.items()}, drv.hand


class _Toppled(Exception):
    pass


def wilson(k, n, z=1.96):
    if n == 0:
        return (0.0, 0.0)
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return (max(0.0, c - h), min(1.0, c + h))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ik", action="store_true", help="scripted B and D aimed at the true piece (the oracle)")
    ap.add_argument("--blind", action="store_true", help="with --ik: aim B and D at the perceived (noisy) hover, as real IK would")
    ap.add_argument("--ckpt")
    ap.add_argument("--data", help="the training dataset (normalization stats, camera size)")
    ap.add_argument("--schedule", required=True)
    ap.add_argument("--k", type=int, default=100)
    ap.add_argument("--noise-mm", type=float, default=15.0, help="hand-off aim error radius")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--device", default="cuda")
    ap.add_argument("--nact", type=int, default=10)
    ap.add_argument("--noise-scale", type=float, default=1.0, help="flow-matching start noise scale; 0 = deterministic")
    ap.add_argument("--samples", type=int, default=1, help="average this many sampled chunks per plan")
    ap.add_argument("--timeout", type=float, default=25.0, help="per-skill timeout, s")
    ap.add_argument("--out", default=None)
    ap.add_argument("--handoff", choices=["command", "measured"], default="command",
                    help="IK resumes from the last commanded pose (keeps the grip) or the measured one (run 1-2 behaviour)")
    ap.add_argument("--scripted-close", action="store_true",
                    help="B: the policy positions the jaw; once it starts closing, the scripted close-on-stall grips")
    a = ap.parse_args()
    if not a.ik and not a.ckpt:
        raise SystemExit("--ik or --ckpt")
    import mujoco
    sched = json.loads(Path(a.schedule).read_text())
    trials = sched["trials"][: a.k]
    piece = "king"
    skill, renderer = None, None
    cam_w, cam_h = 64, 36
    if a.ckpt:
        skill = PolicySkill(a.ckpt, a.data, a.device, a.nact, a.noise_scale, a.samples)
        cam_w, cam_h = skill.cam
    model, meta = scene.build(cam_w=cam_w, cam_h=cam_h)
    if skill is not None:
        renderer = mujoco.Renderer(model, height=cam_h, width=cam_w)
    pl = phases.Planner(scene.BOARD_POSE_JSON, pose_ok=X.self_clearance(model, meta))
    rows, t_wall = [], time.monotonic()
    for i, tr in enumerate(trials):
        res, end, info, tph, hand = run_trial(model, meta, pl, tr, piece, a.noise_mm, a.seed, skill,
                                              renderer, a.timeout, blind=a.blind, handoff=a.handoff,
                                              scripted_close=a.scripted_close)
        rows.append({"i": tr["i"], "source": tr["source"], "target": tr["target"],
                     "dx_mm": tr["dx_mm"], "dy_mm": tr["dy_mm"], "end": end, "B": info["B"], "D": info["D"],
                     "noise_a_mm": hand.get("noise_a_mm"), "noise_c_mm": hand.get("noise_c_mm"),
                     "phase_s": tph, "label": truth.label(res),
                     **{k: bool(res[k]) for k in (*truth.MILESTONES, *truth.FAILURES, "success", "lenient")},
                     "final_off_mm": res["final_off_mm"], "last_phase": info.get("last_phase"), "hold": info.get("hold")})
        if (i + 1) % 10 == 0 or i + 1 == len(trials):
            n = len(rows)
            print(f"{n}/{len(trials)}  lenient {sum(r['lenient'] for r in rows)}  strict {sum(r['success'] for r in rows)}"
                  f"  (last {tr['source']}->{tr['target']} {truth.label(res)}, B {info['B']}, D {info['D']})", flush=True)
    n = len(rows)
    summ = {"mode": ("ik_blind" if a.blind else "ik_oracle") if a.ik else str(skill.pm), "schedule": a.schedule, "k": n, "noise_mm": a.noise_mm,
            "lenient": sum(r["lenient"] for r in rows), "strict": sum(r["success"] for r in rows),
            "pick_ok": sum(r["B"] == "ok" for r in rows),
            "place_ok": sum(r["D"] == "ok" for r in rows),
            **{m: sum(r[m] for r in rows) for m in (*truth.MILESTONES, *truth.FAILURES)},
            "ends": {e: sum(r["end"] == e for r in rows) for e in sorted({r["end"] for r in rows})},
            "skill_s_median": {p: float(np.median([r["phase_s"].get(p, 0) for r in rows])) for p in "ABCDE"},
            "wall_s": round(time.monotonic() - t_wall, 1), "handoff": a.handoff, "scripted_close": a.scripted_close,
            "noise_scale": a.noise_scale}
    lo, hi = wilson(summ["lenient"], n)
    slo, shi = wilson(summ["strict"], n)
    print(f"\nhybrid {summ['mode']} on {Path(a.schedule).stem} k={n} noise {a.noise_mm:g} mm")
    print(f"  success (lenient) {summ['lenient']}/{n} ({lo:.0%}-{hi:.0%})   strict {summ['strict']}/{n} ({slo:.0%}-{shi:.0%})")
    print(f"  pick ok {summ['pick_ok']}  place ok {summ['place_ok']}  ends {summ['ends']}")
    print("  milestones " + " · ".join(f"{m} {summ[m]}" for m in truth.MILESTONES)
          + "   failures " + " · ".join(f"{m} {summ[m]}" for m in truth.FAILURES))
    print(f"  median phase seconds {summ['skill_s_median']}   wall {summ['wall_s']} s")
    out = Path(a.out or f"evals/hybrid_{'ik' if a.ik else 'policy'}_{int(time.time())}")
    out.mkdir(parents=True, exist_ok=True)
    (out / "summary.json").write_text(json.dumps(summ, indent=1))
    (out / "trials.json").write_text(json.dumps(rows, indent=1))
    print(f"  -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
