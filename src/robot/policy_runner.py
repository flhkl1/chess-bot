"""The trained pi0.5 king-move checkpoint behind one call: plan(observation, prompt, stage) -> action chunk.

Loading and every step of a plan are Kripner's (chess/sim/eval_e2e.py: _load_policy, build_batch,
decide_subtasks, plan), so the policy sees exactly what it saw in training and in his sim eval:
both camera images as float RGB in [0, 1], the 6 joints in his calibrated degrees (gripper in degrees
too), the whole-move prompt, and the current stage token.
"""

import argparse
import time

import numpy as np
from scheduler import STAGES, stage_after

# Kripner's real dataset has the same schema as the checkpoint; its meta/ (downloaded by setup) is what
# the loader needs. The checkpoint's own normalization stats replace the dataset's (_use_ckpt_stats).
DEFAULT_DATA = "Kripi/so101-chess-king-moves-real"


class Pi05Runner:
    def __init__(self, ckpt, data=DEFAULT_DATA, device="cuda", offload=False, rtc_guidance=10.0):
        from chess.sim import eval_e2e as ev

        a = argparse.Namespace(ckpt=str(ckpt), data=data, device=device, offload=offload, nact=10, dtype=None,
                               steps=None, rtc_delay=5, rtc_guidance=rtc_guidance, rtc_horizon=None)
        self.policy, self.pre, self.post, self.sub_tok, self.control_hz, self.pm = ev._load_policy(a)
        self.nact = self.policy.config.n_action_steps
        self.rtc = getattr(self.policy.config, "rtc_config", None) is not None
        self.latency_s = None   # running estimate of one plan's wall time

    def plan(self, images, state6, prompt, stage_i, wins, leftover=None, delay=0):
        """-> (raw chunk (1, 50, A) for RTC, nact actions (6,) in Kripner's degrees, (stage_i, wins))."""
        import torch

        from policy import pi05_subtask

        t0 = time.monotonic()
        batch = {f"observation.images.{k}": torch.as_tensor(np.ascontiguousarray(images[k]), dtype=torch.float32)
                 .permute(2, 0, 1)[None] / 255.0 for k in ("wrist", "overhead")}
        batch["observation.state"] = torch.as_tensor(np.asarray(state6, np.float32))[None]
        batch["task"] = [prompt]
        batch = self.pre(batch)
        next_wins = False
        if self.sub_tok is not None and stage_i < len(STAGES) - 1:
            ct, cm = pi05_subtask.label_tokens(self.sub_tok, [STAGES[stage_i], STAGES[stage_i + 1]])
            dev = batch["observation.state"].device
            lp = self.policy.score_subtasks(batch, ct.to(dev), cm.to(dev), n_cands=2)
            next_wins = float(lp[0, 1]) > float(lp[0, 0])
        stage_i, wins = stage_after(stage_i, wins, next_wins)
        if self.sub_tok is not None:
            pi05_subtask.attach_subtask(batch, [STAGES[stage_i]], self.sub_tok)
        kw = {}
        if leftover is not None and self.rtc:
            kw = {"prev_chunk_left_over": leftover, "inference_delay": max(0, min(delay, leftover.shape[1]))}
        with torch.no_grad():
            full = self.policy.predict_action_chunk(batch, **kw)
        acts = self.post(full[:, :self.nact]).float().to("cpu").numpy()[0]
        dt = time.monotonic() - t0
        self.latency_s = dt if self.latency_s is None else 0.7 * self.latency_s + 0.3 * dt
        return full.detach().clone(), list(acts), (stage_i, wins)


class StubRunner:
    """Stands in for the checkpoint (no GPU, no download): holds the current pose and votes for the next
    stage every plan, so a move walks through all five stages and ends back at READY. Tests the loop."""

    control_hz, nact, rtc = 15.0, 10, True

    def __init__(self, plan_s=0.0):
        self.plan_s, self.latency_s = plan_s, None

    def plan(self, images, state6, prompt, stage_i, wins, leftover=None, delay=0):
        assert images["wrist"].ndim == 3 and images["overhead"].ndim == 3 and len(state6) == 6
        assert prompt.startswith("Move the king from ")
        time.sleep(self.plan_s)
        self.latency_s = self.plan_s
        act = np.asarray(state6, float)
        raw = np.repeat(act[None, None, :], 50, axis=1)
        return raw, [act.copy() for _ in range(self.nact)], stage_after(stage_i, wins, True)
