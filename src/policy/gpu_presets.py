"""GPU detection and per-GPU training presets for the Colab notebooks (train_pi05.ipynb, train_pi05_extended.ipynb).

Colab Pro hands out whatever GPU is free (A100 80 GB / 40 GB, else an L4 with 24 GB, or a T4), whatever the notebook asked for.
`select()` maps the detected GPU to a preset that keeps the EFFECTIVE batch the same (32 = the paper's) and picks the precision and
the memory savers; `plan()` estimates wall time and compute units for the requested steps and stops when over budget.

Step times are ESTIMATES until measured (A100: from the 6,400-step `pi05_king_reach_v1` run, ~5.6 s/step at effective batch 32 with the
top 10 VLM layers trained; L4: ~3.5x slower by FLOPs; replace with the run's measured number: `record_run()` stores it next to the
checkpoints). Units per hour are Colab's published rates (A100 11.77, L4 4.82, T4 1.84).

  import gpu_presets as G
  gpu = G.detect(); P = G.select(gpu["name"], gpu["mem_mb"]); G.plan(P, steps=2000, budget_units=60)
"""
from __future__ import annotations

import json
import subprocess
import time
from pathlib import Path

EFFECTIVE_BATCH = 32

# name: batch x accum = EFFECTIVE_BATCH; step_s is an estimate (see module docstring); units_h = Colab compute units per hour
PRESETS = {
    "A100-80G": dict(batch=8, accum=4, dtype="bfloat16", grad_ckpt=True, train_vlm_top=10, workers=4, step_s=5.0, units_h=11.77, save_every=500),
    "A100-40G": dict(batch=8, accum=4, dtype="bfloat16", grad_ckpt=True, train_vlm_top=10, workers=4, step_s=5.6, units_h=11.77, save_every=400),
    "L4-24G": dict(batch=2, accum=16, dtype="bfloat16", grad_ckpt=True, train_vlm_top=6, workers=2, step_s=19.0, units_h=4.82, save_every=150),
    # a T4 has no bf16 and 16 GB: pi0.5 (3.3 B parameters) does not fit with an optimizer. Refused unless force=True.
    "T4-16G": dict(batch=1, accum=32, dtype="float16", grad_ckpt=True, train_vlm_top=2, workers=2, step_s=60.0, units_h=1.84, save_every=100, refuse=True),
}


def detect() -> dict:
    """{'name': nvidia-smi name, 'mem_mb': int, 'torch_name': ...}; name 'none' without a GPU."""
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=name,memory.total", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=30, check=True).stdout.strip().splitlines()[0]
        name, mem = [s.strip() for s in out.split(",")]
        res = {"name": name, "mem_mb": int(float(mem))}
    except Exception:  # noqa: BLE001
        res = {"name": "none", "mem_mb": 0}
    try:
        import torch
        res["torch_name"] = torch.cuda.get_device_name() if torch.cuda.is_available() else "none"
    except Exception:  # noqa: BLE001
        res["torch_name"] = "unavailable"
    return res


def key_for(name: str, mem_mb: int) -> str | None:
    """Preset key for an nvidia-smi name and memory in MiB, or None when the GPU is unknown."""
    n = name.upper()
    gb = mem_mb / 1024.0
    if "A100" in n or "H100" in n or "H200" in n or "B200" in n:
        return "A100-80G" if gb > 60 else "A100-40G"
    if "L4" in n.replace("-", " ").split() or n.endswith(" L4") or " L4" in n or n.startswith("NVIDIA L4"):
        return "L4-24G"
    if "G4" in n or "RTX PRO 6000" in n or "RTX 6000" in n:    # Colab's G4 = RTX PRO 6000 Blackwell (96 GB)
        return "A100-80G" if gb > 60 else "L4-24G"
    if "T4" in n:
        return "T4-16G"
    return None


def select(name: str, mem_mb: int, force: bool = False) -> dict:
    """The preset for a GPU (a copy, with 'key', 'gpu', 'effective_batch'). Raises RuntimeError for a GPU pi0.5 cannot train on."""
    key = key_for(name, mem_mb)
    if key is None:
        raise RuntimeError(f"unknown GPU {name!r} ({mem_mb} MiB): pick a preset by hand (gpu_presets.PRESETS) or use an A100/L4")
    p = dict(PRESETS[key])
    if p.get("refuse") and not force:
        raise RuntimeError(f"{name} ({mem_mb} MiB) cannot train pi0.5 (no bf16, 16 GB, would be ~{p['step_s']:.0f} s/step): Runtime > Change runtime type > A100 "
                           f"or L4, or call select(..., force=True) to try the {key} preset anyway")
    assert p["batch"] * p["accum"] == EFFECTIVE_BATCH, key
    p.update(key=key, gpu=name, mem_mb=mem_mb, effective_batch=EFFECTIVE_BATCH)
    return p


def plan(p: dict, steps: int, budget_units: float, eval_minutes: float = 30.0, overhead_minutes: float = 15.0) -> dict:
    """Estimated hours and compute units for `steps` on preset `p` (+ evals and setup); raises RuntimeError over budget."""
    hours = steps * p["step_s"] / 3600.0 + (eval_minutes + overhead_minutes) / 60.0
    units = hours * p["units_h"]
    est = dict(steps=steps, hours=round(hours, 2), units=round(units, 1), budget_units=budget_units, step_s=p["step_s"], units_h=p["units_h"], key=p["key"])
    print(f"{p['gpu']} -> preset {p['key']}: batch {p['batch']} x accum {p['accum']} = {p['effective_batch']}, {p['dtype']}, grad ckpt {p['grad_ckpt']}, "
          f"top {p['train_vlm_top']} VLM layers; ~{p['step_s']:.1f} s/step (estimate): {steps} steps ~ {hours:.1f} h ~ {units:.0f} units (budget {budget_units:g})")
    if units > budget_units:
        fit = int(max(0.0, (budget_units / p["units_h"] - (eval_minutes + overhead_minutes) / 60.0)) * 3600 / p["step_s"])
        raise RuntimeError(f"{steps} steps on {p['key']} need ~{units:.0f} compute units > budget {budget_units:g}. Use steps <= {fit}, or reconnect to a faster GPU.")
    return est


def record_run(drive_dir: str | Path, gpu: dict, preset: dict, est: dict, measured: dict | None = None):
    """Write run_meta.json next to the checkpoints (Drive): GPU, preset, estimate, and (when known) the measured step time and peak memory."""
    d = Path(drive_dir)
    d.mkdir(parents=True, exist_ok=True)
    meta = dict(time=time.strftime("%Y-%m-%d %H:%M:%S"), gpu=gpu, preset=preset, estimate=est, measured=measured)
    f = d / "run_meta.json"
    old = json.loads(f.read_text()) if f.exists() else []
    f.write_text(json.dumps(old + [meta], indent=1))
    return f
