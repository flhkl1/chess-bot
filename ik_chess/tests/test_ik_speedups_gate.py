"""Lossless gate for the two opt-in IK speedups (arm.py: IK_SOLVE_CACHE, IK_FAST_FK): the same game and the same matrix cells played in fresh interpreters with both OFF and both ON (concurrently, same
machine, same BLAS) must give bit-identical results: the SHA-256 of the whole commanded joint stream, the per-ply results, and every CaseResult field (violations, metrics, stream digest). Wall times of each
run go to $OUT_DIR/ik_speedups_times.json (speed is reported, not asserted). Run on GitHub (ci-run.yml); compare only runs of the same platform."""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
GAME = "e2e4,e7e5,g1f3,b8c6,f1c4,f8c5,e1g1,d7d6,f3e5,c6e5"      # a quiet opening with a castle (O-O) and a capture
TIMES = {}


def _run_pair(args, label):
    procs = {}
    for flag in ("0", "1"):
        env = {**os.environ, "IK_SOLVE_CACHE": flag, "IK_FAST_FK": flag, "PYTHONPATH": "", "PYTHONHASHSEED": "0"}
        procs[flag] = (subprocess.Popen([sys.executable, *args], cwd=ROOT, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True), time.time())
    import threading
    res = {}

    def wait(flag, p, t0):                                   # each run's own wall time, not the order the parent collects them in
        so, se = p.communicate(timeout=3000)
        res[flag] = (so, se, p.returncode, round(time.time() - t0, 1))
    ths = [threading.Thread(target=wait, args=(f, p, t0)) for f, (p, t0) in procs.items()]
    [t.start() for t in ths]
    [t.join() for t in ths]
    out = {}
    for flag, (so, se, rc, secs) in res.items():
        assert rc == 0, se[-2000:]
        out[flag] = json.loads(so.strip().splitlines()[-1])
        TIMES[f"{label}_flags_{flag}_s"] = secs
    outdir = Path(os.environ.get("OUT_DIR", "out"))
    outdir.mkdir(parents=True, exist_ok=True)
    (outdir / "ik_speedups_times.json").write_text(json.dumps(TIMES, indent=1))
    print(json.dumps(TIMES))
    return out["0"], out["1"]


def test_the_ten_ply_game_digest_is_bit_identical_with_the_speedups_on():
    a, b = _run_pair(["-m", "simtest.digest", "--moves", GAME, "--seed", "9"], "game10")
    assert a["ticks"] > 100, a                    # (a ply that fails on this platform is fine here: the gate is that both runs fail or pass identically, the plies compared below include ok)
    assert a["plies"] == b["plies"], (a["plies"], b["plies"])
    assert a["digest"] == b["digest"], f"the commanded stream differs with the speedups on ({a['ticks']} vs {b['ticks']} ticks)"


def test_six_matrix_cells_give_bit_identical_records_with_the_speedups_on():
    a, b = _run_pair(["-m", "simtest.gate_cells"], "cells")
    assert a == b, [(x["cell"], x["move"]) for x, y in zip(a, b) if x != y]
