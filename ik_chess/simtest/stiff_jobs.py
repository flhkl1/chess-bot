"""Job list to RE-MEASURE the sim grasp-height table under the stiff pad contact (#364: scene.STIFF_PAD_CONTACT at pad friction 0.8). PREPARED, NOT SUBMITTED: the user has not decided #364 (#217 holds).

    python -m simtest.stiff_jobs             # print the dibs commands (one job per set x type, coarse 3 mm grid, six forced jaw headings)
    python -m simtest.stiff_jobs --submit    # submit them (only after the user says yes to #364)
    python -m simtest.stiff_jobs --smoke     # print the one smoke job (kripner pawn, two heights, two headings)

Then, per result file: `python -m simtest.band_table OUT.json results...` (new section 'set@mu0.8' under the NEW contact: rebuild, not refine) and a 1 mm refinement of any best-effort height
(`--refine`). Each row carries ik_solves (planning cost; a height over 20x the sweep median is flagged and never picked) and trial_s. Grid ranges are the ones of the soft-contact sweeps (swept_mm of the current table)."""
import shlex
import subprocess
import sys
from pathlib import Path

PY = "/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python"
HEADINGS = "30,90,150,210,270,330"
OUT = Path.home() / ".cache" / "claude-scratch" / "grasp" / "stiff"
RANGES = {           # (tcp_lo, tcp_hi) mm per set x type, from the soft-contact sweeps
    "polyhaven_staunton": dict(bishop=(14, 50), king=(20, 56), knight=(8, 44), pawn=(8, 38), queen=(14, 50), rook=(14, 38)),
    "kripner": dict(bishop=(14, 50), king=(20, 56), knight=(8, 44), pawn=(8, 38), queen=(14, 50), rook=(14, 38)),
    "fide_c02": dict(bishop=(8, 32), king=(14, 38), knight=(6, 26), pawn=(6, 24), queen=(14, 42), rook=(10, 30)),
    "measured": dict(pawn=(9.5, 26)),
}
# Sizing from past runs (jobs 7155/7156: 6 heights x 6 headings, 2 directions, took 45-70 min on 1 busy CPU, peak RAM 0.9 GB): a 3 mm grid over ~30 mm = ~11 heights -> ~2 h; --mem 1.2G (peak + 25%), --time 2h30m.
MEM, TIME, STEP = "1200M", "2h30m", 3.0


def sweep_cmd(pset, typ, lo, hi, step, headings, out):
    return [PY, "-m", "simtest.band", "--set", pset, "--type", typ, "--arm", "long", "--jaw-yaws", headings, "--tcp-lo", str(lo), "--tcp-hi", str(hi), "--step", str(step),
            "--mu", "0.8", "--contact", "stiff", "--out", str(out)]


def jobs():
    for pset, rng in RANGES.items():
        for typ, (lo, hi) in rng.items():
            yield f"Re-measure the {pset} {typ} grasp heights with stiff pads at mu 0.8", sweep_cmd(pset, typ, lo, hi, STEP, HEADINGS, OUT / f"{pset}_{typ}.json")


def smoke():
    return "Smoke test: kripner pawn at two heights, stiff pads at mu 0.8", sweep_cmd("kripner", "pawn", 14, 17, 3.0, "90,150", OUT / "smoke_kripner_pawn.json")


def dibs_cmd(title, cmd, mem=MEM, time="2h30m"):
    return ["dibs", "submit", "--title", title, "--cpus", "1", "--mem", mem, "--time", time, "--", "env", "MUJOCO_GL=egl", "PYTHONPATH=", "IK_MJ_MEMORY=134217728", *cmd]          # the stiff contact needs a bigger MuJoCo arena (402 contacts at setup overflowed the default 26 MB, smoke job 7967)


def main(argv):
    OUT.mkdir(parents=True, exist_ok=True)
    items = [smoke()] if "--smoke" in argv else list(jobs())
    ids = [a.split("=", 1)[1].split(",") for a in argv if a.startswith("--replace-ids=")]          # --replace-ids=8343,8345,... : the queued job of each item, in job order, replaced in place
    for n, (title, cmd) in enumerate(items):
        d = dibs_cmd(title, cmd, time="20m" if "--smoke" in argv else TIME)
        if ids:
            d.insert(2, "--replace")
            d.insert(3, ids[0][n])
        if "--submit" in argv or "--submit-smoke" in argv or ids:
            print(subprocess.run(d, cwd=Path(__file__).resolve().parents[1], capture_output=True, text=True).stdout.strip())
        else:
            print(shlex.join(d))


if __name__ == "__main__":
    main(sys.argv[1:])
