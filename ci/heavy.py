"""Heavy tier: the full test suites plus a few sim games, run through the dibs job queue, with a report.

    python ci/heavy.py run   --out results/heavy/2026-11-22 [--python PY] [--seed 7] [--priority 4]
    python ci/heavy.py report --out results/heavy/2026-11-22      # (re)build report.md from what is there

`run` submits one dibs job per test file (each sized from the measured peaks in ci/mem_budget.json,
default 4G) and one per sim game, waits for all of them, then writes `<out>/report.md` and
`<out>/heavy.json`. Run it from a plain terminal or tmux, not as a dibs job itself (it only submits and
waits; it holds almost no RAM). Exit code 1 when anything failed. See ci/README.md for the nightly recipe.
"""
import argparse
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DIRS = ["ik_chess/tests", "ik_chess/real/tests", "tests"]
GAMES = [  # (name, pgn, extra play_game.py args, est minutes, RAM)
    ("castle_kingside", "games/castle_kingside.pgn", ["--arm", "long", "--max-plies", "12"], 25, "4G"),
    ("castle_queenside", "games/castle_queenside.pgn", ["--arm", "long", "--max-plies", "12"], 25, "4G"),
    ("extended_opening", "games/castle_kingside.pgn", ["--arm", "extended", "--max-plies", "8"], 20, "4G"),
]


def budget():
    p = ROOT / "ci" / "mem_budget.json"
    return json.loads(p.read_text()) if p.exists() else {}


def allowed_skips():
    """Files whose tests may skip (ci/allowed_skips.txt, `<path>  # why`): environment-conditional skips that are intended. Any other file that reports a skipped test fails the heavy tier (#382)."""
    p = ROOT / "ci" / "allowed_skips.txt"
    out = set()
    for line in (p.read_text().splitlines() if p.exists() else []):
        m = re.match(r"^\s*([^#\s]\S*)", line)
        if m:
            out.add(m.group(1))
    return out


def unexpected_skips(rows, allowed):
    """The files of `rows` (profile_files results) that report skipped tests and are not on the allowlist. A gate that only reads the exit code counted '10 passed, 2 skipped' as green (#382). Pure function (unit-tested)."""
    return sorted(r["file"] for r in rows if r.get("skipped") and r["file"] not in allowed)


def minutes(est):
    """'51m' / '2h' / '1h30m' -> minutes."""
    m = re.fullmatch(r"(?:(\d+)h)?(?:(\d+)m)?", est.strip())
    if not m or not any(m.groups()):
        raise ValueError(f"bad dibs estimate {est!r}")
    return int(m.group(1) or 0) * 60 + int(m.group(2) or 0)


def file_timeout(f):
    """Kill timeout (s) for one test file: twice its dibs estimate, never below 3000 s. A flat 3000 s killed test_known_failures (#208)."""
    return max(3000, 2 * 60 * minutes(budget().get(f, {}).get("est", "10m")))


def dibs_submit(name, mem, est, cmd, out_file, cpus=1, priority=4):
    r = subprocess.run(["dibs", "submit", "--cpus", str(cpus), "--mem", mem, "--time", est, "--priority", str(priority),
                        "--name", name, "-o", str(out_file), "--", *cmd], capture_output=True, text=True, cwd=ROOT)
    m = re.search(r"Job (\d+)", r.stdout)
    if not m:
        raise SystemExit(f"dibs submit failed for {name}: {r.stdout}{r.stderr}")
    return int(m.group(1))


def run(a):
    out = Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    env = ["env", "MUJOCO_GL=" + os.environ.get("MUJOCO_GL", "egl"), "PYTHONPATH=", "PYTHONHASHSEED=0", "SIMTESTS_HEAVY=1"]
    if os.environ.get("IK_SOLVER"):             # run the whole tier with a chosen IK solver (numba gate, #367); the dibs job would not otherwise see it
        env.append("IK_SOLVER=" + os.environ["IK_SOLVER"])
    bud = budget()
    jobs = []
    files = sorted(str(p.relative_to(ROOT)) for d in DIRS for p in (ROOT / d).glob("test_*.py"))
    if a.only:                                  # re-run just these files (a comma-separated list, or @path to a file with one path per line); no games
        want = set(Path(a.only[1:]).read_text().split()) if a.only.startswith("@") else set(a.only.split(","))
        files = [f for f in files if f in want]
    for f in files:
        tag = f.replace("/", "__")[:-3]
        mem = bud.get(f, {}).get("mem", "4G")
        cmd = [*env, a.python, "ci/profile_files.py", str(out / f"{tag}.json"), "--python", a.python, "--timeout", str(file_timeout(f)), f]
        jobs.append(dict(kind="tests", name=f, tag=tag, result=out / f"{tag}.json", log=out / f"{tag}.log",
                         id=dibs_submit("heavy-" + tag[-40:], mem, bud.get(f, {}).get("est", "10m"), cmd, out / f"{tag}.log", priority=a.priority)))
    for name, pgn, extra, est, mem in ([] if a.only else GAMES):
        pre = out / f"game_{name}"
        cmd = [*env, a.python, "ik_chess/scripts/play_game.py", "--pgn", f"ik_chess/{pgn}", "--out-prefix", str(pre),
               "--seed", str(a.seed), *extra]
        jobs.append(dict(kind="game", name=name, tag=f"game_{name}", result=Path(str(pre) + "_log.json"), log=out / f"game_{name}.log", expected=expected_plies(ROOT / "ik_chess" / pgn, extra),
                         id=dibs_submit("heavy-game-" + name, mem, f"{est}m", cmd, out / f"game_{name}.log", priority=a.priority)))
    (out / "jobs.json").write_text(json.dumps([{k: str(v) for k, v in j.items()} for j in jobs], indent=1))
    print(f"submitted {len(jobs)} jobs; waiting", flush=True)
    for j in jobs:
        subprocess.run(["dibs", "wait", str(j["id"])], capture_output=True)
    report(a)


def expected_plies(pgn_path, extra):
    """Plies the game must play: --max-plies, capped by the PGN's own length (None when neither is known)."""
    cap = None
    if "--max-plies" in extra:
        cap = int(extra[extra.index("--max-plies") + 1])
    try:
        import chess.pgn
        with open(pgn_path) as f:
            n = len(list(chess.pgn.read_game(f).mainline_moves()))
        cap = n if cap is None else min(cap, n)
    except Exception:
        pass
    return cap


def _game_row(j):
    try:
        d = json.loads(Path(j["result"]).read_text())
    except Exception as e:
        return dict(name=j["name"], ok=False, note=f"no result ({e.__class__.__name__}); see {j['log']}")
    plies = d.get("plies", [])
    bad = [p for p in plies if not p.get("ok", True)]
    exp = j.get("expected")
    exp = int(exp) if exp not in (None, "", "None") else None
    note = "; ".join(f"{p.get('uci')} {p.get('phase')}: {p.get('why')}" for p in bad[:5])
    short = exp is not None and len(plies) < exp            # the log only holds the plies that COMPLETED: an early stop must not read as a pass
    if short:
        note = (note + "; " if note else "") + f"stopped early: {len(plies)} of {exp} plies played (the next ply is the failure, see {j['log']})"
    return dict(name=j["name"], ok=not bad and bool(plies) and not short, plies=len(plies), expected=exp, note=note)


def report(a):
    out = Path(a.out).resolve()
    jobs = json.loads((out / "jobs.json").read_text())
    rows, games, failed = [], [], []
    for j in jobs:
        if j["kind"] == "game":
            g = _game_row(j)
            games.append(g)
            if not g["ok"]:
                failed.append(j["name"])
            continue
        try:
            r = json.loads(Path(j["result"]).read_text())[0]
        except Exception:
            r = dict(file=j["name"], rc="no result", seconds=None, peak_rss_gb=None, tail=[f"see {j['log']}"])
        rows.append(r)
        if r["rc"] != 0:
            failed.append(r["file"])
    bad_skips = unexpected_skips(rows, allowed_skips())
    failed += [f"{f} (unexpected skips)" for f in bad_skips if f not in failed]
    L = [f"# Heavy tier report {out.name}", "", f"Files: {len(rows)}, failed: {len([r for r in rows if r['rc'] != 0])}; games: {len(games)}, failed: {len([g for g in games if not g['ok']])}.", "",
         "| test file | rc | skipped | seconds | peak RSS GB | last line |", "|---|---|---|---|---|---|"]
    for r in rows:
        L.append(f"| {r['file']} | {r['rc']} | {r.get('skipped', '')}{' UNEXPECTED' if r['file'] in bad_skips else ''} | {r['seconds']} | {r['peak_rss_gb']} | {(r['tail'] or [''])[-1][:90]} |")
    L += ["", "## Sim games", "", "| game | ok | plies (played / expected) | failures |", "|---|---|---|---|"]
    for g in games:
        L.append(f"| {g['name']} | {g['ok']} | {g.get('plies', '')} / {g.get('expected', '')} | {g['note']} |")
    (out / "report.md").write_text("\n".join(L) + "\n")
    (out / "heavy.json").write_text(json.dumps(dict(files=rows, games=games, failed=failed), indent=1))
    print("\n".join(L))
    sys.exit(1 if failed else 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["run", "report"])
    ap.add_argument("--out", required=True)
    ap.add_argument("--python", default=sys.executable)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--priority", type=int, default=4)
    ap.add_argument("--only", default="", help="run only these test files (comma-separated, or @file with one path per line) and no games")
    a = ap.parse_args()
    run(a) if a.cmd == "run" else report(a)


if __name__ == "__main__":
    main()
