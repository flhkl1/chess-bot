#!/usr/bin/env python3
"""Local CI: run the fast tier (the 4 shards of .github/workflows/tests.yml) for one commit through dibs and post the commit status `local/fast-tier`.

    tools/ci/local_fast_tier.sh <sha|ref> [--force]

* resolves the sha (fetching origin if needed); skips it when it already has a FINAL `local/fast-tier` status (success/failure/error), or a pending one younger than 3 h (--force overrides)
* checks the commit out in a throwaway detached worktree under ~/.cache/claude-scratch/localci (sparse, like the CI checkout) and removes it afterwards
* submits `ci/run_fast.py --shard i/N` as N dibs jobs (N from that commit's tests.yml; 3 GB each (`ci/shard_mem.json` per shard; LOCALCI_MEM overrides all; measured peaks 1.3-2.5 GB; test_session peaks 4.2 GB, give it more)), waits for them, copies the logs to ~/.cache/claude-scratch/localci/logs/<sha12>/
* each shard asks for 1 CPU (`LOCALCI_CPUS`) and a `--time` from the measured runtimes (`ci/shard_time.json` in the commit, else DEFAULT_SHARD_TIME: 45m for shard 1, 40m for shard 3, 30m for the rest; `LOCALCI_TIME` overrides all): dibs plans other jobs around that time. dibs's own warnings (`dibs: ...` lines, stderr) from submit and wait are kept in <logs>/runner.log and printed
* posts the status pending (with the job ids) then success / failure via `gh api repos/flhkl1/chess-bot/statuses/<sha>`
No daemon: run it by hand, or from the nightly script, once per commit. Exit code 0 only when all shards pass."""
import argparse
import datetime as dt
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

REPO = "flhkl1/chess-bot"
CONTEXT = "local/fast-tier"
BASE = Path.home() / ".cache" / "claude-scratch" / "localci"
SPARSE = ["/ik_chess/", "/src/", "/tests/", "/calib/", "/ci/", "/tools/", "/conftest.py", "/pyproject.toml", "/hardware/so101_long_print/", "/hardware/simul_rail/", "/dataset/tools/", "/docs/act_teleop/", "/docs/LEGACY_NAMES.md", "/results/pieces/reader2/", "/results/structural/"]   # ANCHORED: an unanchored "ik_chess" also matched results/ik_chess (610 MB of the 940 MB checkout)
HERE = Path(__file__).resolve().parents[2]
PY = os.environ.get("LOCALCI_PYTHON", "/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python")


def sh(*a, cwd=None, check=True):
    r = subprocess.run(a, cwd=cwd, capture_output=True, text=True)
    if check and r.returncode:
        raise SystemExit(f"{' '.join(a)}\n{r.stdout}{r.stderr}")
    return r


def resolve(ref):
    r = sh("git", "rev-parse", "--verify", f"{ref}^{{commit}}", cwd=HERE, check=False)
    if r.returncode:
        sh("git", "fetch", "-q", "origin", cwd=HERE)
        r = sh("git", "rev-parse", "--verify", f"origin/{ref}^{{commit}}", cwd=HERE, check=False)
        if r.returncode:
            r = sh("git", "rev-parse", "--verify", f"{ref}^{{commit}}", cwd=HERE)
    return r.stdout.strip()


def existing_status(sha):
    r = sh("gh", "api", f"repos/{REPO}/commits/{sha}/statuses", check=False)
    if r.returncode:
        return None
    for s in json.loads(r.stdout):                                   # newest first
        if s["context"] == CONTEXT:
            return s
    return None


def post(sha, state, desc):
    sh("gh", "api", f"repos/{REPO}/statuses/{sha}", "-f", f"state={state}", "-f", f"context={CONTEXT}", "-f", f"description={desc[:138]}", check=False)
    print(f"[{CONTEXT}] {state}: {desc}", flush=True)


def shard_mem(mem_map, i, env=None):
    """RAM for shard i: LOCALCI_MEM overrides everything; else the commit's ci/shard_mem.json entry for that shard, else its "default", else 3G (so only test_session's shard asks for 5G). Pure function (unit-tested)."""
    env = os.environ if env is None else env
    return env.get("LOCALCI_MEM") or mem_map.get(str(i), mem_map.get("default", "3G"))


DEFAULT_SHARD_TIME = {"default": "30m", "1": "45m", "3": "40m"}     # measured 2026-12-03 over 6 h of gates: s0 13-28 min (median 21), s1 11-44 (26), s2 11-28 (18), s3 17-36 (26), s4 14-32 (23); update with `dibs show <job>` of the last runs


def shard_time(time_map, i, env=None):
    """--time for shard i (dibs plans other jobs around it, so an overrun delays everyone): LOCALCI_TIME overrides everything; else the commit's ci/shard_time.json entry for that shard, else its "default", else 30m. Pure function (unit-tested)."""
    env = os.environ if env is None else env
    tm = {**DEFAULT_SHARD_TIME, **time_map}
    return env.get("LOCALCI_TIME") or tm.get(str(i), tm["default"])


def shard_cpus(env=None):
    """--cpus for a shard: the shards average 1.0 CPU, so 1 (LOCALCI_CPUS overrides). Pure function (unit-tested)."""
    env = os.environ if env is None else env
    return env.get("LOCALCI_CPUS") or "1"


def keep_dibs_output(r, logfile, what):
    """dibs warns on stderr and with `dibs: ...` lines on stdout (job overran its estimate, disk low, ...). Keep every such line in the runner's log and print it, so whoever reads CI output sees it (#dibs maintainer request 2026-12-03). Returns the lines kept."""
    lines = [l for l in (r.stdout or "").splitlines() if l.startswith("dibs:")] + [l for l in (r.stderr or "").splitlines() if l.strip()]
    if lines:
        with open(logfile, "a") as f:
            f.write("\n".join(f"[{what}] {l}" for l in lines) + "\n")
        for l in lines:
            print(f"[{what}] {l}", flush=True)
    return lines


DOC_EXT = (".md", ".txt", ".png", ".jpg", ".jpeg", ".gif", ".svg", ".webp", ".pdf")


def docs_only(paths):
    """True when the diff touches ONLY docs or data: `.beads/**`, any `*.md`, and text or images under `docs/`. A code file anywhere, a `.py`/`.sh`/`.json`... under docs/, or an empty diff is NOT docs-only
    (the full gate runs). Pure function (unit-tested)."""
    paths = [p for p in paths if p.strip()]
    if not paths:
        return False

    def ok(p):
        low = p.lower()
        return p.startswith(".beads/") or low.endswith(".md") or (p.startswith("docs/") and low.endswith(DOC_EXT))
    return all(ok(p) for p in paths)


class DibsUnavailable(Exception):
    pass


def active_shas(run=None):
    """Short shas (8 hex) of commits with a QUEUED or RUNNING local-CI dibs job (`localci-<sha8>-s<i>`), from `dibs queue --json` (NOT --all: that lists everything finished in the last day, so every recent gate would look
    active and its checkout would never be removed). Raises DibsUnavailable on a non-zero exit, output that is not the expected JSON, or missing keys: the caller must then clean NOTHING (failing open would delete the
    checkouts of running gates)."""
    r = (run or subprocess.run)(["dibs", "queue", "--json"], capture_output=True, text=True)
    if r.returncode != 0:
        raise DibsUnavailable(f"dibs queue --json exited {r.returncode}: {(r.stderr or '')[:100]}")
    try:
        jobs = json.loads(r.stdout)["jobs"]
        names = [j["name"] for j in jobs if j["state"] in ("queued", "running")]
    except (ValueError, KeyError, TypeError) as e:
        raise DibsUnavailable(f"unexpected dibs queue output: {type(e).__name__}: {e}")
    return set(re.findall(r"localci-([0-9a-f]{8})-s\d", " ".join(names)))


def stale_dirs(base, active, min_age_s=900, now=None):
    """Throwaway checkouts under `base` that no queued or running job needs: left behind by a runner that was killed (laptop sleep, Ctrl-C, crash). Directories younger than `min_age_s` are spared: a
    concurrent run is still between its checkout and its dibs submit and has no job yet. Pure function (unit-tested)."""
    import time
    base = Path(base)
    if not base.exists():
        return []
    now = time.time() if now is None else now
    return sorted(d for d in base.iterdir() if d.is_dir() and d.name != "logs" and d.name[:8] not in active and now - d.stat().st_mtime > min_age_s)


MAX_CHECKOUT_MB = 450


def checkout_mb(wt):
    """Size of a gate checkout's files in MB (the .git file is a pointer; the object store is shared)."""
    return sum(f.stat().st_size for f in Path(wt).rglob("*") if f.is_file() and not f.is_symlink()) // 1_000_000


def live_checkouts(base=BASE):
    return [d for d in base.iterdir() if d.is_dir() and d.name != "logs"] if base.exists() else []


def wait_for_slot(base=BASE, limit=None, poll=60, sleep=None, exclude=None):
    """Block until fewer than `limit` (LOCALCI_MAX_CHECKOUTS, default 2) gate checkouts exist, so a burst of gates cannot fill the disk; the rest queue here. `exclude` is this gate's own directory."""
    import time
    limit = int(os.environ.get("LOCALCI_MAX_CHECKOUTS", "2")) if limit is None else limit
    n = 0
    while len([d for d in live_checkouts(base) if d != exclude]) >= limit:
        (sleep or time.sleep)(poll)
        n += 1
    return n


def cleanup_stale(base=BASE, active=None, repo=HERE):
    """Remove stale throwaway worktrees (~930 MB each) and prune. Returns the removed paths. Logs are never touched."""
    removed = []
    if active is None:
        try:
            active = active_shas()
        except DibsUnavailable as e:
            print(f"cleanup skipped (cannot tell which checkouts running jobs need): {e}", flush=True)
            return removed
    for d in stale_dirs(base, active):
        sh("git", "worktree", "remove", "--force", str(d), cwd=repo, check=False)
        shutil.rmtree(d, ignore_errors=True)
        removed.append(str(d))
    sh("git", "worktree", "prune", cwd=repo, check=False)
    return removed


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ref")
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--force-full", action="store_true", help="run the full gate even for a docs/data-only diff")
    a = ap.parse_args()
    gone = cleanup_stale()
    if gone:
        print(f"removed {len(gone)} stale throwaway checkout(s): {', '.join(Path(g).name for g in gone)}", flush=True)
    sha = resolve(a.ref)
    short = sha[:12]
    changed = sh("git", "diff", "--name-only", f"origin/main...{sha}", cwd=HERE, check=False).stdout.split("\n")
    if docs_only(changed) and not a.force_full:
        post(sha, "success", "docs/data only: no code changed, tests skipped")
        return 0
    st = existing_status(sha)
    if st and not a.force:
        age = dt.datetime.now(dt.timezone.utc) - dt.datetime.fromisoformat(st["updated_at"].replace("Z", "+00:00"))
        if st["state"] != "pending" or age < dt.timedelta(hours=3):
            print(f"{short}: already has {CONTEXT} = {st['state']} ({st['description']}); skipping (--force to rerun)")
            return 0
    wt = BASE / short
    logs = BASE / "logs" / short
    logs.mkdir(parents=True, exist_ok=True)
    post(sha, "pending", "starting: checking out and submitting the dibs shards")
    ids = []
    try:
        BASE.mkdir(parents=True, exist_ok=True)
        wait_for_slot(exclude=wt)
        if wt.exists():
            sh("git", "worktree", "remove", "--force", str(wt), cwd=HERE, check=False)
            shutil.rmtree(wt, ignore_errors=True)
        sh("git", "worktree", "add", "--no-checkout", "--detach", str(wt), sha, cwd=HERE)
        sh("git", "sparse-checkout", "set", "--no-cone", *SPARSE, cwd=wt)
        sh("git", "checkout", "-q", cwd=wt)
        mb = checkout_mb(wt)
        if mb > MAX_CHECKOUT_MB:                                                   # a pattern that is too wide filled the disk once (940 MB)
            post(sha, "error", f"gate checkout is {mb} MB (> {MAX_CHECKOUT_MB}): a SPARSE pattern matches too much")
            return 2
        if not (wt / "ci" / "run_fast.py").exists():
            post(sha, "error", "no ci/run_fast.py at this commit (the fast tier is not on this branch yet)")
            return 2
        m = re.search(r"shard:\s*\[([0-9,\s]+)\]", sh("git", "show", f"{sha}:.github/workflows/tests.yml", cwd=HERE, check=False).stdout)
        SHARDS = len(m.group(1).split(",")) if m else 4                     # the shard count of THAT commit's workflow
        shutil.copy(HERE / "ci" / "run_fast.py", wt / "ci" / "run_fast.py")      # this tool's runner (no --timeout without pytest-timeout); the entries still come from the commit's ci/fast_tests.txt
        mm = wt / "ci" / "shard_mem.json"                                          # per-shard RAM, e.g. {"default": "3G", "4": "5G"}; the commit's own file, else 3G
        mem_map = json.loads(mm.read_text()) if mm.exists() else {}
        tt = wt / "ci" / "shard_time.json"                                         # per-shard --time, e.g. {"default": "30m", "1": "45m"}; the commit's own file, else this tool's defaults
        time_map = json.loads(tt.read_text()) if tt.exists() else {}
        for i in range(SHARDS):
            log = logs / f"shard{i}.log"
            r = sh("dibs", "submit", "--cpus", shard_cpus(), "--mem", shard_mem(mem_map, i), "--time", shard_time(time_map, i), "--priority", os.environ.get("LOCALCI_PRIORITY", "9"), "--name", f"localci-{short[:8]}-s{i}", "-o", str(log), "--", "env",
                   "MUJOCO_GL=egl", "PYTHONPATH=", "PYTHONHASHSEED=0", PY, "ci/run_fast.py", "--shard", f"{i}/{SHARDS}", cwd=wt)
            keep_dibs_output(r, logs / "runner.log", f"dibs submit s{i}")
            ids.append(int(re.search(r"Job (\d+)", r.stdout).group(1)))
        post(sha, "pending", f"running {SHARDS} shards as dibs jobs {','.join(map(str, ids))}")
        rcs = []
        for j in ids:
            rw = sh("dibs", "wait", str(j), check=False)
            keep_dibs_output(rw, logs / "runner.log", f"dibs wait {j}")
            rcs.append(rw.returncode)
        ok = all(rc == 0 for rc in rcs)
        bad = [i for i, rc in enumerate(rcs) if rc]
        post(sha, "success" if ok else "failure", f"{'all shards pass' if ok else 'shards ' + ','.join(map(str, bad)) + ' FAILED'}; dibs jobs {','.join(map(str, ids))}; logs {logs}")
        return 0 if ok else 1
    except BaseException as e:                         # never leave a status pending forever
        if not isinstance(e, SystemExit) or e.code not in (0, None):
            post(sha, "error", f"local runner crashed: {str(e)[:90]}")
        raise
    finally:
        sh("git", "worktree", "remove", "--force", str(wt), cwd=HERE, check=False)
        shutil.rmtree(wt, ignore_errors=True)
        sh("git", "worktree", "prune", cwd=HERE, check=False)


if __name__ == "__main__":
    sys.exit(main())
