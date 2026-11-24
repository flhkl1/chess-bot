"""Run (a shard of) the fast CI tier: every entry of ci/fast_tests.txt in its own pytest process (one entry's memory is freed before the next starts).

    python ci/run_fast.py [--shard I/N] [extra pytest args]

Entries are balanced greedily over N shards by the `# seconds` estimate on their line. Exit code 1 if any entry failed (pytest rc 5, "nothing collected", counts as a failure: a
renamed test must not silently drop out of CI)."""
import argparse
import os
import re
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
try:                       # the CI requirements install pytest-timeout; the team venv does not
    import pytest_timeout  # noqa: F401
    TIMEOUT = ["--timeout=600"]
except ImportError:
    if not os.environ.get("RUN_FAST_NO_TIMEOUT"):
        sys.exit("ci/run_fast.py: pytest-timeout is not installed in this interpreter (GitHub CI installs it from ci/requirements-ci.txt; local: `uv pip install --python <venv>/bin/python pytest-timeout`). "
                 "Refusing to run without the per-test timeout; set RUN_FAST_NO_TIMEOUT=1 to override knowingly.")
    TIMEOUT = []


def entries():
    out = []
    for line in (ROOT / "ci" / "fast_tests.txt").read_text().splitlines():
        m = re.match(r"^\s*([^#\s]\S*)\s*(?:#\s*([\d.]+))?", line)
        if m:
            out.append((m.group(1), float(m.group(2) or 30)))
    return out


def gate_ok(rcs):
    """The gate: every entry must exit 0. pytest rc 2 (collection/usage error), 4 (usage error) and 5 (nothing collected) are failures like any other: a test that cannot be collected must turn the shard red."""
    return all(rc == 0 for rc in rcs)


def shard(items, i, n):
    bins = [[0.0, []] for _ in range(n)]
    for e, s in sorted(items, key=lambda x: -x[1]):
        b = min(bins, key=lambda b: b[0])
        b[0] += s
        b[1].append(e)
    return sorted(bins[i][1])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--shard", default="0/1")
    a, extra = ap.parse_known_args()
    i, n = (int(x) for x in a.shard.split("/"))
    env = {**os.environ, "PYTHONPATH": ""}
    rows = []
    for e in shard(entries(), i, n):
        t0 = time.time()
        rc = subprocess.call([sys.executable, "-m", "pytest", e, "-q", "--no-header", "-p", "no:cacheprovider", *TIMEOUT, "-rfEx", *extra], cwd=ROOT, env=env)
        rows.append((e, rc, time.time() - t0))
    print(f"\n== fast tier shard {i}/{n} summary ==")
    for e, rc, s in rows:
        print(f"{'ok  ' if rc == 0 else 'FAIL'} rc={rc} {s:6.1f}s  {e}")
    print(f"total {sum(r[2] for r in rows):.0f}s")
    sys.exit(0 if gate_ok(r[1] for r in rows) else 1)


if __name__ == "__main__":
    main()
