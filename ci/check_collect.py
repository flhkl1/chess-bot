#!/usr/bin/env python3
"""Collect (never run) every test file of the fast and the slow tier and fail on any collection error (#384).

    python ci/check_collect.py [--python PY]

A slow-tier file that cannot be imported (test_pad_friction_hold.py imported `_e7e5`, which #319 removed) was invisible to every gate for three days: the fast tier never touches slow-tier
files. `pytest --collect-only` over all of them takes about 15 s and no simulation. Files that are known to fail collection are listed in ci/known_collect_failures.txt (`<path>  # #issue why`);
a known failure is reported but does not fail the check, and a listed file that now collects fails it (remove the line). The `hardware` tier is not collected (it needs the real arm's libraries).
Exit code 0 only when every collection error is on the known list."""
import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def tier_files(root=ROOT):
    """Every test file of the fast tier (ci/fast_tests.txt) and the slow tier (ci/test_tiers.txt, tier `slow`), in list order, without duplicates."""
    out = []
    for line in (root / "ci" / "fast_tests.txt").read_text().splitlines():
        m = re.match(r"^\s*([^#\s]\S*)", line)
        if m:
            out.append(m.group(1).split("::")[0])          # an entry may be a node id (file::test[param])
    for line in (root / "ci" / "test_tiers.txt").read_text().splitlines():
        m = re.match(r"^\s*([^#\s]\S*)\s+(\S+)", line)
        if m and m.group(2) == "slow":
            out.append(m.group(1))
    return list(dict.fromkeys(out))


def known_failures(root=ROOT):
    p = root / "ci" / "known_collect_failures.txt"
    if not p.exists():
        return {}
    out = {}
    for line in p.read_text().splitlines():
        m = re.match(r"^\s*([^#\s]\S*)\s*(?:#\s*(.*))?$", line)
        if m:
            out[m.group(1)] = m.group(2) or ""
    return out


def collection_errors(output):
    """The test files pytest reports as failing at collection, from `pytest --collect-only -q` output (`ERROR <path>` summary lines and `ERROR collecting <path>` headers)."""
    return sorted(set(re.findall(r"ERROR(?: collecting)? (\S+\.py)", output)))


def judge(errors, known, files):
    """-> (unexpected collection errors, known failures that now collect). Pure function (unit-tested)."""
    errors = set(errors)
    unexpected = sorted(e for e in errors if e not in known)
    stale = sorted(k for k in known if k in files and k not in errors)
    return unexpected, stale


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--python", default=sys.executable)
    a = ap.parse_args()
    files = tier_files()
    missing = [f for f in files if not (ROOT / f).exists()]
    env = {**os.environ, "PYTHONPATH": "", "MUJOCO_GL": os.environ.get("MUJOCO_GL", "osmesa")}
    r = subprocess.run([a.python, "-m", "pytest", "--collect-only", "-q", "--no-header", "-p", "no:cacheprovider", *[f for f in files if f not in missing]], cwd=ROOT, env=env, capture_output=True, text=True)
    errors = collection_errors(r.stdout + r.stderr)
    if r.returncode not in (0, 2) and not errors:
        print(r.stdout[-3000:], r.stderr[-3000:])
        sys.exit(f"ci/check_collect.py: pytest --collect-only exited {r.returncode} with no collection error to name")
    known = known_failures()
    unexpected, stale = judge(errors, known, files)
    for e in sorted(set(errors) & set(known)):
        print(f"known collection failure (not failing the check): {e}  # {known[e]}")
    for f in missing:
        print(f"MISSING test file listed in a tier: {f}")
    for e in unexpected:
        print(f"COLLECTION ERROR: {e}")
    for s in stale:
        print(f"STALE known failure (it collects now; remove it from ci/known_collect_failures.txt): {s}")
    if unexpected or stale or missing:
        print(r.stdout[-4000:])
        sys.exit(1)
    print(f"ok: {len(files)} test files collect ({len(set(errors) & set(known))} known failure(s))")


if __name__ == "__main__":
    main()
