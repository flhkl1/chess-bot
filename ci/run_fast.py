"""Run the fast CI tier: every path in ci/fast_tests.txt, one pytest process per top-level entry
(so one file's memory is freed before the next starts), a per-test timeout, and a summary."""
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def entries():
    for line in (ROOT / "ci" / "fast_tests.txt").read_text().splitlines():
        line = line.split("#")[0].strip()
        if line:
            yield line


def main():
    env = {**os.environ, "PYTHONPATH": ""}
    rows, failed = [], False
    for e in entries():
        t0 = time.time()
        rc = subprocess.call([sys.executable, "-m", "pytest", e, "-q", "--no-header", "-p", "no:cacheprovider",
                              "--timeout=300", "-rfEs", *sys.argv[1:]], cwd=ROOT, env=env)
        rows.append((e, rc, time.time() - t0))
        failed |= rc not in (0, 5)
    print("\n== fast tier summary ==")
    for e, rc, s in rows:
        print(f"{'ok  ' if rc in (0, 5) else 'FAIL'} {s:7.1f}s  {e}")
    print(f"total {sum(r[2] for r in rows):.0f}s")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
