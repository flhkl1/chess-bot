"""Run each test file in its own pytest process; record wall time, peak RSS and the outcome line.

    python ci/profile_files.py OUT.json [--timeout 1500] [files...]

Peak RSS comes from wait4's rusage (the child's high-water mark, kilobytes on Linux), so it
includes everything the pytest process allocated. With no files, every test file in the three
test directories is run. Heavy: run it through dibs (see ci/README.md).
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


def main():
    import resource
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--timeout", type=int, default=1500)
    ap.add_argument("--python", default=sys.executable)
    ap.add_argument("files", nargs="*")
    a, extra = ap.parse_known_args()
    files = a.files or sorted(str(p.relative_to(ROOT)) for d in DIRS for p in (ROOT / d).glob("test_*.py"))
    res = []
    for f in files:
        # each file in a fresh python that reports its own peak RSS at exit through a tiny wrapper
        wrapper = ("import resource,sys,pytest;rc=pytest.main(sys.argv[1:]);"
                   "print('PEAK_RSS_KB',resource.getrusage(resource.RUSAGE_SELF).ru_maxrss);sys.exit(rc)")
        t0 = time.time()
        p = subprocess.Popen([a.python, "-c", wrapper, f, "-q", "--no-header", "-p", "no:cacheprovider", *extra],
                             cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                             env={**os.environ, "PYTHONPATH": ""})
        try:
            out, _ = p.communicate(timeout=a.timeout)
            rc = p.returncode
        except subprocess.TimeoutExpired:
            p.kill()
            out, _ = p.communicate()
            rc = "timeout"
        peak = next((int(l.split()[1]) for l in out.splitlines() if l.startswith("PEAK_RSS_KB")), None)
        last = [l for l in out.splitlines() if l.strip()][-40 if rc != 0 else -3:]
        skipped = sum(int(n) for n in re.findall(r"(\d+) skipped", "\n".join(out.splitlines()[-6:])))      # the summary line, e.g. '10 passed, 2 skipped in 120s'
        r = dict(file=f, rc=rc, seconds=round(time.time() - t0, 1), skipped=skipped,
                 peak_rss_gb=None if peak is None else round(peak / 1e6, 2), tail=last)
        res.append(r)
        print(f"{f:55s} rc={rc!s:7s} {r['seconds']:7.1f}s peak={r['peak_rss_gb']} GB | {last[-1] if last else ''}", flush=True)
        if rc not in (0, 5):
            print("\n".join("    | " + l for l in last), flush=True)
        Path(a.out).write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
