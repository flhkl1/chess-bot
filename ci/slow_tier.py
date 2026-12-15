"""Slow tier on GitHub (#563): plan the matrix, summarise the junit files, compare two runs.

    python ci/slow_tier.py plan [--only SUBSTR] [--shards 12]       # JSON shard matrix for .github/workflows/slow.yml, from ci/test_tiers.txt (+ ci/slow_durations.json)
    python ci/slow_tier.py run-shard --files JSON [--out out]       # the files of one shard, one pytest + junit each
    python ci/slow_tier.py summarize ART_DIR OUT_DIR [--sha SHA]    # per-file table (summary.md) + per-test outcomes (results.json)
    python ci/slow_tier.py durations RESULTS.json > ci/slow_durations.json   # rebalance the shards from a run
    python ci/slow_tier.py compare OLD.json NEW.json                # NEW failures / FIXED tests / files that changed state

The matrix is generated from `ci/test_tiers.txt` (tier `slow`), so a new slow file is picked up without editing the workflow.
Pure standard library: no MuJoCo, runs in well under a second.
"""
import argparse
import glob
import json
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# Slow files that heavy.yml already runs (as its own matrix of cells / two fresh interpreters), so the slow tier does not run them a second time.
RUN_BY_HEAVY = {
    "ik_chess/tests/test_matrix_smoke.py": "heavy.yml matrix (5 cells x 2 servo modes)",
    "ik_chess/tests/test_determinism.py": "heavy.yml determinism",
}
SHARDS = 12  # at most 12 jobs for the whole tier (#565 review): one job per file filled GitHub's shared runner pool
SHARD_TIMEOUT = 355  # minutes (GitHub's hard limit is 360); the files of a shard run one after the other inside it
SETUP_MIN = 12  # minutes kept back for checkout + dependency install when sizing the in-job deadline
SPLIT_ABOVE_S = 60 * 60  # a file expected longer than this is split across shards by node id (ci/slow_splits.json)
MIN_FILE_S, MAX_FILE_S = 20 * 60, 300 * 60  # per-file timeout (s)
TIMEOUT_FACTOR = 3  # per-file timeout = 3x its expected seconds


def slow_files(tiers_text):
    """Paths with tier `slow` in ci/test_tiers.txt text, in file order. Pure."""
    out = []
    for line in tiers_text.splitlines():
        parts = line.split("#", 1)[0].split()
        if len(parts) >= 2 and parts[1] == "slow":
            out.append(parts[0])
    return out


def est_minutes(est):
    """'51m' / '2h' / '1h30m' -> minutes (the format of ci/mem_budget.json)."""
    m = re.fullmatch(r"(?:(\d+)h)?(?:(\d+)m)?", est.strip())
    if not m or not any(m.groups()):
        raise ValueError(f"bad estimate {est!r}")
    return int(m.group(1) or 0) * 60 + int(m.group(2) or 0)


def budget():
    """Per-file budgets: ci/mem_budget.json overridden by ci/budgets/*.json (same rule as ci/heavy.py)."""
    p = ROOT / "ci" / "mem_budget.json"
    out = json.loads(p.read_text()) if p.exists() else {}
    for f in sorted((ROOT / "ci" / "budgets").glob("*.json")):
        e = json.loads(f.read_text())
        out[e["file"]] = {k: v for k, v in e.items() if k != "file"}
    return out


def durations():
    """Measured GitHub wall seconds per file, ci/slow_durations.json (from a baseline run's results.json)."""
    p = ROOT / "ci" / "slow_durations.json"
    return json.loads(p.read_text()) if p.exists() else {}


def splits():
    """ci/slow_splits.json: {file: [{"nodes": [pytest node ids], "weight": w}, ...]}. A file listed here runs as one unit per group (own shard slot), so no shard needs a file longer than a shard."""
    p = ROOT / "ci" / "slow_splits.json"
    return json.loads(p.read_text()) if p.exists() else {}


def expected_s(f, bud, dur):
    """Seconds a file is expected to take on GitHub: the measured value, else 3x the local est (GitHub is several times slower), default 10m."""
    return dur[f] if f in dur else 3 * 60 * est_minutes(bud.get(f, {}).get("est") or "10m")


def pack(items, n):
    """Greedy longest-first packing of [(name, seconds)] into at most n bins, balanced by total seconds. Returns lists of names, heaviest bin first. Pure."""
    bins = [[0.0, []] for _ in range(max(1, min(n, len(items))))]
    for name, sec in sorted(items, key=lambda x: (-x[1], x[0])):
        b = min(bins, key=lambda b: (b[0], len(b[1])))
        b[0] += sec
        b[1].append(name)
    return [b[1] for b in sorted(bins, key=lambda b: -b[0])]


def plan(tiers_text, bud, only=None, max_files=None, dur=None, shards=SHARDS, spl=None):
    """Shard matrix [{shard, name, timeout, files: [{file, name, timeout_s, nodes?}]}] for every slow file not run by heavy.yml. Pure.
    Units are packed by expected seconds (measured in ci/slow_durations.json, else the local est x3). A file in `spl` becomes one unit per group
    of node ids, each expecting its weight share of the file's seconds; the summary merges the parts back into one row per file."""
    dur, spl = dur or {}, spl or {}
    fl = [f for f in slow_files(tiers_text) if f not in RUN_BY_HEAVY and not (only and only not in f)]
    if max_files:
        fl = fl[:max_files]
    units = {}
    for f in fl:
        base, sec = f.removesuffix(".py").replace("/", "__"), expected_s(f, bud, dur)
        if f in spl and len(spl[f]) > 1:
            tot = sum(g["weight"] for g in spl[f]) or 1
            for i, g in enumerate(spl[f]):
                u = sec * g["weight"] / tot
                units[f"{base}__part{i}"] = {"file": f, "name": f"{base}__part{i}", "nodes": g["nodes"], "sec": u}
        else:
            units[base] = {"file": f, "name": base, "sec": sec}
    out = []
    for i, names in enumerate(pack([(n, u["sec"]) for n, u in units.items()], shards)):
        files = []
        for n in names:
            u = units[n]
            e = {"file": u["file"], "name": u["name"], "timeout_s": int(max(MIN_FILE_S, min(MAX_FILE_S, TIMEOUT_FACTOR * u["sec"])))}
            if "nodes" in u:
                e["nodes"] = u["nodes"]
            files.append(e)
        out.append({"shard": i, "name": f"shard{i:02d}", "timeout": SHARD_TIMEOUT, "expected_min": round(sum(units[n]["sec"] for n in names) / 60), "files": files})
    return out


def make_split(file, nodes, parts, times=None):
    """Groups {"nodes", "weight"} for `file`: `nodes` (collect-only ids) dealt into `parts` groups balanced by `times` {node id: seconds} (1 each when unknown). Pure."""
    times = times or {}
    bins = [{"nodes": [], "weight": 0.0} for _ in range(max(1, min(parts, len(nodes))))]
    for n in sorted(nodes, key=lambda n: (-times.get(n, 1.0), n)):
        b = min(bins, key=lambda b: (b["weight"], len(b["nodes"])))
        b["nodes"].append(n)
        b["weight"] += times.get(n, 1.0)
    return [b for b in bins if b["nodes"]]


def run_shard(files, out_dir, deadline_s, extra=("--timeout=1800",)):
    """Run each file as its own pytest (own junit.xml + result.json under out_dir/<name>/), one after the other, within deadline_s seconds in total.
    Each file gets min(its timeout, time left); a file that never started gets rc 125 (skipped-for-time) and no junit. Always returns 0 (non-gating)."""
    import subprocess
    import time
    t0 = time.time()
    for f in files:
        d = Path(out_dir) / f["name"]
        d.mkdir(parents=True, exist_ok=True)
        left = int(deadline_s - (time.time() - t0))
        start = time.time()
        if left < 120:
            rc = 125
        else:
            env = dict(os.environ, PYTHONPATH="")
            cmd = ["timeout", "-k", "60", str(min(f["timeout_s"], left)), sys.executable, "-m", "pytest", *(f.get("nodes") or [f["file"]]), "-q", "--no-header", "-p", "no:cacheprovider",
                   "-rfEsx", "--durations=10", *extra, f"--junitxml={d}/junit.xml"]
            with open(d / "pytest.log", "w") as log:
                rc = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, env=env).returncode
        wall = int(time.time() - start)
        (d / "result.json").write_text(json.dumps({"file": f["file"], "rc": rc, "wall": wall}))
        line = f"{f['file']}: wall {wall} s, rc={rc} (non-gating)"
        print(line, flush=True)
        if os.environ.get("GITHUB_STEP_SUMMARY"):
            open(os.environ["GITHUB_STEP_SUMMARY"], "a").write(line + "\n")
    return 0


def junit_times(path):
    """{test id: seconds} from one junit.xml."""
    return {(tc.get("classname") or "") + "::" + (tc.get("name") or ""): float(tc.get("time") or 0) for tc in ET.parse(path).iter("testcase")}


def parse_junit(path):
    """{test id: outcome} with outcome in pass|fail|error|skip|xfail, from one junit.xml."""
    out = {}
    for tc in ET.parse(path).iter("testcase"):
        tid = (tc.get("classname") or "") + "::" + (tc.get("name") or "")
        sk = tc.find("skipped")
        if tc.find("failure") is not None:
            out[tid] = "fail"
        elif tc.find("error") is not None:
            out[tid] = "error"
        elif sk is not None:
            out[tid] = "xfail" if "xfail" in ((sk.get("type") or "") + (sk.get("message") or "")) else "skip"
        else:
            out[tid] = "pass"
    return out


def first_error(path, tid_to_find):
    """First line of the failure message of one test (for the red-file issues)."""
    for tc in ET.parse(path).iter("testcase"):
        if (tc.get("classname") or "") + "::" + (tc.get("name") or "") == tid_to_find:
            e = tc.find("failure") if tc.find("failure") is not None else tc.find("error")
            return ((e.get("message") or e.text or "").strip().splitlines() or [""])[0][:200]
    return ""


def file_status(rec):
    """pass | fail | error | timeout | notrun | crashed from one file's record {rc, tests, junit}. Pure.
    timeout = rc 124 (our `timeout` wrapper); notrun = rc 125, the shard ran out of time before this file; crashed = no junit.xml (runner lost, collection died, cancelled)."""
    if rec.get("rc") == 124:
        return "timeout"
    if rec.get("rc") == 125:
        return "notrun"
    if not rec.get("junit"):
        return "crashed"
    t = rec["tests"].values()
    if any(v == "fail" for v in t):
        return "fail"
    if any(v == "error" for v in t):
        return "error"
    return "pass" if rec.get("rc") in (0, None) or not rec["tests"] else "fail"


def merge_parts(a, b):
    """Merge two part records of one split file into one row: tests/times/errors united, wall summed, rc = timeout(124) > notrun(125) > any failure(1) > 0, junit only if both have one. Pure."""
    rcs = [a.get("rc"), b.get("rc")]
    rc = 124 if 124 in rcs else 125 if 125 in rcs else 1 if any(r not in (0, None) for r in rcs) else 0 if all(r == 0 for r in rcs) else None
    return {"rc": rc, "wall": (a.get("wall") or 0) + (b.get("wall") or 0), "junit": bool(a["junit"] and b["junit"]), "tests": {**a["tests"], **b["tests"]},
            "times": {**a.get("times", {}), **b.get("times", {})}, "first_error": {**a["first_error"], **b["first_error"]}}


def summarize(art, out_dir, sha=""):
    res = {"sha": sha, "files": {}}
    ds = sorted(os.path.dirname(p) for p in glob.glob(os.path.join(art, "slow-*", "**", "result.json"), recursive=True))
    shard_dirs = sorted(glob.glob(os.path.join(art, "slow-shard*")))
    for d in ds:
        meta = json.load(open(os.path.join(d, "result.json")))
        junit = os.path.join(d, "junit.xml")
        rec = {"rc": meta.get("rc"), "wall": meta.get("wall"), "junit": os.path.exists(junit), "tests": parse_junit(junit) if os.path.exists(junit) else {}}
        rec["times"] = junit_times(junit) if rec["junit"] else {}
        rec["first_error"] = {t: first_error(junit, t) for t, v in rec["tests"].items() if v in ("fail", "error")} if rec["junit"] else {}
        res["files"][meta["file"]] = merge_parts(res["files"][meta["file"]], rec) if meta["file"] in res["files"] else rec
    for rec in res["files"].values():
        rec["status"] = file_status(rec)
    res["shards_without_results"] = [os.path.basename(d) for d in shard_dirs if not glob.glob(os.path.join(d, "**", "result.json"), recursive=True)]
    os.makedirs(out_dir, exist_ok=True)
    json.dump(res, open(os.path.join(out_dir, "results.json"), "w"), indent=1, sort_keys=True)
    md = render(res)
    open(os.path.join(out_dir, "summary.md"), "w").write(md)
    print(md)


def render(res):
    files = res["files"]
    counts = {}
    for r in files.values():
        counts[r["status"]] = counts.get(r["status"], 0) + 1
    ntests = sum(len(r["tests"]) for r in files.values())
    lines = [f"## Slow tier ({len(files)} files, {ntests} tests)  sha {res.get('sha') or '?'}", "",
             "files: " + ", ".join(f"{k} {counts[k]}" for k in ("pass", "fail", "error", "timeout", "notrun", "crashed") if k in counts), "",
             "| file | status | pass | fail | error | skip | xfail | wall s |", "|---|---|---|---|---|---|---|---|"]
    order = {"crashed": 0, "notrun": 1, "timeout": 2, "error": 3, "fail": 4, "pass": 5}
    for f, r in sorted(files.items(), key=lambda kv: (order[kv[1]["status"]], -(kv[1].get("wall") or 0))):
        n = {k: sum(1 for v in r["tests"].values() if v == k) for k in ("pass", "fail", "error", "skip", "xfail")}
        lines.append(f"| `{f}` | {r['status']} | {n['pass']} | {n['fail']} | {n['error']} | {n['skip']} | {n['xfail']} | {r.get('wall') if r.get('wall') is not None else '-'} |")
    if res.get("shards_without_results"):
        lines += ["", "Shard jobs with NO result (cancelled or crashed): " + ", ".join(res["shards_without_results"])]
    bad = [(f, t, e) for f, r in sorted(files.items()) for t, e in r["first_error"].items()]
    if bad:
        lines += ["", "### Red tests (first error line)"] + [f"- `{f}` `{t}`: {e}" for f, t, e in bad]
    lines += ["", "Non-gating: this tier never fails a PR. skip counts matter (#382): an unexpected skip is not a pass."]
    return "\n".join(lines) + "\n"


def compare(old, new):
    """Lines describing NEW failures, FIXED tests and file-state changes between two results.json dicts. Pure."""
    bad = ("fail", "error")
    out = []
    for f in sorted(set(old["files"]) | set(new["files"])):
        o, n = old["files"].get(f), new["files"].get(f)
        if n is None:
            out.append(f"GONE   {f} (not in the new run)")
            continue
        if o is None:
            out.append(f"ADDED  {f}: {n['status']}")
            continue
        if o["status"] != n["status"]:
            out.append(f"STATE  {f}: {o['status']} -> {n['status']}")
        for t in sorted(set(o["tests"]) | set(n["tests"])):
            a, b = o["tests"].get(t), n["tests"].get(t)
            if b in bad and a not in bad:
                out.append(f"NEW    {f} {t} ({a or 'absent'} -> {b})")
            elif a in bad and b not in bad:
                out.append(f"FIXED  {f} {t} ({a} -> {b or 'absent'})")
    return out or ["no differences"]


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("plan")
    p.add_argument("--only")
    p.add_argument("--max-files", type=int)
    p.add_argument("--shards", type=int, default=SHARDS)
    r = sub.add_parser("run-shard")
    r.add_argument("--files", required=True, help="JSON list of {file, name, timeout_s}")
    r.add_argument("--out", default="out")
    r.add_argument("--deadline-min", type=int, default=SHARD_TIMEOUT - SETUP_MIN - 8)
    s = sub.add_parser("summarize")
    s.add_argument("art")
    s.add_argument("out")
    s.add_argument("--sha", default="")
    d = sub.add_parser("durations", help="print ci/slow_durations.json content (wall seconds per file) from a results.json")
    d.add_argument("results")
    m = sub.add_parser("make-split", help="add FILE's node ids (collect-only -q output) to ci/slow_splits.json as N balanced groups")
    m.add_argument("file")
    m.add_argument("nodes", help="text file from `pytest FILE --collect-only -q`")
    m.add_argument("--parts", type=int, required=True)
    m.add_argument("--times", help="results.json whose per-test seconds weight the groups (optional)")
    c = sub.add_parser("compare")
    c.add_argument("old")
    c.add_argument("new")
    a = ap.parse_args(argv)
    if a.cmd == "plan":
        rows = plan((ROOT / "ci" / "test_tiers.txt").read_text(), budget(), a.only, a.max_files, durations(), a.shards, splits())
        print(json.dumps(rows))
    elif a.cmd == "make-split":
        nodes = [l.strip() for l in open(a.nodes) if "::" in l and l.strip().startswith(a.file)]
        times = None
        if a.times:
            rec = json.load(open(a.times))["files"].get(a.file, {})
            times = {}
            for n in nodes:  # node id path/to/file.py::test[param] <-> junit classname::name
                cls, name = a.file.removesuffix(".py").replace("/", "."), n.split("::", 1)[1]
                if cls + "::" + name in rec.get("times", {}):
                    times[n] = rec["times"][cls + "::" + name]
        p = ROOT / "ci" / "slow_splits.json"
        cur = json.loads(p.read_text()) if p.exists() else {}
        cur[a.file] = make_split(a.file, nodes, a.parts, times)
        p.write_text(json.dumps(cur, indent=1, sort_keys=True) + "\n")
        print(a.file, [len(g["nodes"]) for g in cur[a.file]], "nodes per group")
    elif a.cmd == "durations":
        fl = json.load(open(a.results))["files"]
        print(json.dumps({f: r["wall"] for f, r in sorted(fl.items()) if r.get("wall")}, indent=1))
    elif a.cmd == "run-shard":
        return run_shard(json.loads(a.files), a.out, a.deadline_min * 60)
    elif a.cmd == "summarize":
        summarize(a.art, a.out, a.sha)
    else:
        lines = compare(json.load(open(a.old)), json.load(open(a.new)))
        print("\n".join(lines))
        return 1 if any(l.startswith(("NEW", "STATE")) and "-> pass" not in l for l in lines) else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
