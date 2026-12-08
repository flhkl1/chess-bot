"""Slow tier on GitHub (#563): plan the matrix, summarise the junit files, compare two runs.

    python ci/slow_tier.py plan [--only SUBSTR] [--max-files N]     # JSON matrix for .github/workflows/slow.yml, from ci/test_tiers.txt
    python ci/slow_tier.py summarize ART_DIR OUT_DIR [--sha SHA]    # per-file table (summary.md) + per-test outcomes (results.json)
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
MIN_TIMEOUT, MAX_TIMEOUT = 45, 355  # job timeout in minutes (GitHub's hard limit is 360)
TIMEOUT_FACTOR = 4  # GitHub's 4-vCPU osmesa runners are several times slower than the local est in ci/mem_budget.json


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


def job_timeout(est):
    """Job timeout in minutes for a file whose local estimate is `est` (default 10m). Clamped to MIN..MAX_TIMEOUT."""
    return max(MIN_TIMEOUT, min(MAX_TIMEOUT, TIMEOUT_FACTOR * est_minutes(est or "10m") + 15))


def budget():
    """Per-file budgets: ci/mem_budget.json overridden by ci/budgets/*.json (same rule as ci/heavy.py)."""
    p = ROOT / "ci" / "mem_budget.json"
    out = json.loads(p.read_text()) if p.exists() else {}
    for f in sorted((ROOT / "ci" / "budgets").glob("*.json")):
        e = json.loads(f.read_text())
        out[e["file"]] = {k: v for k, v in e.items() if k != "file"}
    return out


def plan(tiers_text, bud, only=None, max_files=None):
    """Matrix entries {file, name, timeout} for every slow file not run by heavy.yml. Pure."""
    rows = []
    for f in slow_files(tiers_text):
        if f in RUN_BY_HEAVY or (only and only not in f):
            continue
        rows.append({"file": f, "name": f.removesuffix(".py").replace("/", "__"), "timeout": job_timeout(bud.get(f, {}).get("est"))})
    return rows[:max_files] if max_files else rows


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
    """pass | fail | error | timeout | crashed from one file's record {rc, tests, junit}. Pure.
    timeout = rc 124 (our `timeout` wrapper); crashed = no junit.xml (runner lost, collection died, cancelled)."""
    if rec.get("rc") == 124:
        return "timeout"
    if not rec.get("junit"):
        return "crashed"
    t = rec["tests"].values()
    if any(v == "fail" for v in t):
        return "fail"
    if any(v == "error" for v in t):
        return "error"
    return "pass" if rec.get("rc") in (0, None) or not rec["tests"] else "fail"


def summarize(art, out_dir, sha=""):
    res = {"sha": sha, "files": {}}
    for d in sorted(glob.glob(os.path.join(art, "slow-*"))):
        res_path = os.path.join(d, "result.json")
        meta = json.load(open(res_path)) if os.path.exists(res_path) else {"file": os.path.basename(d)[len("slow-"):], "rc": None, "wall": None}
        junit = os.path.join(d, "junit.xml")
        rec = {"rc": meta.get("rc"), "wall": meta.get("wall"), "junit": os.path.exists(junit), "tests": parse_junit(junit) if os.path.exists(junit) else {}}
        rec["status"] = file_status(rec)
        rec["first_error"] = {t: first_error(junit, t) for t, v in rec["tests"].items() if v in ("fail", "error")} if rec["junit"] else {}
        res["files"][meta["file"]] = rec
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
             "files: " + ", ".join(f"{k} {counts[k]}" for k in ("pass", "fail", "error", "timeout", "crashed") if k in counts), "",
             "| file | status | pass | fail | error | skip | xfail | wall s |", "|---|---|---|---|---|---|---|---|"]
    order = {"crashed": 0, "timeout": 1, "error": 2, "fail": 3, "pass": 4}
    for f, r in sorted(files.items(), key=lambda kv: (order[kv[1]["status"]], -(kv[1].get("wall") or 0))):
        n = {k: sum(1 for v in r["tests"].values() if v == k) for k in ("pass", "fail", "error", "skip", "xfail")}
        lines.append(f"| `{f}` | {r['status']} | {n['pass']} | {n['fail']} | {n['error']} | {n['skip']} | {n['xfail']} | {r.get('wall') if r.get('wall') is not None else '-'} |")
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
    s = sub.add_parser("summarize")
    s.add_argument("art")
    s.add_argument("out")
    s.add_argument("--sha", default="")
    c = sub.add_parser("compare")
    c.add_argument("old")
    c.add_argument("new")
    a = ap.parse_args(argv)
    if a.cmd == "plan":
        rows = plan((ROOT / "ci" / "test_tiers.txt").read_text(), budget(), a.only, a.max_files)
        print(json.dumps(rows))
    elif a.cmd == "summarize":
        summarize(a.art, a.out, a.sha)
    else:
        lines = compare(json.load(open(a.old)), json.load(open(a.new)))
        print("\n".join(lines))
        return 1 if any(l.startswith(("NEW", "STATE")) and "-> pass" not in l for l in lines) else 0
    return 0


if __name__ == "__main__":
    sys.exit(main())
