"""#556 nightly jitter check, phase 1: which tests change OUTCOME when the sim's start pose is perturbed by IK_JITTER?

    python ci/jitter_report.py BASELINE_DIR JITTER_DIR [JITTER_DIR ...]

Each directory holds the shards' logs of `python ci/run_fast.py --shard I/12` (files *.log). run_fast prints pytest's -rfEx lines (FAILED / ERROR / XFAIL / XPASS ids) and one `ok|FAIL rc=N secs path` line per file.
An outcome here is "fail", "xfail", "xpass" per test id, or a file's rc; everything not listed passed. A FLIP is any id whose outcome differs from the baseline's. Prints markdown; exit 0 either way (report-only)."""
import re
import sys
from pathlib import Path

_T = re.compile(r"^(FAILED|ERROR|XFAIL|XPASS) (\S+)", re.M)
_F = re.compile(r"^(ok|FAIL)\s+rc=(\d+)\s+[\d.]+s\s+(\S+)", re.M)


def outcomes(text):
    """{test id or file: outcome} from the concatenated shard logs."""
    out = {m.group(2): m.group(1).lower() for m in _T.finditer(text)}
    out.update({f"{m.group(3)} [file rc]": f"rc={m.group(2)}" for m in _F.finditer(text) if m.group(2) != "0"})
    return out


def read_dir(d):
    """Shard logs are either our own artifacts or raw GitHub job logs: strip the per-line timestamp prefix and colour codes."""
    text = "\n".join(p.read_text(errors="replace") for p in sorted(Path(d).glob("*.log")))
    return outcomes(re.sub(r"\x1b\[[0-9;]*m", "", re.sub(r"^\d{4}-\d\d-\d\dT[\d:.]+Z ", "", text, flags=re.M)))


def flips(base, other):
    """[(id, baseline outcome, other outcome)] for every id whose outcome differs ("pass" = not listed)."""
    return [(k, base.get(k, "pass"), other.get(k, "pass")) for k in sorted(set(base) | set(other)) if base.get(k, "pass") != other.get(k, "pass")]


def report(base_dir, jitter_dirs):
    base = read_dir(base_dir)
    lines, any_flip = [], False
    for d in jitter_dirs:
        f = flips(base, read_dir(d))
        any_flip |= bool(f)
        lines.append(f"- `{Path(d).name}`: {len(f)} outcome flip(s) against the un-jittered run")
        lines += [f"    - `{k}`: {a} -> {b}" for k, a, b in f]
    return any_flip, "\n".join(lines)


if __name__ == "__main__":
    flipped, text = report(sys.argv[1], sys.argv[2:])
    print(text)
    print("\nFLIPS" if flipped else "\nNO FLIPS")
