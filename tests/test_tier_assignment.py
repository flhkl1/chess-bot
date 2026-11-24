"""Meta-test (#167): every test_*.py is assigned to a tier, so a new test file cannot silently run in no gate. A file is in the FAST tier (ci/fast_tests.txt: path or path::node) or listed in ci/test_tiers.txt as slow
(nightly heavy tier) or hardware (needs the arm, a camera, lerobot or vla-chess). `test_servo_fit.py` was in neither list and its fixture was never checked. Pure Python: uses `git ls-files`."""
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TIERS = {"slow", "hardware"}


def test_files(root=ROOT):
    out = subprocess.run(["git", "ls-files"], cwd=root, capture_output=True, text=True, check=True).stdout.split()
    return sorted(f for f in out if re.search(r"(^|/)test_[^/]*\.py$", f))


def fast_files(root=ROOT):
    s = set()
    for line in (root / "ci" / "fast_tests.txt").read_text().splitlines():
        m = re.match(r"^\s*([^#\s]\S*)", line)
        if m:
            s.add(m.group(1).split("::")[0])
    return s


def tier_entries(root=ROOT):
    out = {}
    for line in (root / "ci" / "test_tiers.txt").read_text().splitlines():
        if line.strip() and not line.startswith("#"):
            path, tier = line.split()[:2]
            out[path] = tier
    return out


def problems(files, fast, tiers):
    p = [f"{f}: in no tier (add it to ci/fast_tests.txt or ci/test_tiers.txt)" for f in files if f not in fast and f not in tiers]
    p += [f"{f}: in BOTH the fast tier and ci/test_tiers.txt" for f in files if f in fast and f in tiers]
    p += [f"{f}: ci/test_tiers.txt lists a file that does not exist" for f in tiers if f not in files]
    p += [f"{f}: ci/fast_tests.txt lists a file that does not exist" for f in fast if f not in files]
    p += [f"{f}: unknown tier {t!r} (use {sorted(TIERS)})" for f, t in tiers.items() if t not in TIERS]
    return p


def test_the_guard_is_red_on_a_new_unassigned_test_file():
    files = test_files() + ["tests/test_brand_new.py"]
    p = problems(files, fast_files(), tier_entries())
    assert any("tests/test_brand_new.py: in no tier" in x for x in p), p


def test_the_guard_is_red_on_a_stale_entry_and_a_bad_tier():
    assert problems(["a/test_a.py"], {"a/test_a.py"}, {"a/test_a.py": "slow"})                    # in both
    assert problems(["a/test_a.py"], set(), {"a/test_a.py": "fastish"})                           # unknown tier
    assert problems(["a/test_a.py"], {"gone/test_x.py"}, {"a/test_a.py": "slow"})                 # stale fast entry
    assert problems(["a/test_a.py"], set(), {"a/test_a.py": "slow", "gone/test_y.py": "slow"})    # stale tier entry


def test_every_test_file_is_assigned_to_exactly_one_tier():
    p = problems(test_files(), fast_files(), tier_entries())
    assert not p, "\n".join(p)
