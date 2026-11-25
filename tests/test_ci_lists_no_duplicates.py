"""The CI list files must not contain a duplicate entry: json.load silently keeps the LAST of two equal keys, so a conflict merged by concatenation changes a test's budget without anyone noticing."""
import json
from collections import Counter
from pathlib import Path

CI = Path(__file__).resolve().parents[1] / "ci"


def test_mem_budget_has_no_duplicate_keys():
    dups = []

    def hook(pairs):
        c = Counter(k for k, _ in pairs)
        dups.extend(k for k, n in c.items() if n > 1)
        return dict(pairs)
    json.loads((CI / "mem_budget.json").read_text(), object_pairs_hook=hook)
    assert dups == [], f"duplicate keys in ci/mem_budget.json (resolve conflicts key by key): {dups}"


def test_tier_lists_have_no_duplicate_lines():
    for name in ("fast_tests.txt", "test_tiers.txt"):
        names = [ln.split()[0] for ln in (CI / name).read_text().splitlines() if ln.strip() and not ln.lstrip().startswith("#")]
        dups = [k for k, n in Counter(names).items() if n > 1]
        assert dups == [], f"duplicate entries in ci/{name}: {dups}"
