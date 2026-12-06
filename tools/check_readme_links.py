#!/usr/bin/env python3
"""Check that every relative link in the tracked Markdown files points at an existing file or folder.

  python tools/check_readme_links.py [files...]     (default: every tracked .md except vendored ones)

Ignores http(s)/mailto links, pure #anchors and fenced code blocks; for 'path#anchor' it checks only the path.
Exit code 1 if any link is broken.
"""
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LINK = re.compile(r"\[[^\]]*\]\(([^)\s]+)(?:\s+\"[^\"]*\")?\)")


def default_files():
    out = subprocess.run(["git", "ls-files", "*.md"], cwd=ROOT, capture_output=True, text=True).stdout.split()
    skip = ("dataset/images", "third_party", "hardware/so101_extended_print/upstream")
    return [ROOT / f for f in out if not f.startswith(skip)]


def main(argv):
    files = [Path(a).resolve() for a in argv] or default_files()
    bad = 0
    for f in files:
        in_code = False
        for n, line in enumerate(f.read_text(errors="ignore").splitlines(), 1):
            if line.lstrip().startswith("```"):
                in_code = not in_code
            if in_code:
                continue
            for target in LINK.findall(line):
                if target.startswith(("http://", "https://", "mailto:", "#")):
                    continue
                path = target.split("#", 1)[0]
                if path and not (f.parent / path).exists():
                    print(f"{f.relative_to(ROOT)}:{n}: broken link {target}")
                    bad += 1
    print(f"{len(files)} files checked, {bad} broken links")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
