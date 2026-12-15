#!/usr/bin/env python3
"""Publish the long arm's runs of a day to the team repo (2026-12-03): what git ignores goes to the release `data-<date>` (private repo), the small
files stay in git like the nov21 runs (events.jsonl, joints.jsonl, the wrist / camera stills).

Per run folder with camera videos:
  <run>-montage.mp4   the three cameras tiled with the plan / tracking-error panel (scripts/long_arm/montage.py; H.264, plays in a browser)
  <run>.tar           the whole folder: the raw mp4v recordings, logs and stills
Re-runnable: an asset already on the release with the same size is skipped; a run whose files changed in the last 2 minutes is left for the next
call (still recording). The release notes are rewritten from docs/DATA_<date>.md plus a table of the runs (plans, outcome, size).

  .venv/bin/python scripts/long_arm/publish_runs.py --date 20261203 [--runs runs/20261203_*] [--dry-run]
"""
from __future__ import annotations

import argparse
import glob
import json
import subprocess
import tarfile
import time
from pathlib import Path

REPO = "flhkl1/chess-bot"
ROOT = Path(__file__).resolve().parents[2]


def sh(*cmd, check=True):
    return subprocess.run(cmd, capture_output=True, text=True, check=check)


def assets(tag):
    r = sh("gh", "release", "view", tag, "-R", REPO, "--json", "assets", check=False)
    if r.returncode:
        return None
    return {a["name"]: a["size"] for a in json.loads(r.stdout)["assets"]}


def summary(run: Path):
    ev = []
    p = run / "events.jsonl"
    if p.exists():
        for line in p.open():
            try:
                ev.append(json.loads(line))
            except ValueError:
                pass
    plans = [e for e in ev if e.get("event") == "plan"]
    aborts = [e for e in ev if e.get("event") == "abort"]
    names = []
    for e in plans:
        n = e.get("name", "?")
        if not names or names[-1] != n:
            names.append(n + ("" if e.get("ok") else " (FAILED)"))
    picks = [e for e in ev if e.get("event") in ("table_place", "setup_piece")]
    out = "aborted" if aborts else ("plan failed" if any(not e.get("ok") for e in plans) else "completed")
    dur = max((e.get("t", 0) for e in ev), default=0)
    return dict(plans=", ".join(names[:8]) + (" ..." if len(names) > 8 else ""), outcome=out, duration_s=round(dur), picks=len(picks))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--date", default=time.strftime("%Y%m%d"))
    ap.add_argument("--runs", nargs="*", default=None)
    ap.add_argument("--stage", default="/tmp/chessbot_publish")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(argv)
    tag = f"data-{a.date}"
    runs = sorted(Path(p) for p in (a.runs or glob.glob(str(ROOT / "runs" / f"{a.date}_*"))))
    runs = [r for r in runs if r.is_dir() and list(r.glob("*.mp4"))]
    stage = Path(a.stage)
    stage.mkdir(parents=True, exist_ok=True)
    notes_src = ROOT / "docs" / f"DATA_{a.date}.md"
    have = assets(tag)
    if have is None and not a.dry_run:
        sh("gh", "release", "create", tag, "-R", REPO, "--target", sh("git", "rev-parse", "HEAD").stdout.strip(), "--prerelease",
           "--title", f"Data captured {a.date[:4]}-{a.date[4:6]}-{a.date[6:]} (long arm, Jack's home rig)", "--notes", "uploading ...")
        have = {}
    rows = []
    for run in runs:
        newest = max(f.stat().st_mtime for f in run.iterdir())
        if time.time() - newest < 120:
            print(f"{run.name}: still being written, next time")
            continue
        sh(str(ROOT / ".venv" / "bin" / "python"), str(ROOT / "scripts" / "long_arm" / "montage.py"), str(run), check=False)
        up = []
        m = run / "montage.mp4"
        if m.exists():
            up.append((m, f"{run.name}-montage.mp4"))
        tar = stage / f"{run.name}.tar"
        tsize = sum(f.stat().st_size for f in run.rglob("*") if f.is_file())
        if (have or {}).get(tar.name) is None or not tar.exists():
            with tarfile.open(tar, "w") as t:
                t.add(run, arcname=f"runs/{run.name}")
        up.append((tar, tar.name))
        for src, name in up:
            size = src.stat().st_size
            if (have or {}).get(name) == size:
                continue
            print(f"upload {name} ({size / 1e6:.1f} MB)")
            if not a.dry_run:
                tmp = stage / name                       # the asset name is the file's name: give each run's montage its own
                if src.resolve() != tmp.resolve():
                    tmp.write_bytes(src.read_bytes())
                sh("gh", "release", "upload", tag, str(tmp), "-R", REPO, "--clobber")
        s = summary(run)
        rows.append(f"| `{run.name}` | {s['plans']} | {s['picks']} | {s['outcome']} | {s['duration_s']} s | {tsize / 1e6:.0f} MB | "
                    f"[montage](https://github.com/{REPO}/releases/download/{tag}/{run.name}-montage.mp4) |")
    head = notes_src.read_text() if notes_src.exists() else f"# Data captured {a.date}\n"
    notes = head + "\n\n## Runs (camera videos)\n\n| run | plans | picks | outcome | length | folder | video |\n|---|---|---|---|---|---|---|\n" + "\n".join(rows) + "\n"
    (stage / "notes.md").write_text(notes)
    if not a.dry_run:
        sh("gh", "release", "edit", tag, "-R", REPO, "--notes-file", str(stage / "notes.md"))
    print(f"release {tag}: {len(rows)} runs listed")


if __name__ == "__main__":
    main()
