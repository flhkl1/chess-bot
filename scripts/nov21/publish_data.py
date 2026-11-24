"""Publish a day's captured data to GitHub. Small files (run logs, labels, the day's index) go in git on nov21, as they
have all day; what git ignores goes to a release `data-<date>` on the team repo (private): the session videos, the ACT
LeRobot datasets (with meta/episode_labels.csv) and the hand-eye capture views. Label first (label_data.py).

Assets (each under GitHub's 2 GiB limit, packed one at a time, uploaded, deleted):
  runs-<checkout>-<date>-partN.tar  runs/<run>/*.mp4 + label.json; for a checkout whose logs are not in this branch's
                                    git (act-grasp-nov21) the whole run folder
  <dataset>-<date>.tar              data/lerobot/local/<dataset>/ (LeRobot v3.0, labels in meta/episode_labels.csv)
  calib-captures-<date>.tar         the --extra folders (calib/wrist_handeye_*: the views git ignores)
Re-runnable: an asset already on the release with the same size is skipped. A run whose videos are still being
written (changed in the last 2 minutes) is left for the next run of this script.

    A=../chess-bot-act-grasp-nov21
    python scripts/nov21/publish_data.py --date 20261121 --runs runs $A/runs \
        --datasets $A/data/lerobot/local/act_grasp_pilot $A/data/lerobot/local/act_grasp_v1 \
        --extra calib/wrist_handeye_samples calib/wrist_handeye_samples_old_143459 calib/wrist_handeye_auto calib/wrist_handeye_auto2
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import tarfile
import time
from pathlib import Path

REPO = "flhkl1/chess-bot"
LIMIT = 1900 * 1024 ** 2          # bytes per asset (GitHub: < 2 GiB)


def sh(*cmd, check=True):
    return subprocess.run(cmd, check=check, capture_output=True, text=True)


def finished(run: Path) -> bool:
    """Not being recorded any more. (A killed recording never gets its mp4 index: those are published as they are,
    and label.json says the video is unreadable until repaired.)"""
    return not any(time.time() - v.stat().st_mtime < 120 for v in run.glob("*.mp4"))


def run_groups(root: Path, date: str, whole: bool):
    """[(asset name, [(path, arcname)])] for the runs of `date` under `root` that have videos, packed by size."""
    tag = root.resolve().parent.name.replace("chess-bot-", "")
    runs, skipped = [], []
    for d in sorted(root.iterdir()):
        if d.is_dir() and re.match(rf"(?:[a-z]+_)?{date}_\d{{6}}$", d.name) and any(d.glob("*.mp4")):
            (runs if finished(d) else skipped).append(d)
    groups, cur, size = [], [], 0
    for d in runs:
        files = [p for p in sorted(d.iterdir()) if p.is_file() and (whole or p.suffix == ".mp4" or p.name == "label.json")]
        s = sum(p.stat().st_size for p in files)
        if cur and size + s > LIMIT:
            groups.append(cur)
            cur, size = [], 0
        cur += [(p, f"{'runs' if not whole else tag + '/runs'}/{d.name}/{p.name}") for p in files]
        size += s
    if cur:
        groups.append(cur)
    return [(f"runs-{tag}-{date}-part{i + 1}.tar", g) for i, g in enumerate(groups)], skipped


def tree(src: Path, arc: str):
    return [(p, f"{arc}/{p.relative_to(src)}") for p in sorted(src.rglob("*")) if p.is_file()]


def release_assets(tag):
    r = sh("gh", "release", "view", tag, "-R", REPO, "--json", "assets", check=False)
    if r.returncode != 0:
        return None
    return {a["name"]: a["size"] for a in json.loads(r.stdout)["assets"]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--date", default=time.strftime("%Y%m%d"))
    ap.add_argument("--runs", nargs="+", default=["runs"])
    ap.add_argument("--datasets", nargs="*", default=[])
    ap.add_argument("--extra", nargs="*", default=[])
    ap.add_argument("--stage", default="/tmp/chessbot_publish")
    ap.add_argument("--notes", default=None, help="release notes file (default: docs/DATA_<date>.md)")
    ap.add_argument("--dry-run", action="store_true", help="list the assets, upload nothing")
    a = ap.parse_args()
    tag = f"data-{a.date}"
    plan, owner, skipped = [], {}, []
    for i, root in enumerate(a.runs):
        groups, sk = run_groups(Path(root), a.date, whole=i > 0)
        skipped += sk
        for name, files in groups:
            plan.append((name, files))
            for _, arc in files:
                owner[arc.split("/runs/")[-1].split("/")[0] if "/runs/" in arc else arc.split("/")[1]] = name
    for ds in a.datasets:
        p = Path(ds)
        plan.append((f"{p.name}-{a.date}.tar", tree(p, f"data/lerobot/local/{p.name}")))
    if a.extra:
        plan.append((f"calib-captures-{a.date}.tar", [f for e in a.extra for f in tree(Path(e), f"calib/{Path(e).name}")]))
    Path(a.runs[0], f"ASSETS_{a.date}.json").write_text(json.dumps(owner, indent=1, sort_keys=True) + "\n")
    for name, files in plan:
        print(f"{name}: {len(files)} files, {sum(p.stat().st_size for p, _ in files) / 1e6:.0f} MB")
    for d in skipped:
        print(f"NOT YET: {d} (its videos are still being written; run this again once it has closed)")
    if a.dry_run:
        return
    have = release_assets(tag)
    if have is None:
        notes = Path(a.notes or f"docs/DATA_{a.date}.md")
        sh("gh", "release", "create", tag, "-R", REPO, "--target", sh("git", "rev-parse", "HEAD").stdout.strip(),
           "--title", f"Data captured {a.date[:4]}-{a.date[4:6]}-{a.date[6:]} (nov21 rig)", "--notes-file", str(notes))
        have = {}
    stage = Path(a.stage)
    stage.mkdir(parents=True, exist_ok=True)
    for name, files in plan:
        out = stage / name
        with tarfile.open(out, "w") as t:
            for p, arc in files:
                t.add(p, arcname=arc)
        if have.get(name) == out.stat().st_size:
            print(f"{name}: already on the release")
        else:
            t0 = time.time()
            sh("gh", "release", "upload", tag, str(out), "-R", REPO, "--clobber")
            print(f"{name}: uploaded {out.stat().st_size / 1e6:.0f} MB in {time.time() - t0:.0f} s", flush=True)
        out.unlink()
    print(f"done: https://github.com/{REPO}/releases/tag/{tag}")


if __name__ == "__main__":
    main()
