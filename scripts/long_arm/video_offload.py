#!/usr/bin/env python3
"""Move the rig's finished camera videos to GitHub release assets, then delete the local copies (disk planning, 2026-12-10).

Every --every seconds: each runs/<stamp>/<camera>.mp4 that nobody has open and that has not changed for --min-age seconds
is uploaded to the release `videos-<YYYYMMDD>` of --repo (created on first use) as `<stamp>_<camera>.mp4`. The local file is
deleted only after GitHub reports the asset as uploaded with the same size (and the same sha256 when GitHub gives a digest).
Every moved file gets one line in the ledger (append-only) and in <run>/VIDEOS_OFFLOADED.txt, so a run folder says where its
videos went. Get one back: gh release download videos-YYYYMMDD --repo REPO --pattern '<stamp>_*'

The repo must be PRIVATE: these are camera videos of the room (the script refuses a public repo).
"""
import argparse
import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path


def sh(*cmd, check=True):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if check and r.returncode != 0:
        raise RuntimeError(f"{' '.join(cmd[:4])}: {r.stderr.strip()[:300]}")
    return r


def open_files():
    """Every path some process holds open (the recorder holds its videos open while a run records)."""
    held = set()
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            for fd in os.listdir(f"/proc/{pid}/fd"):
                try:
                    held.add(os.readlink(f"/proc/{pid}/fd/{fd}"))
                except OSError:
                    pass
        except OSError:
            pass
    return held


def sha256(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


# 2026-12-20 (game1220b's wrist.mp4, 3.7 GB after 77 min: "HTTP 422 ... size must be less than 2147483648" on every try, and its disk
# was never freed): a release asset must be under 2 GiB, so a larger video goes up in parts (<name>.part1ofN, ...), each streamed
# straight from its byte range of the file (no copy on disk) and checked against GitHub's sha256 of that part before the file is
# deleted. Get it back: download the parts, then cat them in order into <name>.
PART_MAX = int(os.environ.get("OFFLOAD_PART_MAX", "1900000000"))


def sha256_range(p, start, length):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        f.seek(start)
        left = length
        while left > 0:
            b = f.read(min(1 << 20, left))
            if not b:
                break
            h.update(b)
            left -= len(b)
    return h.hexdigest()


class _Range:
    """A byte range of a file as a request body: http.client reads it block by block."""

    def __init__(self, path, start, length):
        self.f = open(path, "rb")
        self.f.seek(start)
        self.left = length

    def read(self, n=-1):
        if self.left <= 0:
            return b""
        n = self.left if n is None or n < 0 else min(n, self.left)
        b = self.f.read(n)
        self.left -= len(b)
        return b

    def close(self):
        self.f.close()


def upload_range(repo, tag, name, path, start, length):
    import http.client
    import urllib.parse
    rid = json.loads(sh("gh", "api", f"repos/{repo}/releases/tags/{tag}").stdout)["id"]
    token = sh("gh", "auth", "token").stdout.strip()
    body = _Range(path, start, length)
    conn = http.client.HTTPSConnection("uploads.github.com", timeout=900)
    try:
        conn.request("POST", f"/repos/{repo}/releases/{rid}/assets?name={urllib.parse.quote(name)}", body=body,
                     headers={"Authorization": f"Bearer {token}", "Content-Type": "application/octet-stream",
                              "Content-Length": str(length), "Accept": "application/vnd.github+json"})
        r = conn.getresponse()
        txt = r.read()
        if r.status >= 300:
            raise RuntimeError(f"upload of {name}: HTTP {r.status} {txt[:200]!r}")
    finally:
        body.close()
        conn.close()


def move_in_parts(a, p, tag, name, size):
    """Upload p as ceil(size / PART_MAX) parts, check each against GitHub's sha256, then record and delete it."""
    n = -(-size // PART_MAX)
    parts = []
    for k in range(n):
        start, length = k * PART_MAX, min(PART_MAX, size - k * PART_MAX)
        pname = f"{name}.part{k + 1}of{n}"
        d = sha256_range(p, start, length)
        got = asset(a.repo, tag, pname)
        if got is not None and got.get("state") != "uploaded":      # a broken earlier try: delete it and send it again
            sh("gh", "api", "-X", "DELETE", f"repos/{a.repo}/releases/assets/{got['id']}")
            got = None
        if got is None:
            t0 = time.time()
            upload_range(a.repo, tag, pname, p, start, length)
            print(f"{time.strftime('%H:%M:%S')} uploaded {pname} ({length / 1e6:.0f} MB) in {time.time() - t0:.0f} s", flush=True)
            got = asset(a.repo, tag, pname)
        ok = (got is not None and got.get("state") == "uploaded" and int(got.get("size", -1)) == length
              and (not got.get("digest") or got["digest"] == "sha256:" + d))
        if not ok:
            raise RuntimeError(f"GitHub's copy of {pname} does not match the local bytes: {got and {k_: got.get(k_) for k_ in ('state', 'size', 'digest')}}")
        parts.append((pname, length, d, got))
    digest = sha256(p)
    with open(a.ledger, "a") as f:
        for pname, length, d, got in parts:
            f.write(json.dumps({"time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "local": str(p), "repo": a.repo, "tag": tag, "asset": pname,
                                "part_of": name, "parts": n, "size": length, "sha256": d, "whole_size": size, "whole_sha256": digest,
                                "url": got.get("browser_download_url"), "digest_checked": bool(got.get("digest"))}) + "\n")
    with open(p.parent / "VIDEOS_OFFLOADED.txt", "a") as f:
        f.write(f"{p.name}: gh release download {tag} --repo {a.repo} --pattern '{name}.part*', then cat "
                + " ".join(pn for pn, *_ in parts) + f" > {p.name}  (sha256 {digest}, {n} parts)\n")
    p.unlink()
    print(f"{time.strftime('%H:%M:%S')} moved {p} -> {tag}/{name}.part*of{n} ({n} parts); local copy deleted", flush=True)


def release(repo, tag, made):
    if tag in made:
        return
    if sh("gh", "release", "view", tag, "--repo", repo, check=False).returncode != 0:
        sh("gh", "release", "create", tag, "--repo", repo, "--title", f"Rig camera videos {tag[7:11]}-{tag[11:13]}-{tag[13:15]}",
           "--notes", "Camera videos of the long-arm rig's runs (runs/<stamp>/<camera>.mp4 as <stamp>_<camera>.mp4), moved here by "
           "scripts/long_arm/video_offload.py to free the laptop's disk. PRIVATE: they show the room.")
    made.add(tag)


def asset(repo, tag, name):
    r = sh("gh", "api", f"repos/{repo}/releases/tags/{tag}")
    for a in json.loads(r.stdout).get("assets", []):
        if a["name"] == name:
            return a
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--repo", required=True)
    ap.add_argument("--runs", default=str(Path.home() / "Desktop/chess/chess-bot-long-arm/runs"))
    ap.add_argument("--ledger", default=str(Path.home() / "Desktop/chess/run_logs/video_offload.jsonl"))
    ap.add_argument("--stage", default=str(Path.home() / ".cache/claude-scratch/main/video_offload_stage"))
    ap.add_argument("--every", type=float, default=120)
    ap.add_argument("--min-age", type=float, default=120, help="s since the file last changed")
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--dry-run", action="store_true", help="list what would move; upload and delete nothing")
    a = ap.parse_args()
    vis = json.loads(sh("gh", "repo", "view", a.repo, "--json", "visibility").stdout)["visibility"]
    if vis != "PRIVATE":
        sys.exit(f"{a.repo} is {vis}: camera videos go only to a PRIVATE repo")
    stage = Path(a.stage)
    stage.mkdir(parents=True, exist_ok=True)
    made = set()
    while True:
        held = open_files()
        now = time.time()
        todo = [p for p in sorted(Path(a.runs).glob("*/*.mp4"))
                if str(p) not in held and now - p.stat().st_mtime > a.min_age and p.stat().st_size > 0]
        for p in todo:
            run = p.parent.name
            tag = "videos-" + run[:8] if run[:8].isdigit() else "videos-misc"
            name = f"{run}_{p.name}"
            size = p.stat().st_size
            if a.dry_run:
                print(f"would move {p} ({size / 1e6:.0f} MB) -> {a.repo} {tag} {name}", flush=True)
                continue
            try:
                release(a.repo, tag, made)
                if size > PART_MAX:
                    move_in_parts(a, p, tag, name, size)
                    continue
                digest = sha256(p)
                link = stage / name
                if link.exists():
                    link.unlink()
                os.link(p, link)                      # the asset's name without a copy (same filesystem)
                got = asset(a.repo, tag, name)
                if got is None:
                    t0 = time.time()
                    sh("gh", "release", "upload", tag, str(link), "--repo", a.repo)
                    print(f"{time.strftime('%H:%M:%S')} uploaded {name} ({size / 1e6:.0f} MB) in {time.time() - t0:.0f} s", flush=True)
                    got = asset(a.repo, tag, name)
                ok = (got is not None and got.get("state") == "uploaded" and int(got.get("size", -1)) == size
                      and (not got.get("digest") or got["digest"] == "sha256:" + digest))
                if not ok:
                    raise RuntimeError(f"GitHub's copy of {name} does not match the local file: {got and {k: got.get(k) for k in ('state', 'size', 'digest')}}")
                rec = {"time": time.strftime("%Y-%m-%dT%H:%M:%S%z"), "local": str(p), "repo": a.repo, "tag": tag, "asset": name,
                       "size": size, "sha256": digest, "url": got.get("browser_download_url"), "digest_checked": bool(got.get("digest"))}
                with open(a.ledger, "a") as f:
                    f.write(json.dumps(rec) + "\n")
                with open(p.parent / "VIDEOS_OFFLOADED.txt", "a") as f:
                    f.write(f"{p.name}: gh release download {tag} --repo {a.repo} --pattern {name}  (sha256 {digest})\n")
                link.unlink()
                p.unlink()
                print(f"{time.strftime('%H:%M:%S')} moved {p} -> {tag}/{name}; local copy deleted", flush=True)
            except Exception as e:  # noqa: BLE001
                print(f"{time.strftime('%H:%M:%S')} {p}: NOT moved ({e}); the local file is kept, next try in {a.every:.0f} s", flush=True)
                try:
                    (stage / name).unlink()
                except OSError:
                    pass
        if a.once or a.dry_run:
            break
        time.sleep(a.every)


if __name__ == "__main__":
    main()
