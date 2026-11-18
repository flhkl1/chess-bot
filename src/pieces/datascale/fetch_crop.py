"""Fetch (cookie'd, locked, polite) and crop one split's missing videos with the OFFICIAL crop scripts (pinned av/opencv via uv).
  python fetch_crop.py --src yunker --split validation --rows <rows_dir> --out <crops_dir> [--only-missing-in <dir>[,<dir>]] [--videos id,id]
Skips videos already in <out>/<split>/metadata.jsonl. The video file is deleted after cropping. A disk guard aborts below 3 GB free."""
import argparse, json, os, shutil, subprocess, sys, time
from pathlib import Path
M = Path("/home/andrew/berkeley/cs180/final_project/chess-bot-pieces/data/pieces/multiset")
HERE = Path(__file__).parent
ap = argparse.ArgumentParser()
ap.add_argument("--src", required=True); ap.add_argument("--split", required=True)
ap.add_argument("--rows", required=True); ap.add_argument("--out", required=True)
ap.add_argument("--missing-in", default="", help="comma list of crop dirs; only videos with at least one row id absent from them are fetched")
ap.add_argument("--videos", default=""); ap.add_argument("--limit", type=int, default=0)
a = ap.parse_args()
rows = [json.loads(l) for l in open(f"{a.rows}/data/{a.split}.jsonl")]
have = set()
for d in filter(None, a.missing_in.split(",")):
    for p in Path(d).rglob("*.jpg"): have.add(p.stem)
vids = {}
for r in rows:
    if r["id"] not in have: vids.setdefault(r["video_id"], r)
if a.videos: vids = {v: r for v, r in vids.items() if v in a.videos.split(",")}
done = set()
mp = Path(a.out) / a.split / "metadata.jsonl"
if mp.exists(): done = {json.loads(l)["video_id"] for l in open(mp)}
todo = [v for v in sorted(vids) if v not in done]
if a.limit: todo = todo[:a.limit]
script = M / "meta" / ("yunker-chess/crop_yunker.py" if a.src.startswith("yunker") else "chessflow/crop_chessflow.py")
vd = Path(a.out) / "videos"; vd.mkdir(parents=True, exist_ok=True)
print(len(todo), "videos to fetch", flush=True)
fail = []
for i, v in enumerate(todo):
    if shutil.disk_usage("/").free < 3e9: sys.exit("disk < 3 GB")
    r = vids[v]
    p = subprocess.run([sys.executable, str(HERE / "ytfetch.py"), v, str(vd), str(r["video_width"]), str(r["video_height"])], capture_output=True, text=True)
    if p.returncode:
        print(i, v, "DOWNLOAD FAILED", p.stderr.strip()[-160:], flush=True); fail.append(v)
        if "not a bot" in p.stderr: time.sleep(1800)
        continue
    c = subprocess.run(["uv", "run", str(script), "--out", a.out, "--rows", a.rows, "--split", a.split, f"--video={v}", "--videos-dir", str(vd), "--keep-videos"], capture_output=True, text=True)
    for f in vd.glob(f"{v}.*"): f.unlink()
    print(i, len(todo), v, [l for l in (c.stdout + c.stderr).splitlines() if "WARN" in l or "not found" in l][:1], flush=True)
print("failed:", " ".join(fail))
