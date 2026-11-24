"""One video end to end (resumable): fetch frames -> read (dibs, GPU) -> align with the PGN rounds -> finalize into data/harvest/out.
  python run_video.py --video ID --rounds R1[,R2..] --source NAME --split S --group G --set SET --dur SECONDS [--start 60 --step 15] [--note ..]
PGNs are cached in data/harvest/pgn/<round>.pgn. Frames kept in data/harvest/scan/<video> (deleted by cleanup when done)."""
import argparse, os, subprocess, sys, time, urllib.request
PY = "/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python"
H = "src/pieces/harvest"
ap = argparse.ArgumentParser()
for k in ("video", "rounds", "source", "split", "group", "set", "dur"):
    ap.add_argument("--" + k, required=True)
ap.add_argument("--start", type=int, default=60); ap.add_argument("--step", type=int, default=15); ap.add_argument("--note", default=""); ap.add_argument("--cap", default="6"); ap.add_argument("--zooms", default="1.0"); ap.add_argument("--crops", default=""); ap.add_argument("--roi", default=""); ap.add_argument("--chains", default=""); ap.add_argument("--scan", action="store_true", help="single ffmpeg pass over [start,dur) (dense sampling) instead of one seek per frame"); ap.add_argument("--tag", default=""); ap.add_argument("--stage", default="all", choices=["all", "fetch", "rest"]); ap.add_argument("--cleanup", action="store_true")
a = ap.parse_args()
for d_ in ("pgn", "reads", "out"):
    os.makedirs("data/harvest/" + d_, exist_ok=True)
pg = []
for r in a.rounds.split(","):
    p = f"data/harvest/pgn/{r}.pgn"
    if not os.path.exists(p):
        url = f"https://lichess.org/api/broadcast/{r[5:]}.pgn" if r.startswith("tour_") else f"https://lichess.org/api/broadcast/round/{r}.pgn"
        for _ in range(4):
            try:
                urllib.request.urlretrieve(url, p); break
            except Exception:
                time.sleep(45)
    pg.append(p)
V = a.video + a.tag
fd = f"data/harvest/scan/{V}"; rd = f"data/harvest/reads/{V}.jsonl"; ac = f"data/harvest/reads/{V}_acc.jsonl"
ts = list(range(a.start, int(a.dur) - 30, a.step))
have = {int(f[:6]) for f in os.listdir(fd) if f.endswith(".jpg")} if os.path.isdir(fd) else set()
todo = [t for t in ts if t not in have]
if todo and a.stage != "rest":
    if a.scan:
        r = subprocess.run([PY, f"{H}/fetch.py", "scan", a.video, str(todo[0]), str(todo[-1] - todo[0] + a.step), str(a.step), fd], capture_output=True, text=True)
    else:
        r = subprocess.run([PY, f"{H}/fetch.py", "at", a.video, fd] + [str(t) for t in todo], capture_output=True, text=True)
    if r.returncode or "blocked" in r.stderr:
        print("fetch problem", r.stderr[-300:]); sys.exit(2)
if a.stage == "fetch":
    sys.exit(0)
import json as _j
_done = {_j.loads(l)["id"] for l in open(rd)} if os.path.exists(rd) else set()
import re as _re
for _try in range(8):  # the dibs client dies when dibs upgrades itself ("job N keeps running"): wait for that job, then re-check the reads, resubmit only if frames are missing
    _done = {_j.loads(l)["id"] for l in open(rd)} if os.path.exists(rd) else set()
    if all(f[:-4] in _done for f in os.listdir(fd) if f.endswith(".jpg")):  # reads complete (also: re-alignment after a PGN fix): no GPU job
        break
    p_ = subprocess.run(["dibs", "run", "-p", os.environ.get("HARVEST_PRIO", "4"), "--cpus", "1", "--mem", "1500M", "--vram", "1G", "--time", "8m", "--name", f"read-{V}", "--", PY, f"{H}/read_frames.py", "--frames", fd, "--out", rd, "--zooms", a.zooms] + (["--crops", a.crops] if a.crops else []), capture_output=True, text=True)
    m_ = _re.search(r"job (\d+) keeps running", p_.stdout + p_.stderr)
    if m_:
        subprocess.run(["dibs", "wait", m_.group(1)])
    time.sleep(5)
subprocess.run(["dibs", "run", "-p", os.environ.get("HARVEST_PRIO", "4"), "--cpus", "1", "--mem", "2G", "--time", "10m", "--name", f"align-{V}", "--", PY, f"{H}/align.py", "--reads", rd, "--pgn", ",".join(pg), "--out", ac] + (["--roi", a.roi] if a.roi else []), check=True)  # inside dibs: memory is bounded by the request
subprocess.run([PY, f"{H}/filters.py", "--acc", ac, "--out", ac], check=True)  # temporal / board identity / variation filters (rewrites ok flags)
subprocess.run([PY, f"{H}/finalize.py", "--acc", ac, "--frames", fd, "--video", V, "--source", a.source, "--split", a.split, "--group", a.group, "--set", a.set, "--cap", a.cap, "--note", a.note], check=True)

subprocess.run([PY, f"{H}/make_queue.py", "--acc", ac, "--frames", fd, "--video", V, "--out", "data/harvest/queue2", "--max", "12"])  # genuinely uncertain near-miss frames for the user's label queue
if a.cleanup:
    import shutil; shutil.rmtree(fd, ignore_errors=True)
