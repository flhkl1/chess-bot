"""One video end to end (resumable): fetch frames -> read (dibs, GPU) -> align with the PGN rounds -> finalize into data/harvest/out.
  python run_video.py --video ID --rounds R1[,R2..] --source NAME --split S --group G --set SET --dur SECONDS [--start 60 --step 15] [--note ..]
PGNs are cached in data/harvest/pgn/<round>.pgn. Frames kept in data/harvest/scan/<video> (deleted by cleanup when done)."""
import argparse, os, subprocess, sys, time, urllib.request
PY = "/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python"
H = "src/pieces/harvest"
ap = argparse.ArgumentParser()
for k in ("video", "rounds", "source", "split", "group", "set", "dur"):
    ap.add_argument("--" + k, required=True)
ap.add_argument("--start", type=int, default=60); ap.add_argument("--step", type=int, default=15); ap.add_argument("--note", default=""); ap.add_argument("--cap", default="6"); ap.add_argument("--zooms", default="1.0"); ap.add_argument("--crops", default=""); ap.add_argument("--roi", default=""); ap.add_argument("--chains", default="")
a = ap.parse_args()
os.makedirs("data/harvest/pgn", exist_ok=True)
pg = []
for r in a.rounds.split(","):
    p = f"data/harvest/pgn/{r}.pgn"
    if not os.path.exists(p):
        urllib.request.urlretrieve(f"https://lichess.org/api/broadcast/round/{r}.pgn", p)
    pg.append(p)
fd = f"data/harvest/scan/{a.video}"; rd = f"data/harvest/reads/{a.video}.jsonl"; ac = f"data/harvest/reads/{a.video}_acc.jsonl"
ts = list(range(a.start, int(a.dur) - 30, a.step))
have = {int(f[:6]) for f in os.listdir(fd) if f.endswith(".jpg")} if os.path.isdir(fd) else set()
todo = [t for t in ts if t not in have]
if todo:
    r = subprocess.run([PY, f"{H}/fetch.py", "at", a.video, fd] + [str(t) for t in todo], capture_output=True, text=True)
    if r.returncode or "blocked" in r.stderr:
        print("fetch problem", r.stderr[-300:]); sys.exit(2)
subprocess.run(["dibs", "run", "--cpus", "2", "--mem", "3G", "--vram", "2G", "--time", "10m", "--name", f"read-{a.video}", "--", PY, f"{H}/read_frames.py", "--frames", fd, "--out", rd, "--zooms", a.zooms], check=True)
subprocess.run([PY, f"{H}/align.py", "--reads", rd, "--pgn", ",".join(pg), "--out", ac], check=True)
subprocess.run([PY, f"{H}/finalize.py", "--acc", ac, "--frames", fd, "--video", a.video, "--source", a.source, "--split", a.split, "--group", a.group, "--set", a.set, "--cap", a.cap, "--note", a.note], check=True)
