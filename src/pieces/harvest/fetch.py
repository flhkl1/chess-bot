"""Polite YouTube frame fetch: stream URL via yt-dlp (user's Chromium cookies, never printed), then ffmpeg seeks. <= 720p.
  python fetch.py url VIDEO                      -> prints nothing, caches the URL in scratch
  python fetch.py scan VIDEO START DUR STEP OUT  -> frames every STEP s from START for DUR s into OUT/<t>.jpg  (single ffmpeg pass, fps=1/STEP)
  python fetch.py at VIDEO OUT t1 t2 ...         -> single frames"""
import os
import subprocess
import sys

COOKIES = "chromium:/home/andrew/snap/chromium/common/chromium/Default"


def ytdlp_locked(cmd):
    """every yt-dlp call under the shared lock /tmp/yt.lock (agreed with the data-scale agent), 8-15 s pause inside the lock"""
    import fcntl, random, time
    with open("/tmp/yt.lock", "w") as lk:
        fcntl.flock(lk, fcntl.LOCK_EX)
        try:
            return subprocess.run(cmd, capture_output=True, text=True)
        finally:
            time.sleep(random.uniform(8, 15))


def stream_url(video, h=720):
    r = ytdlp_locked(["yt-dlp", "--cookies-from-browser", COOKIES, "--no-update", "-f", f"bv*[height<={h}][ext=mp4]/bv*[height<={h}]", "-g", f"https://www.youtube.com/watch?v={video}"])
    u = r.stdout.strip().splitlines()
    if not u:
        err = r.stderr.lower()
        raise RuntimeError("blocked" if "not a bot" in err or "sign in" in err else "no url: " + r.stderr[-200:].replace("\n", " "))
    return u[0]


def scan(video, start, dur, step, out, h=720):
    os.makedirs(out, exist_ok=True)
    u = stream_url(video, h)
    # name frames by absolute time: use -frame_pts via start offset in the file index
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-ss", str(start), "-t", str(dur), "-skip_frame", "nokey", "-i", u, "-vf", f"fps=1/{step}", "-pix_fmt", "yuvj420p", "-q:v", "3", f"{out}/n%05d.jpg"], check=False)
    fs = sorted(f for f in os.listdir(out) if f.startswith("n"))
    for i, f in enumerate(fs):
        os.replace(f"{out}/{f}", f"{out}/{int(start + i * step):06d}.jpg")
    return len(fs)


def at(video, out, ts, h=720):
    os.makedirs(out, exist_ok=True)
    u = stream_url(video, h)
    for t in ts:
        subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-ss", str(t), "-i", u, "-frames:v", "1", "-pix_fmt", "yuvj420p", "-q:v", "3", f"{out}/{int(t):06d}.jpg"], check=False)


if __name__ == "__main__":
    c = sys.argv[1]
    if c == "scan":
        print(scan(sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5]), sys.argv[6]))
    elif c == "at":
        at(sys.argv[2], sys.argv[3], [float(x) for x in sys.argv[4:]])
