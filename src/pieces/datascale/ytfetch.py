"""Polite, locked, cookie'd download of one video as the HF datasets' crop scripts want it (same format string as crop_yunker.py).
  python ytfetch.py VIDEO_ID OUT_DIR [W H]   -> prints the file path or exits 1. Never logs cookies."""
import subprocess, sys, time
COOKIES = "chromium:/home/andrew/snap/chromium/common/chromium/Default"
vid, out = sys.argv[1], sys.argv[2]
w, h = (int(sys.argv[3]), int(sys.argv[4])) if len(sys.argv) > 4 else (1280, 720)
fmt = f"bv*[height={h}][width={w}][vcodec^=avc1]/bv*[height={h}][width={w}]/bv*[height={h}]"
cmd = ["flock", "/tmp/yt.lock", "bash", "-c",
       'yt-dlp --cookies-from-browser "$0" --no-update -q --no-warnings -f "$1" -o "$2/$3.%(ext)s" --print after_move:filepath --sleep-requests 1 -- "$3"; rc=$?; sleep 10; exit $rc',
       COOKIES, fmt, out, vid]
r = subprocess.run(cmd, stdout=subprocess.PIPE, text=True)
l = r.stdout.strip().splitlines()
if r.returncode or not l:
    sys.exit(1)
print(l[-1])
