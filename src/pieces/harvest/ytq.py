"""Direct YouTube searches for long chess stream videos (>= 1.5 h), polite and sequential.
  python ytq.py "query1;query2;..." -> data/harvest/disc/cands2.jsonl  (query, video, title, channel, dur)"""
import json, re, subprocess, sys, time, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fetch as F
COOKIES = "chromium:/home/andrew/snap/chromium/common/chromium/Default"
CH = re.compile(r"chess|ajedrez|xadrez|szach|šah|schach|échecs|echecs|scacchi|sakk|satranç|шахмат|schaken|象棋|mistrzostw|olympiad|open|blitz|rapid", re.I)
f = "data/harvest/disc/cands2.jsonl"
seen = {json.loads(l)["video"] for l in open(f)} if os.path.exists(f) else set()
with open(f, "a") as fo:
    for q in sys.argv[1].split(";"):
        r = F.ytdlp_locked(["yt-dlp", "--cookies-from-browser", COOKIES, "--no-update", "--flat-playlist", "--print", "%(id)s|%(duration)s|%(channel)s|%(title)s", f"ytsearch12:{q}"])
        n = 0
        for l in r.stdout.splitlines():
            p = l.split("|", 3)
            if len(p) < 4 or not p[1].isdigit() or int(p[1]) < 5400 or p[0] in seen or not CH.search(p[3] + p[2]):
                continue
            seen.add(p[0]); n += 1
            fo.write(json.dumps({"q": q, "video": p[0], "dur": int(p[1]), "channel": p[2], "title": p[3]}) + "\n")
        fo.flush(); print(q, n, flush=True); time.sleep(4)
