"""Metadata-only discovery (NO video download) of YouTube videos that film a physical chess board from directly above. 3 s between searches; keeps 4-120 min videos; one candidate list per query.
Usage: discover_overhead.py <out.jsonl>."""
import json, subprocess, sys, time
YT = '/home/andrew/.local/bin/yt-dlp'
QS = ['chess overhead camera real board', 'chess top down camera over the board game', 'chess overhead view physical board pieces', 'chess lesson overhead camera physical board', 'chess endgame lesson real board top view',
      'chess puzzle physical board from above', 'chess game timelapse overhead camera', 'blitz chess over the board overhead camera', 'chess club game filmed from above', 'chess tournament game top camera physical board',
      'chess set review overhead camera', 'chess opening lesson real board camera above', 'chess game with analog clock overhead view', 'chess world championship top camera board', 'wooden chess board overhead shot game',
      'chess ASMR overhead real board', 'chess vs stranger over the board overhead', 'chess game recorded from top down phone camera', 'chess cam over the board GM game']
seen = {}
with open(sys.argv[1], 'w') as f:
    for q in QS:
        r = subprocess.run([YT, '--flat-playlist', '-j', f'ytsearch12:{q}'], capture_output=True, text=True, timeout=180)
        for l in r.stdout.splitlines():
            if not l.startswith('{'): continue
            e = json.loads(l); d = e.get('duration') or 0
            if e['id'] in seen or not (240 <= d <= 7200): continue
            seen[e['id']] = 1
            f.write(json.dumps(dict(id=e['id'], q=q, title=e.get('title'), channel=e.get('channel') or e.get('uploader'), dur=d, url=e.get('url') or e.get('webpage_url'))) + '\n'); f.flush()
        print(q, len(seen), flush=True); time.sleep(3)
