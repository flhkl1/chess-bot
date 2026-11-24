"""Metadata-only discovery (NO video download): YouTube search for earlier editions of over-the-board events, and Twitch channel archives.
Usage: discover_yt.py <out.jsonl>. Polite: 3 s between calls, <= 8 results per query, keeps duration >= 1.5 h."""
import json, subprocess, sys, time
YT = '/home/andrew/.local/bin/yt-dlp'
EVENTS = ['Norway Chess', 'Sinquefield Cup', 'Candidates Tournament', 'Tata Steel Chess', 'Chess Olympiad', 'World Rapid and Blitz Championship', 'Superbet Chess Classic Romania', 'Grenke Chess Classic',
          'Gashimov Memorial', 'Prague International Chess Festival', 'Biel Chess Festival', 'Schachbundesliga', 'Championnat de France d\'echecs', 'FIDE World Cup chess', 'Grand Chess Tour Zagreb', 'Saint Louis Rapid and Blitz',
          'Qatar Masters chess', 'Dubai Open chess', 'Gibraltar Chess Festival', 'Reykjavik Open chess', 'London Chess Classic', 'Isle of Man chess', 'European Individual Chess Championship', 'US Chess Championship Saint Louis']
YEARS = ['2022', '2023', '2024', '2025']
CH = ['chess', 'chess24', 'fide', 'saintlouischessclub', 'norwaychess', 'tatasteelchess', 'grenkechess', 'chessbaseindia', 'gmnaroditsky', 'chesscom']  # Twitch candidates, most will not exist or be online-only
def run(args):
    try:
        r = subprocess.run([YT] + args, capture_output=True, text=True, timeout=120)
        return [json.loads(l) for l in r.stdout.splitlines() if l.startswith('{')]
    except Exception:
        return []
out = open(sys.argv[1], 'a')
for ev in EVENTS:
    for y in YEARS:
        for e in run(['--flat-playlist', '-j', f'ytsearch6:{ev} {y} live round']):
            if (e.get('duration') or 0) >= 5400:
                out.write(json.dumps(dict(src='youtube', q=f'{ev} {y}', id=e['id'], title=e.get('title'), channel=e.get('channel') or e.get('uploader'), dur=e.get('duration'), url=e.get('url') or e.get('webpage_url'))) + '\n'); out.flush()
        time.sleep(3)
for c in CH:
    for e in run(['--flat-playlist', '--playlist-end', '25', '-j', f'https://www.twitch.tv/{c}/videos?filter=archives&sort=time']):
        if (e.get('duration') or 0) >= 5400:
            out.write(json.dumps(dict(src='twitch', q=c, id=e['id'], title=e.get('title'), channel=c, dur=e.get('duration'), url=e.get('url') or e.get('webpage_url'))) + '\n'); out.flush()
    time.sleep(3)
