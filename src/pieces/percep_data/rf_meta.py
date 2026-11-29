"""rf_meta.py <survey json> <out jsonl>: per Roboflow project (from the Universe survey) the project API metadata: images, licence, class names with box counts, so boxes per image and clean 12-class naming can be computed before any download. Key read at runtime, never printed."""
import json, os, sys, time, urllib.request
KEY = open(os.path.expanduser('~/.config/chess-bot-keys/roboflow_api_key')).read().strip()
S = json.load(open(sys.argv[1]))['roboflow']; done = set()
if os.path.exists(sys.argv[2]): done = {json.loads(l)['url'] for l in open(sys.argv[2])}
with open(sys.argv[2], 'a') as f:
    for r in S:
        if r['url'] in done or r['images'] < 150: continue
        slug = r['url'].split('.com/')[1]
        try:
            d = json.load(urllib.request.urlopen(urllib.request.Request(f'https://api.roboflow.com/{slug}?api_key={KEY}', headers={'User-Agent': 'cs180-research'}), timeout=60)); p = d['project']
            f.write(json.dumps(dict(url=r['url'], slug=slug, images=p.get('images'), license=p.get('license'), type=p.get('type'), classes=p.get('classes'), versions=len(d.get('versions', [])), name=p.get('name'))) + '\n'); f.flush()
        except Exception as e: pass
        time.sleep(0.4)
