"""Download candidate images (resized to <=1600 px, jpg q90) for cands_*.jsonl rows; writes index.jsonl with local paths. Usage: fetch_cc_images.py <cc dir> <out dir> [--max N]"""
import json, sys, io, urllib.request, pathlib, time, glob, hashlib
from PIL import Image
cc, out = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True)
idx = out / 'index.jsonl'; have = {json.loads(l)['id'] for l in open(idx)} if idx.exists() else set()
mx = int(sys.argv[sys.argv.index('--max') + 1]) if '--max' in sys.argv else 10**9
n = 0
with open(idx, 'a') as f:
    for fp in sorted(glob.glob(str(cc / 'cands_*.jsonl'))):
        for l in open(fp):
            r = json.loads(l); rid = str(r['id'])
            if rid in have or n >= mx: continue
            try:
                u = r['thumb'] if r['src'] == 'commons' and r.get('thumb') else r['url']
                d = urllib.request.urlopen(urllib.request.Request(u, headers={'User-Agent': 'cs180-chess-research/0.1'}), timeout=30).read()
                im = Image.open(io.BytesIO(d)).convert('RGB'); im.thumbnail((1600, 1600))
                loc = out / (r['src'] + '_' + hashlib.md5(rid.encode()).hexdigest()[:12] + '.jpg'); im.save(loc, quality=90)
                r['local'] = str(loc); r['key'] = loc.stem; f.write(json.dumps(r) + '\n'); f.flush(); have.add(rid); n += 1
            except Exception: pass
            time.sleep(0.3)
print(n)
