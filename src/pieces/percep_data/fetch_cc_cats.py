"""Wikimedia Commons category crawl (depth <= 2) for chess photos: category members -> file titles -> imageinfo (extmetadata licence/author, 1024 px thumb). Keeps CC / public-domain jpg.
Appends rows (same schema as fetch_cc.py) to <out>/cands_commonscat.jsonl, skipping ids already in cands_*.jsonl. Polite: UA, 1 req/s."""
import json, re, sys, time, urllib.parse, urllib.request, glob, pathlib
UA = 'cs180-chess-research/0.1 (course project; CC image survey)'
def get(p):
    for t in range(4):
        try: return json.load(urllib.request.urlopen(urllib.request.Request('https://commons.wikimedia.org/w/api.php?' + urllib.parse.urlencode(dict(p, format='json')), headers={'User-Agent': UA}), timeout=40))
        except Exception: time.sleep(2 + 3 * t)
SEEDS = ['Chess sets', 'Chess pieces', 'Chessboards', 'Chess games', 'People playing chess', 'Chess tournaments', 'Chess clubs', 'Chess in art', 'Chess variants', 'Chess by country', 'Chess equipment', 'Chess problems', 'Blitz chess', 'Chess at schools', 'Outdoor chess', 'Giant chess', 'Travel chess sets', 'Wooden chess sets', 'Chess opening positions', 'Chess positions']
out = pathlib.Path(sys.argv[1]); seen = set()
for f in glob.glob(str(out / 'cands_*.jsonl')): seen |= {str(json.loads(l)['id']) for l in open(f)}
cats, queue, files = set(), [(s, 0) for s in SEEDS], {}
while queue:
    c, d = queue.pop(0); c = 'Category:' + c if not c.startswith('Category:') else c
    if c in cats: continue
    cats.add(c); cont = {}
    while True:
        r = get(dict(action='query', list='categorymembers', cmtitle=c, cmlimit=500, cmtype='file|subcat', **cont)); time.sleep(0.8)
        if not r: break
        for m in r['query']['categorymembers']:
            if m['ns'] == 14 and d < 1 and len(cats) + len(queue) < 260: queue.append((m['title'], d + 1))
            elif m['ns'] == 6 and re.search(r'\.jpe?g$', m['title'], re.I): files[m['pageid']] = m['title']
        if 'continue' not in r: break
        cont = r['continue']
    print(len(cats), 'cats', len(files), 'files', flush=True)
ids = [i for i in files if str(i) not in seen]; print('new file ids', len(ids), flush=True)
n = 0
with open(out / 'cands_commonscat.jsonl', 'a') as fo:
    for k in range(0, len(ids), 40):
        r = get(dict(action='query', pageids='|'.join(map(str, ids[k:k + 40])), prop='imageinfo', iiprop='url|extmetadata|size|mime', iiurlwidth=1024)); time.sleep(1.0)
        for pg in ((r or {}).get('query', {}).get('pages', {}) or {}).values():
            ii = (pg.get('imageinfo') or [{}])[0]; md = ii.get('extmetadata', {}); lic = md.get('LicenseShortName', {}).get('value') or ''
            if not ii.get('mime', '').startswith('image/jp') or not (lic.startswith('CC') or 'Public domain' in lic or lic == 'PD'): continue
            n += 1; fo.write(json.dumps(dict(src='commons', id=pg['pageid'], url=ii['url'], thumb=ii.get('thumburl'), landing=ii.get('descriptionurl'), title=pg['title'], creator=re.sub('<[^>]+>', '', md.get('Artist', {}).get('value', '')),
                                             license=lic, license_url=md.get('LicenseUrl', {}).get('value'), w=ii.get('width'), h=ii.get('height'), cats=md.get('Categories', {}).get('value', '')[:200], query='category crawl')) + '\n')
        fo.flush()
print('kept', n)
