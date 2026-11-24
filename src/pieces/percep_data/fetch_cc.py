"""Harvest CC-licensed chess photo candidates: Openverse (anonymous, <=240 results/query, indexes Flickr etc.) and Wikimedia Commons (extmetadata licence/author).
Writes <out>/cands.jsonl rows {src,id,url,thumb,landing,title,creator,license,license_version,license_url,w,h,query}. Only CC / public-domain licences kept.
Downloads happen later (fetch_cc_images). Polite: UA, 1 req/s, back off on 429/5xx."""
import json, sys, time, urllib.request, urllib.parse, pathlib, itertools
UA = 'cs180-chess-research/0.1 (course project; CC image survey)'
def get(url, tries=5):
    for t in range(tries):
        try:
            return json.load(urllib.request.urlopen(urllib.request.Request(url, headers={'User-Agent': UA}), timeout=40))
        except Exception as e:
            time.sleep(2 + 4 * t)
    return None
BASE = ['chess', 'chessboard', 'chess game', 'chess pieces', 'chess set', 'chess match', 'chess tournament', 'playing chess', 'chess club', 'chess position']
MOD = ['', 'dark', 'night', 'candle', 'lamp', 'sunset', 'backlit', 'shadow', 'outdoor', 'park', 'cafe', 'wooden', 'glass', 'plastic', 'travel', 'blue', 'red', 'metal', 'stone', 'marble', 'close up', 'macro', 'top view', 'overhead', 'children', 'school', 'blitz', 'endgame', 'vintage', 'handmade', 'street', 'library', 'bar', 'home', 'table', 'giant', 'magnetic', 'folding', 'tournament hall', 'olympiad']
QS = []
for b in BASE:
    for m in MOD: QS.append((b + ' ' + m).strip())
def openverse(out, q, seen):
    n = 0
    for page in range(1, 13):
        d = get('https://api.openverse.org/v1/images/?' + urllib.parse.urlencode(dict(q=q, page=page, page_size=20, category='photograph', license_type='all-cc', mature='false')))
        time.sleep(1.0)
        if not d or not d.get('results'): break
        for r in d['results']:
            if r['id'] in seen: continue
            seen.add(r['id']); n += 1
            out.write(json.dumps(dict(src='openverse', id=r['id'], url=r['url'], thumb=r.get('thumbnail'), landing=r.get('foreign_landing_url'), title=r.get('title'), creator=r.get('creator'),
                      license=r.get('license'), license_version=r.get('license_version'), license_url=r.get('license_url'), w=r.get('width'), h=r.get('height'), provider=r.get('provider'), query=q)) + '\n')
        out.flush()
        if page >= d.get('page_count', 1): break
    return n
def commons(out, q, seen):
    n = 0; cont = {}
    for _ in range(6):
        p = dict(action='query', generator='search', gsrsearch=q + ' filetype:bitmap', gsrnamespace=6, gsrlimit=50, prop='imageinfo', iiprop='url|extmetadata|size|mime', iiurlwidth=1024, format='json', **cont)
        d = get('https://commons.wikimedia.org/w/api.php?' + urllib.parse.urlencode(p)); time.sleep(1.0)
        if not d: break
        for pg in (d.get('query', {}).get('pages', {}) or {}).values():
            ii = (pg.get('imageinfo') or [{}])[0]; md = ii.get('extmetadata', {}); lic = (md.get('LicenseShortName', {}).get('value') or '')
            if pg['pageid'] in seen or not ii.get('mime', '').startswith('image/jp') or not (lic.startswith('CC') or 'Public domain' in lic or lic == 'PD'): continue
            seen.add(pg['pageid']); n += 1
            import re
            out.write(json.dumps(dict(src='commons', id=pg['pageid'], url=ii['url'], thumb=ii.get('thumburl'), landing=ii.get('descriptionurl'), title=pg['title'], creator=re.sub('<[^>]+>', '', md.get('Artist', {}).get('value', '')),
                      license=lic, license_url=md.get('LicenseUrl', {}).get('value'), w=ii.get('width'), h=ii.get('height'), cats=md.get('Categories', {}).get('value', '')[:200], query=q)) + '\n')
        out.flush()
        if 'continue' not in d: break
        cont = d['continue']
    return n
if __name__ == '__main__':
    o = pathlib.Path(sys.argv[1]); o.mkdir(parents=True, exist_ok=True); which = sys.argv[2]
    seen = set(); path = o / f'cands_{which}.jsonl'
    if path.exists(): seen = {json.loads(l)['id'] for l in open(path)}
    done = set(open(o / f'done_{which}.txt').read().split('\n')) if (o / f'done_{which}.txt').exists() else set()
    with open(path, 'a') as out:
        for q in QS:
            if q in done: continue
            n = (openverse if which == 'openverse' else commons)(out, q, seen)
            open(o / f'done_{which}.txt', 'a').write(q + '\n'); print(which, q, n, len(seen), flush=True)
