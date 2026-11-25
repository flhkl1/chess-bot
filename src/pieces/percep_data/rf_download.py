"""rf_download.py <workspace/project> <outdir>: download the smallest-version COCO export of a Roboflow Universe project (key read at runtime, never printed),
extract, print categories and image/annotation counts, write a 20-image box overlay sheet <outdir>/<slug>/sheet.png."""
import json, os, sys, urllib.request, zipfile, io, random, shutil
KEY = open(os.path.expanduser('~/.config/chess-bot-keys/roboflow_api_key')).read().strip()
slug, out = sys.argv[1], sys.argv[2]
def api(u): return json.load(urllib.request.urlopen(urllib.request.Request(u + ('&' if '?' in u else '?') + 'api_key=' + KEY, headers={'User-Agent': 'cs180-research'}), timeout=90))
info = api(f'https://api.roboflow.com/{slug}')
vs = sorted(info['versions'], key=lambda v: v.get('images', 1e9))
d = os.path.join(out, slug.replace('/', '__')); shutil.rmtree(d, ignore_errors=True); os.makedirs(d)
for v in vs:
    vid = v['id'].split('/')[-1]
    try:
        fmts = [x for x in ('coco', 'yolov8', 'yolov5pytorch', 'yolov7pytorch', 'yolov9', 'yolov11') if x in (v.get('exports') or [])] or ['coco']
        e = api(f'https://api.roboflow.com/{slug}/{vid}/{fmts[0]}')['export']
        z = urllib.request.urlopen(urllib.request.Request(e['link'], headers={'User-Agent': 'cs180-research'}), timeout=600).read()
        zipfile.ZipFile(io.BytesIO(z)).extractall(d)
        print(slug, 'version', vid, 'images in version', v.get('images'), 'zip MB', round(len(z) / 1e6)); break
    except Exception as ex:
        print('version', vid, 'failed', repr(ex)[:100])
else: sys.exit(1)
json.dump(dict(slug=slug, version=vid, license=info['project'].get('license'), name=info['project'].get('name'), url=f'https://universe.roboflow.com/{slug}'), open(d + '/meta.json', 'w'))
import cv2, numpy as np
if not os.path.exists(f'{d}/train/_annotations.coco.json'): print('yolo-format export (no COCO json); sheet skipped'); sys.exit(0)
for sp in ('train', 'valid', 'test'):
    p = f'{d}/{sp}/_annotations.coco.json'
    if os.path.exists(p):
        j = json.load(open(p)); print(sp, len(j['images']), 'images', len(j['annotations']), 'boxes', {c['id']: c['name'] for c in j['categories']})
j = json.load(open(f'{d}/train/_annotations.coco.json')); cats = {c['id']: c['name'] for c in j['categories']}
by = {}
for a in j['annotations']: by.setdefault(a['image_id'], []).append(a)
random.seed(0); ims = random.sample(j['images'], min(20, len(j['images']))); tiles = []
for im in ims:
    x = cv2.imread(f"{d}/train/{im['file_name']}")
    for a in by.get(im['id'], []):
        bx, by_, bw, bh = [int(t) for t in a['bbox']]; cv2.rectangle(x, (bx, by_), (bx + bw, by_ + bh), (0, 255, 0), 2); cv2.putText(x, cats[a['category_id']][:8], (bx, max(by_ - 3, 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
    tiles.append(cv2.resize(x, (400, 300)))
while len(tiles) % 5: tiles.append(np.zeros_like(tiles[0]))
cv2.imwrite(d + '/sheet.png', np.vstack([np.hstack(tiles[i:i + 5]) for i in range(0, len(tiles), 5)]))
