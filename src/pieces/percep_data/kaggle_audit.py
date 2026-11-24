"""Audit Kaggle image datasets without bulk download: description, file listing (extensions, label files), and ~12 sample images (single-file downloads, evenly spread).
Token read at runtime, never printed. Usage: kaggle_audit.py <out dir> owner/slug ..."""
import json, os, sys, urllib.parse, urllib.request, collections, io
from PIL import Image
K = open(os.path.expanduser('~/.config/chess-bot-keys/kaggle_api_token')).read().strip()
H = {'Authorization': 'Bearer ' + K, 'User-Agent': 'cs180-research'}
def get(u, raw=False):
    d = urllib.request.urlopen(urllib.request.Request(u, headers=H), timeout=60).read()
    return d if raw else json.loads(d)
out = sys.argv[1]; os.makedirs(out, exist_ok=True); rep = {}
for ds in sys.argv[2:]:
    r = {}
    try:
        v = get(f'https://www.kaggle.com/api/v1/datasets/view/{ds}')
        r['title'] = v.get('titleNullable'); r['license'] = v.get('licenseNameNullable'); r['bytes'] = v.get('totalBytesNullable'); r['desc'] = (v.get('descriptionNullable') or '')[:600]
        files = []; tok = ''
        for _ in range(6):
            d = get(f'https://www.kaggle.com/api/v1/datasets/list/{ds}' + (f'?pageToken={urllib.parse.quote(tok)}' if tok else ''))
            files += [f['name'] for f in d.get('datasetFiles', [])]; tok = d.get('nextPageTokenNullable') or ''
            if not tok: break
        r['n_files_listed'] = len(files); r['more'] = bool(tok)
        r['ext'] = dict(collections.Counter(os.path.splitext(f)[1].lower() for f in files).most_common(6)); r['sample_names'] = files[:3] + files[len(files) // 2:len(files) // 2 + 2]
        imgs = [f for f in files if f.lower().endswith(('.jpg', '.jpeg', '.png'))]
        step = max(1, len(imgs) // 12); k = 0
        for f in imgs[::step][:12]:
            try:
                b = get(f'https://www.kaggle.com/api/v1/datasets/download/{ds}?fileName={urllib.parse.quote(f)}', raw=True)
                im = Image.open(io.BytesIO(b)).convert('RGB'); im.thumbnail((640, 640)); im.save(f"{out}/{ds.replace('/', '__')}_{k:02d}.jpg"); k += 1
            except Exception as e: pass
        r['samples'] = k
    except Exception as e:
        r['error'] = repr(e)[:120]
    rep[ds] = r; print(ds, {a: b for a, b in r.items() if a != 'desc'}, flush=True)
json.dump(rep, open(out + '/audit.json', 'w'), indent=1)
