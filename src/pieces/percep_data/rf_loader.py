"""Loader for a Roboflow COCO export (<root>/{train,valid,test}/_annotations.coco.json) for datascale/boxsets/boxlabel.py (--source rfcoco).
Class names are mapped to our ids (1-6 white PNBRQK, 7-12 black pnbrqk) by name; a project is usable only when all 12 classes map unambiguously (cls_map() returns None otherwise), so a corrupted
class file (README text, bare numbers) is refused instead of guessed. Augmentation copies share the Roboflow source prefix of the file name (group), prep() keeps one per group."""
import glob, json, os, re
PT = {'pawn': 0, 'knight': 1, 'horse': 1, 'bishop': 2, 'rook': 3, 'castle': 3, 'queen': 4, 'king': 5}
ABBR = {c + t: (ci, ti) for ci, c in enumerate('wb') for t, ti in (('p', 0), ('kn', 1), ('b', 2), ('r', 3), ('q', 4), ('k', 5))}  # the 12 codes WP WKN WB WR WQ WK / BP BKN BB BR BQ BK are read only as a complete set (a lone 'BK' stays unmappable)
def parse(name):
    n = re.sub(r'[^a-z]+', ' ', name.lower()).strip(); toks = n.split()
    col = None; typ = None
    for t in toks:
        if t in ('white', 'w', 'wh'): col = 0
        elif t in ('black', 'b', 'bl', 'blk'): col = 1
        elif t in PT: typ = PT[t]
        elif len(t) > 3 and t[0] in 'wb' and t[1:] in PT: col, typ = (0 if t[0] == 'w' else 1), PT[t[1:]]
        elif len(t) > 5 and t[:5] in ('white',) and t[5:] in PT: col, typ = 0, PT[t[5:]]
        elif len(t) > 5 and t[:5] in ('black',) and t[5:] in PT: col, typ = 1, PT[t[5:]]
    if col is None or typ is None: return None
    return col * 6 + typ + 1
def cls_map(cats):
    if sorted(c['name'].strip().lower() for c in cats) == sorted(ABBR):
        return {c['id']: ABBR[c['name'].strip().lower()][0] * 6 + ABBR[c['name'].strip().lower()][1] + 1 for c in cats}
    m = {c['id']: parse(c['name']) for c in cats}; ids = [v for v in m.values() if v]
    return m if len(set(ids)) == 12 and len(ids) == 12 else None
def load_rfyolo(root):
    import yaml
    y = yaml.safe_load(open(f'{root}/data.yaml')); names = y['names']; names = [names[k] for k in sorted(names)] if isinstance(names, dict) else names
    cmap = cls_map([dict(id=i, name=n) for i, n in enumerate(names)])
    if cmap is None: raise SystemExit(f'{root}: class names do not map to 12 pieces: {[n[:20] for n in names]}')
    import cv2
    for split in ('train', 'valid', 'test'):
        for p in sorted(glob.glob(f'{root}/{split}/images/*.jpg')):
            im = cv2.imread(p); H, W = im.shape[:2]; lab = p.replace('/images/', '/labels/')[:-4] + '.txt'; boxes = []
            if os.path.exists(lab):
                for ln in open(lab):
                    t = ln.split()
                    if len(t) >= 5:
                        c, xc, yc, w, h = int(t[0]), *map(float, t[1:5]); boxes.append((cmap.get(c), (xc - w / 2) * W, (yc - h / 2) * H, (xc + w / 2) * W, (yc + h / 2) * H))
            orig = os.path.basename(p).split('_jpg.rf.')[0]
            yield dict(id=f"rf_{os.path.basename(root)[:18]}_{orig[:14]}", group=orig, jpg=open(p, 'rb').read(), boxes=boxes, orig_split=split)
def load_rfauto(root):
    return load_rfcoco(root) if os.path.exists(f'{root}/train/_annotations.coco.json') else load_rfyolo(root)
def load_rfcoco(root):
    cmap = None
    for split in ('train', 'valid', 'test'):
        p = f'{root}/{split}/_annotations.coco.json'
        if not os.path.exists(p): continue
        d = json.load(open(p)); cmap = cmap or cls_map(d['categories'])
        if cmap is None: raise SystemExit(f'{root}: class names do not map to 12 pieces: {[c["name"][:20] for c in d["categories"]]}')
        by = {}
        for a in d['annotations']: by.setdefault(a['image_id'], []).append(a)
        for im in d['images']:
            orig = im['file_name'].split('_jpg.rf.')[0]; boxes = []
            for a in by.get(im['id'], []):
                x, y, w, h = a['bbox']; boxes.append((cmap.get(a['category_id']), x, y, x + w, y + h))
            yield dict(id=f"rf_{os.path.basename(root)[:18]}_{orig[:14]}", group=orig, jpg=open(f"{root}/{split}/{im['file_name']}", 'rb').read(), boxes=boxes, orig_split=split)
