"""rf_to_manifest.py <rows.jsonl> <stage dir> <slug> <set_id> <physical_type> <light> <angle_bin> <out manifest.jsonl>: accepted boxlabel rows -> manifest rows (label_source roboflow_boxes, tags, licence per row)
and copies the accepted jpgs to <stage>/../upload/<set_id>/ (for the Drive upload)."""
import json, os, shutil, sys
rows, stage, slug, set_id, ptype, light, angle, out = sys.argv[1:9]
meta = {json.loads(l)['slug']: json.loads(l) for l in open(os.path.expanduser('~/.cache/claude-scratch/percep-data/rf/meta.jsonl'))}[slug]
up = os.path.join(os.path.dirname(stage), 'upload', set_id); os.makedirs(up, exist_ok=True); n = 0
with open(out, 'w') as f:
    for l in open(rows):
        r = json.loads(l)
        if r['status'] != 'accept': continue
        shutil.copy(f"{stage}/{r['id']}.jpg", f"{up}/{r['id']}.jpg"); n += 1
        f.write(json.dumps(dict(path=f"images/roboflow/{set_id}/{r['id']}.jpg", store='drive', source='roboflow_universe', project=slug, url=f"https://universe.roboflow.com/{slug}", author=slug.split('/')[0], licence=meta['license'],
                                corners=r['corners'], labels=r['labels'], label_source='roboflow_boxes', checks=dict(agree=r['agree'], margin=r['margin'], parity=bool(r['parity']), orient=r.get('orient'), cls_agree=r.get('cls_agree')),
                                set_id=set_id, physical_type=ptype, light=light, angle_bin=angle, split='unassigned', use='train_ok after set split; roboflow_boxes labels are excluded from tuning and from held-out numbers')) + '\n')
print(n, 'accepted rows ->', out)
