"""build_review2.py <ids.jsonl> <out queue.jsonl>: the squares where percep-model's new reader is above 0.99 confident but disagrees with the user's FINAL label (CC boards).
ids.jsonl lines: {"path": "images/cc_photos/commons_xxx.jpg" (or "key"/"image" = that file name), "sq": 0-63, "reader": class id 0-12 [, "conf": 0.99+]}.
Per square the two candidates (final label, reader) in random order; shown = "final: X / reader (99%+): Y". Grouped by board; qids r2BB_SS. Board image: the CC image copy in scratch (ccsel), corners from the manifest."""
import json, os, random, sys
NM = ['Empty', 'pawn', 'knight', 'bishop', 'rook', 'queen', 'king']
def nm(c): return 'Empty' if c == 0 else ('White ' if c <= 6 else 'Black ') + NM[c if c <= 6 else c - 6]
C = os.path.expanduser('~/.cache/claude-scratch/percep-data')
MFS = ['dataset/manifests/cc_photos_human_labelled.jsonl', 'dataset/manifests/lacrosse_chessvision_human_labelled.jsonl', 'dataset/manifests/lerobot_hf_human_labelled.jsonl']
ROWS = [(mf, json.loads(l)) for mf in MFS for l in open(mf)]
ids = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
def base(d): return d.get('board') or d.get('path') or d.get('key') or d.get('image')  # a manifest path, or its file name (suffix match; must be unique)
def find(b):
    hit = [(mf, r) for mf, r in ROWS if r['path'] == b or r['path'].endswith('/' + b)]
    assert len(hit) == 1, f'{b}: {len(hit)} manifest rows match'
    return hit[0]
def local(r):
    k = r['path'].split('/', 2)[-1]
    for c in (f"{C}/ccsel/{os.path.basename(r['path'])}", f"{C}/nlc_small/{os.path.basename(r['path'])}", f"{C}/pool/{k}", f"{C}/lr_sel/{k.replace('/', '__')}"):
        if os.path.exists(c): return c
    raise FileNotFoundError(r['path'])
boards = []
for d in ids:
    if base(d) not in boards: boards.append(base(d))
rng = random.Random(17); out = []
for d in sorted(ids, key=lambda d: (boards.index(base(d)), d['sq'])):
    b = base(d); MF, r = find(b); fin = r['labels'][d['sq']]; rd = d['reader']; bi = boards.index(b)
    assert fin >= 0, 'final label is hidden'
    c = [fin, rd]; rng.shuffle(c)
    out.append(dict(qid=f"r2{bi:02d}_{d['sq']:02d}", image=local(r), corners=r['corners'], sq=d['sq'], guesses=[[c[0], 1.0, 'candidate'], [c[1], 1.0, 'candidate']], labels=None,
                    group=f"board {bi + 1}/{len(boards)}: new reader vs your final label, {os.path.basename(b)[:30]}", shown=f"final: {nm(fin)} / reader (99%+): {nm(rd)}", note='review2: confident new-reader disagreement',
                    manifest_file=MF, manifest_path=r['path'], final_label=fin, reader=rd, conf=d.get('p', d.get('conf'))))
os.makedirs(os.path.dirname(sys.argv[2]), exist_ok=True)
open(sys.argv[2], 'w').write(''.join(json.dumps(i) + '\n' for i in out)); print(len(out), 'squares on', len(boards), 'boards')
