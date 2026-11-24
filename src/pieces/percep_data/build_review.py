"""build_review.py <out queue.jsonl> : every labelled square (human-labelled boards of the folded batches) where the user's label differs from the DINOv2-L prefill's first guess,
as one label_ui queue grouped by board. Per square: both candidates as the two guesses in random order, item["shown"] = "you: X / model: Y". New unique qids rvBB_SS;
each item keeps src_queue, src_qid, manifest_file, manifest_path, user_label, model_guess so fold_review.py can write the new answer back (new wins, label_history keeps both).
Novelty boards, bad boards and hidden (x) squares are not included."""
import json, os, random, sys
L = '.PNBRQKpnbrqk'; NM = ['Empty', 'pawn', 'knight', 'bishop', 'rook', 'queen', 'king']
def nm(c): return 'Empty' if c == 0 else ('White ' if c <= 6 else 'Black ') + NM[c if c <= 6 else c - 6]
C = os.path.expanduser('~/.cache/claude-scratch/percep-data'); H = 'data/harvest/'
def mkey(manifest, field='path'): return {os.path.basename(json.loads(l)[field]): json.loads(l) for l in open(manifest)}
lr_sel = {json.loads(l)['local']: json.loads(l)['key'] for l in open(C + '/lr_sel/index.jsonl')}
lr_sel2 = {json.loads(l)['local']: json.loads(l)['key'] for l in open(C + '/pool/sel2.jsonl')}
SRC = [  # (name, queue dir, fold file, manifest file, image -> manifest path)
    ('batch1 LeRobot', 'queue_lr', 'fold_lr1.jsonl', 'dataset/manifests/lerobot_hf_human_labelled.jsonl', lambda im: 'images/lerobot_hf/' + lr_sel[im]),
    ('cc12 CC', 'queue_cc12', 'fold_cc12.jsonl', 'dataset/manifests/cc_photos_human_labelled.jsonl', lambda im: 'images/cc_photos/' + os.path.basename(im)),
    ('nlc LaCrosse', 'queue_nlc', 'fold_nlc.jsonl', 'dataset/manifests/lacrosse_chessvision_human_labelled.jsonl', lambda im: 'images/lacrosse_chessvision/' + os.path.basename(im)),
    ('lr2 LeRobot', 'queue_lr2', 'fold_lr2.jsonl', 'dataset/manifests/lerobot_hf_human_labelled.jsonl', lambda im: 'images/lerobot_hf/' + lr_sel2[im]),
    ('cc2 CC', 'queue_cc2', 'fold_cc2.jsonl', 'dataset/manifests/cc_photos_human_labelled.jsonl', lambda im: 'images/cc_photos/' + os.path.basename(im)),
]
rng = random.Random(7); items = []; boards = []; stat = []
for name, qd, fold, man, tomp in SRC:
    Q = [json.loads(l) for l in open(H + qd + '/queue.jsonl')]; A = {}
    for l in open(H + qd + '/answers.jsonl'):
        a = json.loads(l)
        if a.get('answer') is None: A.pop(a['qid'], None)
        else: A[a['qid']] = a
    by = {(q['image'], q['sq']): q for q in Q}
    for fr in (json.loads(l) for l in open(C + '/' + fold)):
        im = fr['image']; rows = []
        for sq in range(64):
            q = by[(im, sq)]; a = A.get(q['qid'])
            if a is None or not isinstance(a['answer'], int): continue
            g = q['guesses'][0][0]
            if g != a['answer']: rows.append((q, sq, a['answer'], g))
        if not rows: continue
        bi = len(boards); boards.append((name, im)); stat.append((name, os.path.basename(im), len(rows)))
        for q, sq, u, g in rows:
            c = [u, g]; rng.shuffle(c)
            items.append(dict(qid=f"rv{bi:02d}_{sq:02d}", image=im, corners=q['corners'], sq=sq, guesses=[[c[0], 1.0, 'candidate'], [c[1], 1.0, 'candidate']], labels=None,
                              group=f"board {bi + 1}/@N@: {name} {os.path.basename(im)[:34]}", shown=f"you: {nm(u)} / model: {nm(g)}", note='review1: user label vs model first guess',
                              src_queue=qd, src_qid=q['qid'], manifest_file=man, manifest_path=tomp(im), user_label=u, model_guess=g))
for it in items: it['group'] = it['group'].replace('@N@', str(len(boards)))
os.makedirs(os.path.dirname(sys.argv[1]), exist_ok=True)
open(sys.argv[1], 'w').write(''.join(json.dumps(i) + '\n' for i in items))
print(len(items), 'squares on', len(boards), 'boards'); print(stat)
