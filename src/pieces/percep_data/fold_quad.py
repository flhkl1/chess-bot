"""fold_quad.py <quad queue> <quad answers> [--apply]: the 4th answer wins; history kept (stage quad). Outcomes: same_as_1st, same_as_2nd, to_model, other, cant (stays hidden for good: label -1, unresolved).
Squares answered with an int get that label; x keeps/sets label -1."""
import collections, json, sys
q = [json.loads(l) for l in open(sys.argv[1])]; A = {}
for l in open(sys.argv[2]):
    if l.strip():
        a = json.loads(l)
        if a.get('answer') is None: A.pop(a['qid'], None)
        else: A[a['qid']] = a
out = collections.Counter(); upd = collections.defaultdict(list); det = []
for it in q:
    a = A.get(it['qid'])
    if a is None: out['unanswered'] += 1; continue
    t = a['answer']; f, s, g = it['first_label'], it['second'], it['model_guess']
    o = 'cant' if not isinstance(t, int) else 'same_as_1st' if t == f else 'same_as_2nd' if (s is not None and t == s) else 'to_model' if t == g else 'other'
    out[o] += 1; det.append((it['manifest_path'][-28:], it['sq'], f, s, it['third'], g, t if isinstance(t, int) else str(t), o))
    upd[(it['manifest_file'], it['manifest_path'])].append(dict(sq=it['sq'], first_label=f, review=s, triple=it['third'], model_guess=g, quad=t if isinstance(t, int) else str(t), outcome=o, stage='quad'))
print(dict(out), 'of', len(q)); [print(' ', d) for d in det]
if '--apply' in sys.argv:
    files = collections.defaultdict(list)
    for (mf, mp), h in upd.items(): files[mf].append((mp, h))
    for mf, lst in files.items():
        rows = [json.loads(l) for l in open(mf)]; idx = {r['path']: r for r in rows}
        for mp, h in lst:
            r = idx[mp]; r.setdefault('label_history', [])
            for e in h:
                if isinstance(e['quad'], int): r['labels'][e['sq']] = e['quad']
                else: r['labels'][e['sq']] = -1; e['unresolved'] = True
                r['label_history'].append(e)
            r['hidden'] = sum(v < 0 for v in r['labels'])
        open(mf, 'w').write(''.join(json.dumps(r) + '\n' for r in rows)); print('updated', mf, len(lst), 'boards')
