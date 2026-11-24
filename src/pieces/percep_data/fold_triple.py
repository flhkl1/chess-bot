"""fold_triple.py <triple queue> <triple answers> [--apply]: the third answer wins. Per square appends {stage: triple} to label_history and sets the label to the third answer
(x keeps the current label, marked unresolved). Counts: kept = third == the 2nd (review) answer; back_to_first = third == the 1st label; to_model = third == the model guess; other; cant."""
import collections, json, sys
q = [json.loads(l) for l in open(sys.argv[1])]; A = {}
for l in open(sys.argv[2]):
    if l.strip():
        a = json.loads(l)
        if a.get('answer') is None: A.pop(a['qid'], None)
        else: A[a['qid']] = a
out = collections.Counter(); upd = collections.defaultdict(list); detail = []
for it in q:
    a = A.get(it['qid'])
    if a is None: out['unanswered'] += 1; continue
    t = a['answer']; f, s, g = it['first_label'], it['second'], it['model_guess']
    if not isinstance(t, int): o = 'cant'
    elif s is not None and t == s: o = 'kept_second'
    elif t == f: o = 'back_to_first'
    elif t == g: o = 'to_model'
    else: o = 'other'
    if s is None and isinstance(t, int): o = {'back_to_first': 'resolved_first', 'to_model': 'resolved_model'}.get(o, 'resolved_other')  # the 2nd was can't-tell
    out[o] += 1; detail.append((it['manifest_path'][-30:], it['sq'], f, s, g, t if isinstance(t, int) else str(t), o))
    upd[(it['manifest_file'], it['manifest_path'])].append(dict(sq=it['sq'], first_label=f, review=s, model_guess=g, triple=t if isinstance(t, int) else str(t), outcome=o, stage='triple'))
print(dict(out), 'of', len(q)); print('detail (board, sq, 1st, 2nd, model, 3rd, outcome):'); [print(' ', d) for d in detail]
if '--apply' in sys.argv:
    files = collections.defaultdict(list)
    for (mf, mp), h in upd.items(): files[mf].append((mp, h))
    for mf, lst in files.items():
        rows = [json.loads(l) for l in open(mf)]; idx = {r['path']: r for r in rows}
        for mp, h in lst:
            r = idx[mp]; r.setdefault('label_history', [])
            for e in h:
                if isinstance(e['triple'], int): r['labels'][e['sq']] = e['triple']
                r['label_history'].append(e)
        open(mf, 'w').write(''.join(json.dumps(r) + '\n' for r in rows)); print('updated', mf, len(lst), 'boards')
