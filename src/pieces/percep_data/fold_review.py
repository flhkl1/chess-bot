"""fold_review.py <review queue.jsonl> <review answers.jsonl> [--apply]: fold the review answers back into the original human-labelled manifests.
New answer wins; each changed or confirmed square is recorded in the board's `label_history` (sq, first label, model guess, review answer, outcome, stage).
Outcomes per reviewed square: user_kept (review == the user's first label: the model was wrong), user_mistake (review == the model's guess: the model was right),
other (neither), cant (x: the first label is kept, marked unresolved), bad (the board is flagged bad_review). Prints the counts; without --apply nothing is written."""
import collections, json, sys
q = [json.loads(l) for l in open(sys.argv[1])]; A = {}
for l in open(sys.argv[2]):
    if l.strip():
        a = json.loads(l)
        if a.get('answer') is None: A.pop(a['qid'], None)
        else: A[a['qid']] = a
out = collections.Counter(); upd = collections.defaultdict(list); perclass = collections.Counter()
for it in q:
    a = A.get(it['qid'])
    if a is None: out['unanswered'] += 1; continue
    r = a['answer']; u, g = it['user_label'], it['model_guess']
    if r == 'bad': o = 'bad'
    elif not isinstance(r, int): o = 'cant'
    elif r == u: o = 'user_kept'
    elif r == g: o = 'user_mistake'
    else: o = 'other'
    out[o] += 1
    if o in ('user_mistake', 'other'): perclass[(u, r)] += 1
    upd[(it['manifest_file'], it['manifest_path'])].append(dict(sq=it['sq'], first_label=u, model_guess=g, review=r if isinstance(r, int) else str(r), outcome=o, stage='review1'))
print(dict(out), '| of', len(q), 'squares;', 'labels changed:', out['user_mistake'] + out['other'])
print('changed labels (first label -> review answer) top:', perclass.most_common(8))
if '--apply' in sys.argv:
    files = collections.defaultdict(list)
    for (mf, mp), h in upd.items(): files[mf].append((mp, h))
    for mf, lst in files.items():
        rows = [json.loads(l) for l in open(mf)]; idx = {r['path']: r for r in rows}
        for mp, h in lst:
            r = idx[mp]; r.setdefault('label_history', [])
            for e in h:
                if e['outcome'] in ('user_mistake', 'other'): r['labels'][e['sq']] = e['review']
                r['label_history'].append(e)
            if any(e['outcome'] == 'bad' for e in h): r['bad_review'] = True
        open(mf, 'w').write(''.join(json.dumps(r) + '\n' for r in rows)); print('updated', mf, len(lst), 'boards')
