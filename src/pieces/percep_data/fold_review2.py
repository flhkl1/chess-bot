"""fold_review2.py <review2 queue> <answers> [--apply]: new answer wins, label_history stage review2. Outcomes: kept_final (the reader was over-confident), to_reader (the user's label was a slip),
other, cant (square set hidden, unresolved). Prints counts so the 24 can be read as label slips vs real overconfidence."""
import collections, json, sys
q = [json.loads(l) for l in open(sys.argv[1])]; A = {}
for l in open(sys.argv[2]):
    if l.strip():
        a = json.loads(l)
        if a.get('answer') is None: A.pop(a['qid'], None)
        else: A[a['qid']] = a
MODES = {}
if '--modes' in sys.argv:  # percep-model's map {board, sq, mode, ...}; board = manifest path or its file name
    for l in open(sys.argv[sys.argv.index('--modes') + 1]):
        if l.strip(): m = json.loads(l); MODES.setdefault(m['sq'], []).append(m)
def mode_of(it):
    for m in MODES.get(it['sq'], []):
        if it['manifest_path'] == m['board'] or it['manifest_path'].endswith('/' + m['board']): return m['mode']
    return 'unmapped'
out = collections.Counter(); upd = collections.defaultdict(list); det = []; bymode = collections.defaultdict(collections.Counter)
for it in q:
    a = A.get(it['qid'])
    if a is None: out['unanswered'] += 1; continue
    t = a['answer']; f, r = it['final_label'], it['reader']
    o = 'cant' if not isinstance(t, int) else 'kept_final' if t == f else 'to_reader' if t == r else 'other'
    out[o] += 1; bymode[mode_of(it) if MODES else 'all'][o] += 1; det.append((it['manifest_path'][-26:], it['sq'], f, r, t if isinstance(t, int) else str(t), o))
    upd[(it['manifest_file'], it['manifest_path'])].append(dict(sq=it['sq'], final_label=f, reader=r, review2=t if isinstance(t, int) else str(t), outcome=o, stage='review2'))
print(dict(out), 'of', len(q)); [print('  mode', k, dict(v)) for k, v in sorted(bymode.items())]; [print(' ', d) for d in det]
if '--apply' in sys.argv:
    files = collections.defaultdict(list)
    for (mf, mp), h in upd.items(): files[mf].append((mp, h))
    for mf, lst in files.items():
        rows = [json.loads(l) for l in open(mf)]; idx = {r['path']: r for r in rows}
        for mp, h in lst:
            r = idx[mp]; r.setdefault('label_history', [])
            for e in h:
                if isinstance(e['review2'], int): r['labels'][e['sq']] = e['review2']
                else: r['labels'][e['sq']] = -1; e['unresolved'] = True
                r['label_history'].append(e)
            r['hidden'] = sum(v < 0 for v in r['labels'])
        open(mf, 'w').write(''.join(json.dumps(r) + '\n' for r in rows)); print('updated', mf, len(lst), 'boards')
