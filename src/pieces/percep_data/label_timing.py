"""label_timing.py <queue.jsonl> <answers.jsonl>: working seconds per board from label_ui answers, sparse (<= 6 predicted pieces) and full boards separately.
Working time = sum of gaps between consecutive answers of a board, each capped at 120 s (longer gaps are breaks and excluded). accept_all answers are counted as one action per board.
Reads ONLY the answers file it is given (never the *.bak sets). Output: per board seconds, minutes per 100 boards for sparse and full."""
import json, sys, collections
Q = [json.loads(l) for l in open(sys.argv[1])]; A = {}
for l in open(sys.argv[2]):
    if l.strip():
        a = json.loads(l)
        if a.get('answer') is None: A.pop(a['qid'], None)
        else: A[a['qid']] = a
by = collections.defaultdict(list)
for q in Q: by[q['image']].append(q)
rows = []
for img, qs in by.items():
    ans = sorted([A[q['qid']] for q in qs if q['qid'] in A], key=lambda a: a['ts'])
    if len(ans) < 64 or any(a['answer'] == 'bad' for a in ans): continue  # unanswered or dropped (bad) boards are not labelling work
    npred = sum(1 for q in qs if q['guesses'] and q['guesses'][0][0] > 0)
    ts = [a['ts'] for a in ans]; work = sum(min(b - a, 120) for a, b in zip(ts, ts[1:]))
    rows.append(dict(group=qs[0]['group'][:40], npred=npred, sec=round(work), accept_all=sum(a.get('mode') == 'accept_all' for a in ans), corrections=sum(1 for q in qs if q['guesses'] and A[q['qid']]['answer'] != q['guesses'][0][0] and isinstance(A[q['qid']]['answer'], int))))
for r in rows: print(r)
for name, sel in (('sparse (<=6 predicted pieces)', [r for r in rows if r['npred'] <= 6]), ('full (>6)', [r for r in rows if r['npred'] > 6])):
    if sel: m = sum(r['sec'] for r in sel) / len(sel); print(f"{name}: {len(sel)} boards, {m:.0f} s/board, {m * 100 / 60:.0f} min per 100 boards")
