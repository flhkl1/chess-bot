"""fold_answers.py <queue.jsonl> <answers.jsonl> <out.jsonl> [bad_boards.txt]: per-board result rows from label_ui answers (last answer per qid wins).
A board with ANY 'bad' answer is dropped whole (user rule 2026-11-22). 'cant' (x) squares are kept as label -1 (hidden) and the board is marked partial.
Only boards with all 64 squares answered are emitted. label_source = human; `accept_all` count recorded so eval sets can require full per-square confirmation."""
import json, sys, collections
Q = [json.loads(l) for l in open(sys.argv[1])]; A = {}
FORCE_BAD = [l.strip() for l in open(sys.argv[4]) if l.strip()] if len(sys.argv) > 4 else []  # substrings of image paths that are known not to be chess boards (bad_board)
for l in open(sys.argv[2]):
    if l.strip():
        a = json.loads(l)
        if a.get('answer') is None: A.pop(a['qid'], None)
        else: A[a['qid']] = a
by = collections.defaultdict(list)
for it in Q: by[it['image']].append(it)
import os
NOV = [l.strip() for l in open(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'dataset', 'novelty_boards.txt')) if l.strip()]  # figurative / museum / multi-board images: held_out_novelty, never train
novf = open(sys.argv[3] + '.novelty.jsonl', 'w')
n = {'novelty': 0, 'full': 0, 'dropped_bad': 0, 'incomplete': 0}
with open(sys.argv[3], 'w') as f:
    for img, its in by.items():
        ans = [A.get(i['qid']) for i in its]
        if any(b in img for b in FORCE_BAD): n['dropped_bad'] += 1; continue
        if any(b in img for b in NOV):  # novelty bucket: record the user's verdict only, never as training rows, whether they pressed bad or labelled it
            novf.write(json.dumps(dict(split='held_out_novelty', image=img, verdict='bad' if any(a is not None and a['answer'] == 'bad' for a in ans) else 'answered', answered=sum(a is not None for a in ans), group=its[0]['group'])) + '\n'); n['novelty'] += 1; continue
        if any(a is not None and a['answer'] == 'bad' for a in ans): n['dropped_bad'] += 1; continue  # one g drops the board, answered or not (accept_all answers on its other squares are never labels)
        if any(a is None for a in ans): n['incomplete'] += 1; continue
        lab = [-1] * 64
        is_nov = any(b in img for b in NOV)
        for i, a in zip(its, ans): lab[i['sq']] = a['answer'] if isinstance(a['answer'], int) else -1
        ts = [a['ts'] for a in ans]
        (novf if is_nov else f).write(json.dumps(dict(split='held_out_novelty' if is_nov else None, image=img, corners=its[0]['corners'], labels=lab, hidden=sum(v < 0 for v in lab), label_source='human', accept_all=sum(a.get('mode') == 'accept_all' for a in ans),
                                seconds=max(ts) - min(ts), group=its[0]['group'])) + '\n'); n['novelty' if is_nov else 'full'] += 1
print(n)
