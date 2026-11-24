"""build_quad.py <triple queue> <triple answers> <out queue>: a fourth check on the squares the triple check did not settle: the user went back to the 1st label (outcome back_to_1st) or could not tell again.
Per square every distinct candidate (1st, 2nd = review answer, 3rd = triple answer, model guess) in random order; shown = "1st: X / 2nd: Y / 3rd: Z / model: M". qids qvBB_SS."""
import json, os, random, sys
NM = ['Empty', 'pawn', 'knight', 'bishop', 'rook', 'queen', 'king']
def nm(c): return "can't tell" if c is None else ('Empty' if c == 0 else ('White ' if c <= 6 else 'Black ') + NM[c if c <= 6 else c - 6])
q = [json.loads(l) for l in open(sys.argv[1])]; A = {}
for l in open(sys.argv[2]):
    a = json.loads(l); A[a['qid']] = a
rng = random.Random(13); sel = []
for it in q:
    t = A[it['qid']]['answer']; f, s = it['first_label'], it['second']
    if not isinstance(t, int): sel.append((it, None))        # can't tell again
    elif s is not None and t == f and t != s: sel.append((it, t))  # went back to the 1st label
boards = []
for it, t in sel:
    if it['image'] not in boards: boards.append(it['image'])
out = []
for it, t in sorted(sel, key=lambda x: (boards.index(x[0]['image']), x[0]['sq'])):
    f, s, g = it['first_label'], it['second'], it['model_guess']; bi = boards.index(it['image'])
    cands = list(dict.fromkeys([c for c in (f, s, t, g) if c is not None])); rng.shuffle(cands)
    out.append(dict(qid=f"qv{bi:02d}_{it['sq']:02d}", image=it['image'], corners=it['corners'], sq=it['sq'], guesses=[[c, 1.0, 'candidate'] for c in cands], labels=None,
                    group=f"board {bi + 1}/{len(boards)}: {it['group'].split(': ', 1)[1]}", shown=f"1st: {nm(f)} / 2nd: {nm(s)} / 3rd: {nm(t)} / model: {nm(g)}", note='fourth check of an unsettled label',
                    triple_qid=it['qid'], manifest_file=it['manifest_file'], manifest_path=it['manifest_path'], first_label=f, second=s, third=t, model_guess=g))
os.makedirs(os.path.dirname(sys.argv[3]), exist_ok=True)
open(sys.argv[3], 'w').write(''.join(json.dumps(i) + '\n' for i in out)); print(len(out), 'squares on', len(boards), 'boards;', sum(1 for _, t in sel if t is None), "can't-tell again")
