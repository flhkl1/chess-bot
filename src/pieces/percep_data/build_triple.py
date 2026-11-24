"""build_triple.py <review1 queue> <review1 answers> <out queue>: a third check on every square the user CHANGED in review1 (outcomes user_mistake / other) or could not tell (cant).
Per square the distinct candidates (1st label, 2nd = review answer, model guess) are offered as guesses in random order; item["shown"] = "1st: X / 2nd: Y / model: Z". Grouped by board; qids tvBB_SS.
Each item keeps first/second/model plus the manifest pointer so fold_triple.py can write the third answer back."""
import json, os, random, sys
NM = ['Empty', 'pawn', 'knight', 'bishop', 'rook', 'queen', 'king']
def nm(c): return "can't tell" if c is None else ('Empty' if c == 0 else ('White ' if c <= 6 else 'Black ') + NM[c if c <= 6 else c - 6])
q = [json.loads(l) for l in open(sys.argv[1])]; A = {}
for l in open(sys.argv[2]):
    a = json.loads(l); A[a['qid']] = a
rng = random.Random(11); sel = []
for it in q:
    r = A[it['qid']]['answer']; u, g = it['user_label'], it['model_guess']
    if not isinstance(r, int): sel.append((it, None))
    elif r != u: sel.append((it, r))
boards = []
for it, r in sel:
    if it['image'] not in boards: boards.append(it['image'])
out = []
for it, r in sorted(sel, key=lambda t: (boards.index(t[0]['image']), t[0]['sq'])):
    u, g = it['user_label'], it['model_guess']; bi = boards.index(it['image'])
    cands = list(dict.fromkeys([c for c in (u, r, g) if c is not None])); rng.shuffle(cands)
    out.append(dict(qid=f"tv{bi:02d}_{it['sq']:02d}", image=it['image'], corners=it['corners'], sq=it['sq'], guesses=[[c, 1.0, 'candidate'] for c in cands], labels=None,
                    group=f"board {bi + 1}/{len(boards)}: {it['group'].split(': ', 1)[1]}", shown=f"1st: {nm(u)} / 2nd: {nm(r)} / model: {nm(g)}", note='triple check of a changed or unsure label',
                    review_qid=it['qid'], manifest_file=it['manifest_file'], manifest_path=it['manifest_path'], first_label=u, second=r, model_guess=g))
os.makedirs(os.path.dirname(sys.argv[3]), exist_ok=True)
open(sys.argv[3], 'w').write(''.join(json.dumps(i) + '\n' for i in out)); print(len(out), 'squares on', len(boards), 'boards;', sum(1 for _, r in sel if r is None), "can't-tell")
