"""Position-prior audit of the in-context model (cb-9r03). For every eval (support, query) pair compare the base reader's argmax with the in-context
model's argmax square by square, split by how unusual the TRUE position is, and classify the model's corrections.
  python audit.py --feat DIR --ep DIR --icl name=ckpt [--icl name2=ckpt2] --out audit.json
Impossible-configuration score of a board = pawns on rank 1/8 + |white kings - 1| + |black kings - 1| + pawns above 8 per side + pieces above 16 per side."""
import argparse, collections, json, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import methods as M
import run_eval as R


def impossible(c):
    c = np.asarray(c)
    pw, pb = (c == 1), (c == 7)
    rank18 = np.zeros(64, bool); rank18[:8] = True; rank18[56:] = True
    v = int((pw | pb)[rank18].sum()) + abs(int((c == 6).sum()) - 1) + abs(int((c == 12).sum()) - 1)
    v += max(0, int(pw.sum()) - 8) + max(0, int(pb.sum()) - 8)
    v += max(0, int(((c >= 1) & (c <= 6)).sum()) - 16) + max(0, int((c >= 7).sum()) - 16)
    return v


def category(y):
    npieces = int((y > 0).sum())
    if impossible(y) > 0:
        return "true board breaks the rules (rank-1/8 pawn, king count, >8 pawns)"
    if (y == 5).sum() >= 2 or (y == 11).sum() >= 2:
        return "extra queen (2+ queens of one colour)"
    if npieces <= 6:
        return "endgame (<= 6 pieces)"
    return "ordinary"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--feat", required=True); ap.add_argument("--ep", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--icl", action="append", required=True)
    a = ap.parse_args()
    F = M.Feats(f"{a.feat}/eval", keys=("logits", "h"))
    eps = json.load(open(f"{a.ep}/episodes_eval.json"))
    models = {kv.split("=")[0]: R.load_icl(kv.split("=")[1]) for kv in a.icl}
    S = {m: collections.defaultdict(lambda: collections.Counter()) for m in models}
    seen = set()
    for ep in eps:
        sid = ep["support"][0]
        sy, sh = F.y[sid], F.get("h", sid)[0]
        for qid in ep["queries"]:
            if qid not in F.clean:
                continue
            y = F.y[qid]
            pb = F.base_probs(qid)
            base = pb.argmax(1)
            cat = category(y)
            if (qid, ep["tier"]) not in seen:
                seen.add((qid, ep["tier"]))
            hq = F.get("h", qid)[0]
            for m, net in models.items():
                icl = M.softmax(M.icl_logits(net, sh, sy, hq)).argmax(1)
                C = S[m][cat]
                C["pairs"] += 1
                C["base_exact"] += bool((base == y).all()); C["icl_exact"] += bool((icl == y).all())
                C["board_harm"] += bool((base == y).all() and not (icl == y).all()); C["board_fix"] += bool((icl == y).all() and not (base == y).all())
                bw, iw = base == y, icl == y
                C["sq_harm"] += int((bw & ~iw).sum()); C["sq_fix"] += int((~bw & iw).sum())
                ch = icl != base
                ib, ii = impossible(base), impossible(icl)
                C["sq_changed"] += int(ch.sum())
                C["boards_more_typical"] += int(ii < ib); C["boards_less_typical"] += int(ii > ib)
                if ii < ib:  # corrections on boards whose impossibility the model reduced
                    for sq in np.nonzero(ch)[0]:
                        sup = pb[sq, icl[sq]] >= 0.2
                        C["typ_changes"] += 1
                        C["typ_correct"] += int(icl[sq] == y[sq])
                        C["typ_pixels_unsupported"] += int(not sup)
                        C["typ_unsupported_correct"] += int((not sup) and icl[sq] == y[sq])
                        C["typ_unsupported_wrong"] += int((not sup) and icl[sq] != y[sq] and base[sq] == y[sq])
                C["true_impossible_pairs"] += int(impossible(y) > 0)
                C["base_impossible_boards"] += int(ib > 0); C["icl_impossible_boards"] += int(ii > 0)
    out = {m: {c: dict(v) for c, v in d.items()} for m, d in S.items()}
    json.dump(out, open(a.out, "w"), indent=1)
    lines = ["\n## Position-prior audit of the in-context model\n",
             "Pairs = (support, query) pairs of the eval set. `harm` = base right and in-context wrong; `fix` = the reverse. `typ_*` = squares the model changed on boards where it reduced the impossible-configuration score; `unsupported` = the base reader gave the new class under 20% probability (the pixels did not back it).\n"]
    for m, d in S.items():
        lines.append(f"\n### {m}\n\n| category of the TRUE board | pairs | exact base to model | board harm / fix | square harm / fix | boards made more / less typical | model-impossible boards (base) | typ. changes: correct, pixels-unsupported (unsupp. correct / unsupp. broke a right read) |\n|---|---|---|---|---|---|---|---|")
        for cat, C in sorted(d.items()):
            lines.append(f"| {cat} | {C['pairs']} | {C['base_exact']} to {C['icl_exact']} | {C['board_harm']} / {C['board_fix']} | {C['sq_harm']} / {C['sq_fix']} | {C['boards_more_typical']} / {C['boards_less_typical']} | {C['icl_impossible_boards']} ({C['base_impossible_boards']}) | {C['typ_correct']}/{C['typ_changes']}, {C['typ_pixels_unsupported']} ({C['typ_unsupported_correct']} / {C['typ_unsupported_wrong']}) |")
    open(a.out.replace(".json", ".md"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
