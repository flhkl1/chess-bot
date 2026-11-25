"""Score the user's own pairs (sets A-D) with numbers (cb-9r03). Needs the user's CONFIRMED corners/labels (label_pairs.py answers) and features from extract.py.
Every method is read with its own set's start image (same-set support) and with the start image of each OTHER set (cross-set control), per query photo.
  python user_items.py --answers answers.jsonl --out items_user_final.json   (then extract.py on it)
  python user_score.py --feat DIR/userF --items items_user_final.json --params params.json:params_v2.json:params_v3.json --icl icl.pt:icl_v2.pt:icl_v3.pt --out OUT --deck DECKDIR"""
import argparse, json, os, sys
import cv2, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import methods as M, run_eval as R
from deck import panel, sheet

SETS = {"B": ("5", "6"), "C": ("7", "8"), "A": ("1b", "2"), "D": ("3", "4")}  # set -> (start id, query id)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--feat", required=True); ap.add_argument("--items", required=True); ap.add_argument("--params", required=True); ap.add_argument("--icl", required=True)
    ap.add_argument("--out", required=True); ap.add_argument("--deck", required=True)
    a = ap.parse_args()
    items = {i["id"]: i for i in json.load(open(a.items))}
    F = M.Feats(a.feat)
    Ps = [json.load(open(p)) for p in a.params.split(":")]
    icls = [R.load_icl(p) for p in a.icl.split(":")]
    P = Ps[0]
    cfgs = list(dict.fromkeys([tuple(P["ttt"]["alone"]["cfg"]), tuple(P["ttt"]["fused"]["cfg"])]))
    os.makedirs(a.deck, exist_ok=True)
    res = {}
    for qset, (_, qid_) in SETS.items():
        qid = f"user_{qid_}"
        y = np.array(items[qid]["y"])
        ok = y >= 0
        pb = F.base_probs(qid)
        img = cv2.imread(items[qid]["path"]); c = np.array(items[qid]["corners"], float)
        x0, y0 = np.maximum(c.min(0) - 100, 0).astype(int); x1, y1 = (c.max(0) + 100).astype(int)
        for sset, (sid_, _) in SETS.items():
            sid = f"user_{sid_}"
            kind = "same" if sset == qset else "cross"
            E = R.Episode(F, {"support": [sid], "queries": [qid], "name": "u", "tier": "U", "src": "user", "set_id": sset, "support_kind": "start", "dist_from_start": 0}, None)
            raw = E.query(F, qid, cfgs)
            outs = {"base reader (no support)": pb}
            for k, nm in (("ncc", "template NCC"), ("dino", "template DINO feature"), ("one", "one-shot"), ("few", "few-shot")):
                outs[nm + ", alone"] = R.decode(k, raw[k], P[k]["alone"]["tau"], None, pb, E.present)
                outs[nm + ", + base"] = R.decode(k, raw[k], P[k]["fused"]["tau"], P[k]["fused"]["w"], pb, E.present)
            outs["head-only TTT (trunk LoRA not run), alone"] = raw[("ttt",) + tuple(P["ttt"]["alone"]["cfg"])]
            outs["head-only TTT (trunk LoRA not run), + base"] = R.decode("ttt", raw[("ttt",) + tuple(P["ttt"]["fused"]["cfg"])], 0, P["ttt"]["fused"]["w"], pb, E.present)
            for tag, net, Pi in zip(("v1 board-context", "v2 board-context+swap", "v3 per-square"), icls, Ps):
                pi = M.softmax(M.icl_logits(net, E.sup["h"][0], E.sup["y"], F.get("h", qid)[0]))
                outs[f"in-context {tag}, alone"] = pi
                outs[f"in-context {tag}, + base"] = R.decode("icl", pi, 0, Pi["icl"]["fused"]["w"], pb, E.present)
            for name, p in outs.items():
                pred = p.argmax(1)
                occ = ok & (y > 0)
                res.setdefault(qset, {}).setdefault(name, {}).setdefault(kind, []).append(
                    {"support_set": sset, "squares": float(np.mean(pred[ok] == y[ok])), "pieces": float(np.mean(pred[occ] == y[occ])) if occ.any() else None,
                     "n_hidden": int((~ok).sum()), "n_pieces": int(occ.sum())})
            if kind == "same":
                panels = [panel(img, c, o.argmax(1), y, f"{n}  {100 * np.mean(o.argmax(1)[ok] == y[ok]):.0f}% sq", crop=(x0, y0, x1, y1), scale=min(1.0, 800 / (x1 - x0)))
                          for n, o in outs.items()]
                fn = f"{a.deck}/{list(SETS).index(qset) + 1}_set{qset}_query_{qid_}.png"
                cv2.imwrite(fn, sheet(panels, 2))
                open(fn + ".txt", "w").write(f"Set {qset} query {qid_} read with its OWN start image as support. Green right, orange right type wrong colour, red wrong; hidden squares not scored.\n")
    json.dump(res, open(a.out + ".json", "w"), indent=1)
    lines = ["\n## The user's own pairs (sets A-D)\n", "Squares % / pieces right % over the confirmed squares of each query photo, one board per set (no CI). `same` = the set's own start image as support; `cross` = mean (min-max) over the start images of the OTHER three sets.\n"]
    for qset, d in res.items():
        npc = next(iter(d.values()))["same"][0]
        lines.append(f"\n### Set {qset} query ({npc['n_pieces']} pieces, {npc['n_hidden']} hidden squares)\n\n| method | same-set support: squares / pieces | other-set supports: pieces mean (min-max) |\n|---|---|---|")
        for name, v in d.items():
            s = v["same"][0]
            cr = [x["pieces"] for x in v.get("cross", [])]
            lines.append(f"| {name} | {100 * s['squares']:.1f} / {100 * (s['pieces'] or 0):.1f} | {('%.1f (%.1f-%.1f)' % (100 * np.mean(cr), 100 * min(cr), 100 * max(cr))) if cr else '-'} |")
    open(a.out + ".md", "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
